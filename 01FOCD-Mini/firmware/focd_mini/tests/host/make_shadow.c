/* Build a small deterministic test vector using the host-only RL model.
 * Generated header is a build artifact. No file or signal from the board. */
#include <stdio.h>
#include "model_config.h"
#include "rl_plant.h"

static const MiniEvent stimulus[] = {
  {20, 680, 440000, 119}, {20, 511, 800000, 100},
  {20, 350, 1300000, 95}, {20, 234, 2900000, 76}
};

int main(int argc, char **argv)
{
  if (argc != 2) return 2;
  MiniPlaybackConfig cfg = shadow_fixture();
  MiniPlayback p;
  RlPlant model;
  if (!RlPlant_Init(&model, 0.8, 0.0004, TEST_BUS_MV) ||
      MiniPlayback_Start(&p, &cfg, stimulus, 4) != PLAY_ACTIVE) return 3;
  FILE *out = fopen(argv[1], "w");
  if (!out) return 4;
  fputs("/* Generated synthetic data, not bench measurements. */\n"
        "static const MiniEvent stimulus[] = {\n", out);
  for (unsigned n = 0; n < 4; ++n)
  {
    const MiniEvent *e = &stimulus[n];
    fprintf(out, "{%lu,%lu,%lu,%u},\n", (unsigned long)e->start_tick,
            (unsigned long)e->duration_ticks, (unsigned long)e->freq_mhz, e->velocity);
  }
  fprintf(out, "};\nstatic const uint32_t end_tick = %luU;\n"
               "static const uint16_t budget = %uU;\nstatic const ShadowFrame frames[] = {\n",
          (unsigned long)p.score.end_tick, p.score.velocity_budget);
  MiniFeedback fb = {.driver_ok = true, .ssi = {0x48,0xd0,0x12}};
  MiniCommand cmd;
  for (unsigned i = 0; i <= 900; ++i)
  {
    fb.adc_seq = fb.encoder_seq = i;
    if (!RlPlant_Sample(&model, fb.adc)) return 5;
    MiniPlayState state = MiniPlayback_Step(&p, &fb, &cmd);
    if (state != (i < 900 ? PLAY_ACTIVE : PLAY_DONE)) return 6;
    fprintf(out, "{{%u,%u,%u,%u},{%u,%u,%u}},\n",
            fb.adc[0], fb.adc[1], fb.adc[2], fb.adc[3],
            cmd.foc.ccr[0], cmd.foc.ccr[1], cmd.foc.ccr[2]);
    if (state == PLAY_ACTIVE && !RlPlant_Advance(&model, cmd.foc.ccr)) return 7;
  }
  fputs("};\n", out);
  int failed = ferror(out);
  return fclose(out) != 0 || failed;
}
