/* Host-only electrical replay. stdin: numeric event CSV. stdout: bounded JSON. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "model_config.h"
#include "rl_plant.h"

static MiniEvent events[MINI_EVENT_LIMIT];

static bool number(const char **cursor, uint32_t *out)
{
  const char *p = *cursor;
  if (*p < '0' || *p > '9') return false;
  uint32_t n = 0;
  while (*p >= '0' && *p <= '9')
  {
    uint32_t d = (uint32_t)(*p++ - '0');
    if (n > (UINT32_MAX - d) / 10U) return false;
    n = n * 10U + d;
  }
  *cursor = p;
  *out = n;
  return true;
}

static unsigned read_events(void)
{
  char line[96];
  if (!fgets(line, sizeof line, stdin)) return 0;
  line[strcspn(line, "\r\n")] = 0;
  if (strcmp(line, "start_tick,duration_ticks,freq_mhz,velocity")) return 0;
  unsigned n = 0;
  while (fgets(line, sizeof line, stdin))
  {
    if (n == MINI_EVENT_LIMIT) return 0;
    const char *p = line;
    MiniEvent *e = &events[n++];
    uint32_t v;
    if (!number(&p, &e->start_tick) || *p++ != ',' ||
        !number(&p, &e->duration_ticks) || *p++ != ',' ||
        !number(&p, &e->freq_mhz) || *p++ != ',' ||
        !number(&p, &v) || v > 127U || p[strspn(p, "\r\n")]) return 0;
    e->velocity = (uint8_t)v;
  }
  return ferror(stdin) ? 0 : n;
}

static bool refill(MiniEventQueue *queue)
{
  if (queue->loaded - queue->consumed > MINI_QUEUE_CAPACITY / 2U) return true;
  while (queue->loaded < queue->count && queue->loaded - queue->consumed < MINI_QUEUE_CAPACITY)
  {
    unsigned index = queue->loaded;
    if (!MiniQueue_Push(queue, index, events[index])) return false;
  }
  return true;
}

static int report_error(const MiniPlayback *p)
{
  fprintf(stderr, "replay stopped at tick %lu: state=%d score=%d adc=%d encoder=%d foc=%d\n",
          (unsigned long)p->tick, p->state, p->score.state, p->adc_result,
          p->encoder_result, p->foc.state);
  return 3;
}

int main(int argc, char **argv)
{
  /* Explicit model parameters in milliohm, microhenry, mV, mA. */
  uint32_t args[6] = {800, 400, TEST_BUS_MV, 300, 0, 0};
  if (argc != 1 && argc != 5 && argc != 7) return 2;
  for (int i = 1; i < argc; ++i)
  {
    const char *s = argv[i];
    if (!number(&s, &args[i-1]) || *s) return 2;
  }
  RlPlant plant;
  MiniPlaybackConfig cfg = playback_fixture();
  if (args[3] > cfg.foc.max_current_ma || args[4] > UINT16_MAX || args[5] > UINT16_MAX ||
      !RlPlant_Init(&plant, args[0]/1000.0, args[1]/1000000.0, args[2])) return 2;
  cfg.peak_ma = (uint16_t)args[3];
  cfg.ff_mohm = (uint16_t)args[4];
  cfg.ff_uh = (uint16_t)args[5];
  uint32_t count = read_events();
  if (!count) { fputs("invalid or empty event CSV\n", stderr); return 2; }
  MiniPlayback p;
  MiniScore plan;
  MiniEventQueue queue;
  if (MiniScore_Start(&plan, events, count, cfg.peak_ma) != SCORE_PLAYING ||
      !MiniQueue_Init(&queue, count, plan.end_tick, plan.velocity_budget) || !refill(&queue))
  {
    fputs("invalid timeline or more than four concurrent voices\n", stderr);
    return 2;
  }
  if (MiniPlayback_StartQueue(&p, &cfg, &queue) != PLAY_ACTIVE) return report_error(&p);

  /* Keep at most 1000 envelope bins, even for a ten-minute score. */
  uint32_t width = (p.score.end_tick + cfg.settle_ticks + 999U) / 1000U;
  MiniFeedback fb = {.driver_ok = true, .ssi = {0x48, 0xD0, 0x12}};
  MiniCommand cmd;
  unsigned lo = MINI_FOC_ARR, hi = 0, saturation = 0, voices = 0;
  int peak = 0, ref = 0, max_ref = 0, id = 0, iq = 0;
  double iq_sq = 0, err_sq = 0;
  printf("{\"hz\":%u,\"events\":%lu,\"score_ticks\":%lu,\"bin_ticks\":%lu,\"bins\":[",
         MINI_FOC_HZ, (unsigned long)count, (unsigned long)p.score.end_tick, (unsigned long)width);
  for (;;)
  {
    if (!refill(&queue)) return 3;
    fb.adc_seq = fb.encoder_seq = p.tick;
    if (!RlPlant_Sample(&plant, fb.adc)) { fputs("model ADC out of range\n", stderr); return 3; }
    MiniPlayState state = MiniPlayback_Step(&p, &fb, &cmd);
    if (state == PLAY_DONE) break;
    if (state != PLAY_ACTIVE) return report_error(&p);
    if (!RlPlant_Advance(&plant, cmd.foc.ccr)) return 3;
    unsigned active = 0;
    for (unsigned v = 0; v < MINI_VOICES; ++v) active += p.score.voices[v].active;
    if (active > voices) voices = active;
    for (unsigned k = 0; k < 3; ++k)
    {
      if (cmd.foc.ccr[k] < lo) lo = cmd.foc.ccr[k];
      if (cmd.foc.ccr[k] > hi) hi = cmd.foc.ccr[k];
    }
    saturation += cmd.foc.saturated;
    double err = cmd.id_ref_ma - cmd.foc.id_ma;
    err_sq += err*err;
    iq_sq += (double)cmd.foc.iq_ma * cmd.foc.iq_ma;
    if (abs(cmd.foc.id_ma) > id) id = abs(cmd.foc.id_ma);
    if (abs(cmd.foc.iq_ma) > iq) iq = abs(cmd.foc.iq_ma);
    if (abs(cmd.id_ref_ma) > ref) ref = abs(cmd.id_ref_ma);
    if (p.tick % width == 0 || p.tick == p.score.end_tick + cfg.settle_ticks)
    {
      if (id > peak) peak = id;
      if (ref > max_ref) max_ref = ref;
      printf("%s[%d,%d,%d]", p.tick > width ? "," : "", ref, id, iq);
      ref = id = iq = 0;
    }
  }
  printf("],\"ticks\":%lu,\"max_voices\":%u,\"velocity_budget\":%u,"
         "\"peak_ref_ma\":%d,\"peak_id_ma\":%d,\"iq_rms_ma\":%.4f,"
         "\"error_rms_ma\":%.4f,\"saturated_ticks\":%u,\"ccr_min\":%u,\"ccr_max\":%u}\n",
         (unsigned long)p.tick, voices, p.score.velocity_budget, max_ref, peak,
         sqrt(iq_sq / p.tick), sqrt(err_sq / p.tick), saturation, lo, hi);
  return ferror(stdout) ? 4 : 0;
}
