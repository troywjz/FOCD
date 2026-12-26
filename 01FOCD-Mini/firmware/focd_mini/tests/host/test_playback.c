#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "model_config.h"
#include "rl_plant.h"

/* Synthetic independent stimuli only. Non-ms boundaries, a rest, shared starts,
 * overlapping releases, and immediate reuse of a voice at the same tick. */
static const MiniEvent events[] = {
  {3, 8000, 440000, 127}, {9003, 4001, 330000, 31}, {9003, 2003, 510000, 59},
  {9003, 9001, 760000, 85}, {9003, 4001, 980000, 79}, {11006, 700, 620000, 68}
};
#define COUNT (sizeof events / sizeof events[0])

static MiniFeedback feedback(void)
{
  return (MiniFeedback){.adc = {2046,2051,2049,1145}, .ssi = {0x48,0xD0,0x12},
                        .driver_ok = true};
}

static void set_angle(MiniFeedback *f, unsigned count)
{
  uint32_t word = count << 10, rem = word;
  for (int k = 17; k >= 0; --k)
    if (rem & (1U << (k+6))) rem ^= 0x43U << k;
  word |= rem;
  for (unsigned i = 0; i < 3; ++i) f->ssi[i] = (uint8_t)(word >> (16 - 8*i));
}

static void test_schedule(void)
{
  MiniScore s;
  assert(MiniScore_Start(&s, events, COUNT, 300) == SCORE_PLAYING);
  assert(s.velocity_budget == 263 && s.end_tick == 18004);
  int peak = 0;
  for (uint32_t tick = 0; tick < 18004; ++tick)
  {
    int x = MiniScore_Next(&s);
    if (tick < 4 || (tick >= 8002 && tick <= 9003) || tick == 18003) assert(!x);
    if (abs(x) > peak) peak = abs(x);
    if (tick == 9003) assert(s.next == 5);
    if (tick == 11006) assert(s.next == 6);
  }
  assert(peak > 100 && peak <= 300 && s.state == SCORE_DONE && !MiniScore_Next(&s));
  MiniScore_Stop(&s);
  assert(s.state == SCORE_OFF && !MiniScore_Next(&s));

  MiniEvent wrong[5];
  for (unsigned i = 0; i < 5; ++i) wrong[i] = events[0];
  assert(MiniScore_Start(&s, wrong, 5, 300) == SCORE_OVERLAP);
  assert(!MiniScore_Next(&s));
  wrong[1].start_tick = 0;
  assert(MiniScore_Start(&s, wrong, 2, 300) == SCORE_INVALID);
  wrong[0].duration_ticks = UINT32_MAX;
  assert(MiniScore_Start(&s, wrong, 1, 300) == SCORE_INVALID);
  wrong[0] = (MiniEvent){MINI_SCORE_TICKS-2, 2, 440000, 127};
  assert(MiniScore_Start(&s, wrong, 1, 300) == SCORE_PLAYING);
  wrong[0].velocity = 128;
  assert(MiniScore_Start(&s, wrong, 1, 300) == SCORE_INVALID);
  assert(MiniScore_Start(&s, NULL, 1, 300) == SCORE_INVALID);
  assert(MiniScore_Start(&s, events, MINI_EVENT_LIMIT+1, 300) == SCORE_INVALID);
}

static void test_load(double ohm, double henry, uint32_t mv)
{
  RlPlant plant;
  MiniPlayback p;
  MiniPlaybackConfig cfg = playback_fixture();
  MiniFeedback f = feedback();
  MiniCommand out;
  assert(RlPlant_Init(&plant, ohm, henry, mv));
  assert(MiniPlayback_Start(&p, &cfg, events, COUNT) == PLAY_ACTIVE);
  int peak = 0, iq = 0;
  unsigned n = 0;
  for (;;)
  {
    assert(n <= 18204);
    assert(RlPlant_Sample(&plant, f.adc));
    f.adc_seq = f.encoder_seq = UINT32_MAX - 10U + n;
    if (MiniPlayback_Step(&p, &f, &out) != PLAY_ACTIVE) break;
    assert(abs(out.id_ref_ma) <= 300);
    if (abs(out.foc.id_ma) > peak) peak = abs(out.foc.id_ma);
    if (abs(out.foc.iq_ma) > iq) iq = abs(out.foc.iq_ma);
    assert(RlPlant_Advance(&plant, out.foc.ccr));
    ++n;
  }
  assert(p.state == PLAY_DONE && n == 18204 && !out.foc.ccr[1]);
  assert(peak > 100 && peak <= 340 && iq < 10);
  assert(MiniPlayback_Step(&p, &f, &out) == PLAY_DONE && !out.id_ref_ma);
  printf("R=%.2f ohm, L=%.0f uH, %lu mV: %u ticks, peak |Id|=%d |Iq|=%d mA\n",
         ohm, henry*1e6, (unsigned long)mv, n, peak, iq);
}

static void test_faults(void)
{
  MiniPlayback p;
  MiniCommand out;
  for (unsigned test = 0; test < 10; ++test)
  {
    MiniPlaybackConfig cfg = playback_fixture();
    MiniFeedback f = feedback();
    if (test == 7) cfg.phase_rms_ma = 1;
    if (test == 8) { cfg.foc.max_voltage_mv = 1; cfg.max_saturated_ticks = 1; }
    assert(MiniPlayback_Start(&p, &cfg, events, COUNT) == PLAY_ACTIVE);
    assert(MiniPlayback_Step(&p, &f, &out) == PLAY_ACTIVE);
    f.adc_seq = f.encoder_seq = 1;
    MiniPlayState expected = PLAY_OFF;
    switch (test)
    {
      case 0: f.driver_ok = false; expected = PLAY_DRIVER; break;
      case 1: f.encoder_seq--; expected = PLAY_STALE; break;
      case 2: f.vbat_age_ticks = 101; expected = PLAY_STALE; break;
      case 3: f.adc[0] = 0; expected = PLAY_ADC; break;
      case 4: f.ssi[2] ^= 1; expected = PLAY_ENCODER; break;
      case 5: set_angle(&f, 0x1234+33); expected = PLAY_MOTION; break;
      case 6: f.adc_seq = f.encoder_seq = 0; expected = PLAY_FOC; break;
      case 7: f.adc[0] += 30; f.adc[1] -= 15; f.adc[2] -= 15; expected = PLAY_RMS; break;
      case 8: f.adc[0] += 4; f.adc[1] -= 4; expected = PLAY_SATURATION; break;
      case 9: f.adc[1] += 100; f.adc[2] -= 100; expected = PLAY_TORQUE; break;
    }
    MiniPlayState got = MiniPlayback_Step(&p, &f, &out);
    if (got != expected) fprintf(stderr, "scenario %u: got %d expected %d\n", test, got, expected);
    assert(got == expected);
    assert(!out.foc.ccr[0] && !out.foc.ccr[1] && !out.foc.ccr[2] && !out.id_ref_ma);
    assert(!p.foc.integral_q12[0] && !p.foc.integral_q12[1]);
    MiniPlayback_Stop(&p);
    f = feedback();
    assert(MiniPlayback_Step(&p, &f, &out) == expected);
  }
  MiniPlaybackConfig cfg = playback_fixture();
  MiniFeedback f = feedback();
  assert(MiniPlayback_Start(&p, &cfg, events, COUNT) == PLAY_ACTIVE);
  set_angle(&f, 16383);
  assert(MiniPlayback_Step(&p, &f, &out) == PLAY_ACTIVE);
  f.adc_seq = f.encoder_seq = 1;
  set_angle(&f, 1);
  assert(MiniPlayback_Step(&p, &f, &out) == PLAY_ACTIVE);
  MiniPlayback_Stop(&p);
  assert(MiniPlayback_Step(&p, &f, &out) == PLAY_OFF && !out.foc.ccr[0]);
}

static void test_preview_and_tail(void)
{
  MiniPlaybackConfig cfg = shadow_fixture();
  MiniPlayback p;
  MiniFeedback fb = feedback();
  MiniCommand out;
  const MiniEvent e = {2, 19, 440000, 100};
  MiniScore baseline;
  cfg.settle_ticks = 3;
  assert(MiniScore_Start(&baseline, &e, 1, cfg.peak_ma) == SCORE_PLAYING);
  assert(MiniPlayback_Start(&p, &cfg, &e, 1) == PLAY_ACTIVE);
  for (unsigned i = 0; i < 24; ++i)
  {
    fb.adc_seq = fb.encoder_seq = i;
    assert(MiniPlayback_Prepare(&p) == PLAY_ACTIVE);
    uint32_t advanced = p.score.tick;
    assert(MiniPlayback_Prepare(&p) == PLAY_ACTIVE && advanced == p.score.tick);
    assert(MiniPlayback_Step(&p, &fb, &out) == PLAY_ACTIVE);
    assert(out.id_ref_ma == MiniScore_Next(&baseline));
  }
  fb.adc_seq = fb.encoder_seq = 24;
  fb.adc[0] += 10;
  fb.adc[1] -= 5;
  fb.adc[2] -= 5;
  assert(MiniPlayback_Step(&p, &fb, &out) == PLAY_SETTLE && !out.foc.ccr[0]);
  cfg.ff_mohm = 0;
  assert(MiniPlayback_Start(&p, &cfg, &e, 1) == PLAY_CONFIG);
  cfg.ff_mohm = 800;
  cfg.ff_uh = 2501;
  assert(MiniPlayback_Start(&p, &cfg, &e, 1) == PLAY_CONFIG);
}

static void test_stream(void)
{
  static MiniEvent long_test[MINI_EVENT_LIMIT];
  for (unsigned n = 0; n < MINI_EVENT_LIMIT; ++n)
    long_test[n] = (MiniEvent){(n/4U)*59U, 56U, 440000U + n, (uint8_t)(40 + n%70)};
  MiniScore array, stream;
  MiniEventQueue q;
  assert(MiniScore_Start(&array, long_test, MINI_EVENT_LIMIT, 300) == SCORE_PLAYING);
  assert(MiniQueue_Init(&q, array.count, array.end_tick, array.velocity_budget));
  while (q.loaded < MINI_QUEUE_CAPACITY)
    assert(MiniQueue_Push(&q, q.loaded, long_test[q.loaded]));
  assert(!MiniQueue_Push(&q, q.loaded, long_test[q.loaded]) && !q.invalid);
  assert(MiniScore_StartQueue(&stream, &q, 300) == SCORE_PLAYING);
  for (unsigned t = 0; t < array.end_tick; ++t)
  {
    if (q.loaded - q.consumed <= 8U)
      while (q.loaded < q.count && q.loaded-q.consumed < MINI_QUEUE_CAPACITY)
        assert(MiniQueue_Push(&q, q.loaded, long_test[q.loaded]));
    assert(MiniScore_Next(&stream) == MiniScore_Next(&array));
    assert(stream.state == array.state);
  }
  assert(q.consumed == MINI_EVENT_LIMIT && stream.state == SCORE_DONE);
  printf("Streaming: %lu events, %lu identical ticks, queue %zu bytes\n",
         (unsigned long)q.consumed, (unsigned long)stream.tick, sizeof q);

  assert(MiniQueue_Init(&q, 2, 600, 127));
  assert(!MiniQueue_Push(&q, 1, (MiniEvent){0,100,440000,127}) && q.invalid);
  assert(MiniQueue_Init(&q, 2, 600, 127));
  assert(MiniQueue_Push(&q, 0, (MiniEvent){0,100,440000,127}));
  MiniPlaybackConfig cfg = playback_fixture();
  MiniPlayback p;
  MiniFeedback fb = feedback();
  MiniCommand cmd;
  assert(MiniPlayback_StartQueue(&p, &cfg, &q) == PLAY_ACTIVE);
  assert(MiniPlayback_Step(&p, &fb, &cmd) == PLAY_SCORE && p.score.state == SCORE_STARVED);
  assert(MiniQueue_Push(&q, 1, (MiniEvent){500,100,440000,127}));
  assert(MiniPlayback_Step(&p, &fb, &cmd) == PLAY_SCORE && !cmd.foc.ccr[0]);
}

int main(void)
{
  test_schedule();
  test_stream();
  test_faults();
  test_preview_and_tail();
  test_load(0.8, 0.0004, 12000);
  test_load(0.6, 0.0003, 10000);
  test_load(1.1, 0.0006, 16000);
  puts("PASS: four voices, timing, mix limits, feedback latching, stop and tail");
}
