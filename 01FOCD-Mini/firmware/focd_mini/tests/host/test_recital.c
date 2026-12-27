#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "mini_recital.h"
#include "recital_model.h"
#include "rl_plant.h"

static const MiniAdcConfig adc = {
  .zero = {2046, 2051, 2049}, .gain_mv_per_a = 300, .polarity = 1, .vdda_mv = 3300
};

static RecitalSurvey stationary(void)
{
  RecitalSurvey s = {0};
  const Mt6701Sample e = {.angle = 0x1234};
  for (unsigned i = 0; i < RECITAL_SURVEY; ++i) Recital_Observe(&s, MINI_SPI_OK, &e);
  assert(Recital_Stationary(&s));
  return s;
}

static void test_sensor(void)
{
  /* Motor connected, mode 1. Raw SSI excluding the diagnostic return byte. */
  const unsigned frames[16] = {
    0xA3249B,0xA322B3,0xA31A9F,0xA312BC,0xA2FC92,0xA2EE8F,0xA2EE8F,0xA2F299,
    0xA2FABA,0xA2F299,0xA2F6A9,0xA2EC97,0xA2E8A7,0xA2E29C,0xA2E6AC,0xA2E084
  };
  RecitalSurvey s = {0};
  MiniPlayback p;
  for (unsigned i = 0; i < 16; ++i)
  {
    const unsigned w = frames[i];
    uint8_t rx[3] = {w >> 16, w >> 8, w};
    Mt6701Sample e;
    MiniSpiResult rc = Mt6701_Decode(rx, &e);
    assert(rc == MINI_SPI_MAGNET);
    Recital_Observe(&s, rc, &e);
  }
  assert(!s.crc && s.weak == 16 && s.lost == 11 && !s.ok);
  assert(Recital_Start(&p, &s, &adc) == PLAY_ENCODER);
  assert(!p.tick && !p.prepared && !p.foc.started);
  Mt6701Sample e = {.angle = 16380};
  s = (RecitalSurvey){0};
  for (unsigned i = 0; i < RECITAL_SURVEY - 1; ++i) Recital_Observe(&s, MINI_SPI_OK, &e);
  assert(!Recital_Stationary(&s));
  RecitalSurvey bad = s;
  Recital_Observe(&bad, MINI_SPI_CRC, &e);
  assert(!Recital_Stationary(&bad) && bad.crc == 1);
  bad = s;
  e.angle = 29;
  Recital_Observe(&bad, MINI_SPI_OK, &e);
  assert(!Recital_Stationary(&bad) && bad.excursion == 33);
  e.angle = 28;
  Recital_Observe(&s, MINI_SPI_OK, &e);
  assert(Recital_Stationary(&s) && s.excursion == 32);
  MiniAdcConfig invalid = adc;
  invalid.zero[1] = 4095;
  assert(Recital_Start(&p, &s, &invalid) == PLAY_CONFIG);
  assert(Recital_Start(&p, &s, &adc) == PLAY_ACTIVE);
  MiniFeedback f = {.adc = {2046,2051,2049,726}, .driver_ok = true, .ssi = {0x48,0xd0,0x12}};
  MiniCommand out;
  assert(MiniPlayback_Step(&p, &f, &out) == PLAY_MOTION);
  assert(!p.tick && !out.foc.ccr[0]);
  s = stationary();
  assert(Recital_Start(&p, &s, &adc) == PLAY_ACTIVE);
  assert(MiniPlayback_Prepare(&p) == PLAY_ACTIVE);
  f.ssi[0] = 0xa3; f.ssi[1] = 0x24; f.ssi[2] = 0x9b;
  assert(MiniPlayback_Step(&p, &f, &out) == PLAY_ENCODER);
  assert(!out.foc.ccr[0] && !p.prepared);
}

/* Sensitivity only. Unknown pair order, no meter correction. Use all six
 * assignments and a floating star point with equal phase inductances.
 * Substep the same one-tick delayed voltage as the balanced RL fixture. */
static void advance_asymmetric(RlPlant *plant, const double r[3], const uint16_t ccr[3])
{
  double ma[3] = {plant->ma[0], plant->ma[1], plant->ma[2]};
  for (unsigned step = 0; step < 32; ++step)
  {
    double emf[3], neutral = 0;
    for (unsigned k = 0; k < 3; ++k)
    {
      emf[k] = plant->pending_mv[k] - ma[k] * r[k];
      neutral += emf[k] / 3;
    }
    for (unsigned k = 0; k < 3; ++k)
      ma[k] += (emf[k] - neutral) / (32 * MINI_FOC_HZ * 280e-6);
  }
  assert(fabs(ma[0] + ma[1] + ma[2]) < 1e-6);
  assert(RlPlant_Advance(plant, ccr));
  for (unsigned k = 0; k < 3; ++k) plant->ma[k] = ma[k];
}

static void simulate(double r, double l, unsigned mv, const double *phases)
{
  RecitalSurvey s = stationary();
  RlPlant plant;
  MiniPlayback p;
  assert(RlPlant_Init(&plant, r, l, mv));
  assert(Recital_Start(&p, &s, &adc) == PLAY_ACTIVE);
  MiniFeedback f = {.driver_ok = true, .ssi = {0x48,0xd0,0x12}};
  unsigned peak = 0, sat = 0, qpeak = 0;
  double err = 0, signal = 0;
  int prev = 0;
  for (unsigned i = 0; i <= 18400; ++i)
  {
    assert(MiniPlayback_Prepare(&p) == PLAY_ACTIVE);
    assert(RlPlant_Sample(&plant, f.adc));
    f.encoder_seq = f.adc_seq = i;
    MiniCommand out;
    MiniPlayState state = MiniPlayback_Step(&p, &f, &out);
    if (i == 18400)
    {
      assert(state == PLAY_DONE && p.score.next == recital_event_count);
      for (unsigned k = 0; k < 3; ++k) assert(!out.foc.ccr[k]);
      break;
    }
    assert(state == PLAY_ACTIVE && abs(out.id_ref_ma) <= RECITAL_PEAK_MA);
    if ((unsigned)abs(out.foc.iq_ma) > qpeak) qpeak = abs(out.foc.iq_ma);
    int d = out.foc.id_ma - out.id_ref_ma;
    err += d * d;
    signal += out.id_ref_ma * out.id_ref_ma;
    if ((unsigned)abs(out.foc.id_ma) > peak) peak = abs(out.foc.id_ma);
    sat += out.foc.saturated;
    assert(abs(out.id_ref_ma - prev) < 15);
    prev = out.id_ref_ma;
    if (phases) advance_asymmetric(&plant, phases, out.foc.ccr);
    else assert(RlPlant_Advance(&plant, out.foc.ccr));
  }
  if (phases) printf("phase R %.2f/%.2f/%.2f ohm", phases[0], phases[1], phases[2]);
  else printf("2804 RL %.2f ohm", r);
  printf(" %.0f uH %u mV 18400 ticks: peak %u mA, q peak %u mA, RMS error %.2f mA, saturation %u\n",
         l*1e6, mv, peak, qpeak, sqrt(err/18400), sat);
  assert(signal > 1e6 && peak >= 35 && peak < RECITAL_MAX_PHASE_MA && !sat);
  assert(qpeak < (phases ? 15U : 6U));
  if (r == 2.5) assert(sqrt(err/18400) < (phases ? 12.0 : 4.0));
}

int main(void)
{
  RecitalModel model;
  ModelSummary summary;
  RecitalModel_Init(&model, &summary);
  while (RecitalModel_Tick(&model, &summary) == PLAY_ACTIVE) assert(summary.frames <= 18400);
  assert(summary.state == PLAY_DONE && summary.frames == 18400 && summary.notes == 6);
  assert(summary.error_energy < 4*summary.frames && !summary.saturated);
  printf("Model 18400 ticks: digest %08X, peak d/q %u/%u, CCR %u..%u, ref/errors %u/%u\n",
         summary.digest, summary.peak_d, summary.peak_q, summary.min_ccr, summary.max_ccr,
         summary.ref_energy, summary.error_energy);
  test_sensor();
  simulate(2.5, 280e-6, 6600, NULL);
  simulate(2.5, 280e-6, 7604, NULL);
  simulate(2.5, 280e-6, 8400, NULL);
  simulate(1.25, 140e-6, 7604, NULL);
  const double pairs[] = {4.9, 3.9, 5.0};
  const double half = (pairs[0] + pairs[1] + pairs[2]) / 2;
  for (unsigned i = 0; i < 3; ++i)
    for (unsigned j = 0; j < 3; ++j)
      if (i != j)
      {
        const double phases[] = {half - pairs[i], half - pairs[j], half - pairs[3-i-j]};
        simulate(2.5, 280e-6, 7604, phases);
      }
  return 0;
}
