#include "recital_model.h"

/* 2.5 ohm, 280 uH per phase, 20 kHz, floating neutral, 7.60 V.
 * Q15 coefficients exp(-R*Ts/L) and (1-exp(-R*Ts/L))/R.
 * This digital fixture never feeds the real sensor or drive path. */
_Static_assert(RECITAL_R_MOHM == 2500 && RECITAL_L_UH == 280 && MINI_FOC_HZ == 20000,
               "recalculate the discrete plant coefficients");
static int32_t round_div(int32_t n, int32_t d)
{
  return (n + (n < 0 ? -d/2 : d/2)) / d;
}

void RecitalModel_Init(RecitalModel *m, ModelSummary *summary)
{
  *m = (RecitalModel){0};
  *summary = (ModelSummary){.min_ccr = MINI_FOC_ARR, .digest = 2166136261U};
  const RecitalSurvey anchor = {.count = RECITAL_SURVEY, .ok = RECITAL_SURVEY,
                                 .first = 0x1234, .last = 0x1234};
  const MiniAdcConfig sensor = {.zero = {2048,2048,2048}, .vdda_mv = 3300,
                                .gain_mv_per_a = 300, .polarity = 1};
  summary->state = Recital_Start(&m->play, &anchor, &sensor);
}

MiniPlayState RecitalModel_Tick(RecitalModel *m, ModelSummary *s)
{
  if (s->state != PLAY_ACTIVE) return (MiniPlayState)s->state;
  MiniFeedback f = {.adc_seq = s->frames, .encoder_seq = s->frames,
                    .driver_ok = true, .ssi = {0x48,0xd0,0x12}, .adc = {0,0,0,725}};
  for (unsigned k = 0; k < 3; ++k)
    f.adc[k] = (uint16_t)(2048 + round_div(m->ua[k] * 819, 2200000));
  MiniCommand out;
  s->state = MiniPlayback_Step(&m->play, &f, &out);
  if (s->state != PLAY_ACTIVE) return (MiniPlayState)s->state;
  const uint16_t *ccr = out.foc.ccr;
  int32_t sum = ccr[0] + ccr[1] + ccr[2];
  for (unsigned k = 0; k < 3; ++k)
  {
    /* 64-bit accumulator covers transients beyond the configured current cap. */
    int64_t next = (int64_t)m->ua[k]*20969 + (int64_t)m->delayed_uv[k]*4720;
    m->ua[k] = (int32_t)((next + (next < 0 ? -16384 : 16384)) / 32768);
    m->delayed_uv[k] = round_div((3*(int)ccr[k]-sum)*38000, 27);
    if (ccr[k] < s->min_ccr) s->min_ccr = ccr[k];
    if (ccr[k] > s->max_ccr) s->max_ccr = ccr[k];
    s->digest = (s->digest ^ ccr[k]) * 16777619U;
  }
  s->digest = (s->digest ^ (uint32_t)out.id_ref_ma) * 16777619U;
  uint32_t d = (uint32_t)(out.foc.id_ma < 0 ? -out.foc.id_ma : out.foc.id_ma);
  uint32_t q = (uint32_t)(out.foc.iq_ma < 0 ? -out.foc.iq_ma : out.foc.iq_ma);
  if (d > s->peak_d) s->peak_d = d;
  if (q > s->peak_q) s->peak_q = q;
  int32_t error = out.id_ref_ma - out.foc.id_ma;
  s->error_energy += (uint32_t)(error * error);
  s->ref_energy += (uint32_t)(out.id_ref_ma * out.id_ref_ma);
  s->saturated += out.foc.saturated;
  s->notes = m->play.score.next;
  ++s->frames;
  return PLAY_ACTIVE;
}
