#include "live_foc.h"

_Static_assert(sizeof(LiveFrame) == 32, "SWD trace layout");
_Static_assert(LIVE_PERIOD * MINI_FOC_HZ == 72000000U, "timer clock mismatch");

LiveFrame live_frames[LIVE_COUNT];
LiveMetrics live_metrics;

bool LiveFoc_Init(LiveControl *ctl, const uint32_t zero[3], uint32_t vdda, uint32_t bus_raw)
{
  if (!ctl || !zero || vdda < 3000U || vdda > 3550U || !bus_raw || bus_raw >= 4095U)
    return false;
  /* 模拟电角度直接走一对极映射。电流极性仅用于无电机计算验证。 */
  const MiniFocConfig profile = {
    .pole_pairs = 1, .direction = 1, .max_delta_count = 128,
    .min_bus_mv = 6500, .max_bus_mv = 8500, .max_current_ma = 500,
    .max_residual_ma = 120, .max_voltage_mv = 300, .guard_ticks = 90,
    .kp_q12 = 4096, .ki_step_q12 = 16
  };
  ctl->adc = (MiniAdcConfig){.vdda_mv = (uint16_t)vdda, .gain_mv_per_a = SYNC_GAIN_MV_A,
                             .polarity = 1};
  for (unsigned k = 0; k < 3; ++k)
  {
    if (zero[k] < 1920 || zero[k] > 2176) return false;
    ctl->adc.zero[k] = (uint16_t)zero[k];
  }
  ctl->bus_raw = (uint16_t)bus_raw;
  return MiniFoc_Init(&ctl->foc, &profile) == MINI_FOC_OK;
}

bool LiveFoc_Step(LiveControl *ctl, unsigned i, LiveFrame *f)
{
  if (!ctl || !f || i >= LIVE_COUNT) return false;
  const uint16_t counts[4] = {f->raw[0], f->raw[1], f->raw[2], ctl->bus_raw};
  MiniFocInput in={0};
  live_metrics.adc_rc = MiniAdc_Convert(&ctl->adc, counts, &in.adc);
  if (live_metrics.adc_rc != MINI_ADC_OK) return false;
  in.seq = i;
  in.angle_count = (uint16_t)((i % 128U) * 128U);
  in.valid = true;
  in.vd_ff_mv = 0;
  /* Zero, d-axis, q-axis and saturated-vector paths. No actuator sink. */
  in.id_ref_ma = i < 64 ? 0 : i < 192 ? 120 : i < 320 ? 0 : -220;
  in.iq_ref_ma = i < 192 ? 0 : i < 320 ? 120 : -360;
  MiniFocOutput out;
  live_metrics.foc_rc = MiniFoc_Step(&ctl->foc, &in, &out);
  if (live_metrics.foc_rc != MINI_FOC_OK) return false;
  f->id_ma = (int16_t)out.id_ma;
  f->iq_ma = (int16_t)out.iq_ma;
  f->vd_mv = (int16_t)out.vd_mv;
  f->vq_mv = (int16_t)out.vq_mv;
  for (unsigned k = 0; k < 3; ++k) f->ccr[k] = out.ccr[k];
  if (out.saturated) f->flags |= LIVE_SAT;
  return true;
}

SyncState LiveFoc_Analyze(void)
{
  LiveMetrics *m = &live_metrics;
  m->min_ccr = MINI_FOC_ARR;
  m->min_gap = UINT16_MAX;
  for (unsigned i = 0; i < LIVE_COUNT; ++i)
  {
    const LiveFrame *f = &live_frames[i];
    if (!(f->flags & LIVE_DOWN) || f->cnt > MINI_FOC_CC4) return SYNC_CADENCE;
    if (i)
    {
      const uint16_t gap = (uint16_t)(f->start - live_frames[i-1].start);
      if (gap < m->min_gap) m->min_gap = gap;
      if (gap > m->max_gap) m->max_gap = gap;
    }
    for (unsigned k = 0; k < 3; ++k)
    {
      if (f->ccr[k] < m->min_ccr) m->min_ccr = f->ccr[k];
      if (f->ccr[k] > m->max_ccr) m->max_ccr = f->ccr[k];
    }
    if (f->math_cycles > m->math_max) m->math_max = f->math_cycles;
    if (f->irq_cycles > m->irq_max) m->irq_max = f->irq_cycles;
    m->sum_cycles += f->irq_cycles;
    m->over_budget += f->irq_cycles > LIVE_BUDGET;
    m->missed_period += f->irq_cycles >= LIVE_PERIOD;
    m->late += !!(f->flags & LIVE_LATE);
    m->updates += !!(f->flags & LIVE_UPDATE);
    m->saturated += !!(f->flags & LIVE_SAT);
  }
  if (m->min_gap < LIVE_PERIOD - 216U || m->max_gap > LIVE_PERIOD + 216U ||
      m->missed_period || m->updates != LIVE_COUNT || m->late)
    return SYNC_CADENCE;
  if (m->min_ccr < 600 || m->max_ccr > 1200 || m->safety_violations)
    return SYNC_GPIO;
  return SYNC_PASS;
}
