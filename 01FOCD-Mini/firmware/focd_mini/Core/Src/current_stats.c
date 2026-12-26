#include "current_sync.h"
#include "mini_foc.h"

_Static_assert(MINI_FOC_HZ == 20000U, "review TIM2 period limits");

SyncState CurrentStats_Analyze(const SyncSamples *s, SyncStats *out)
{
  if (!out) return SYNC_UNSTABLE;
  *out = (SyncStats){0};
  if (!s) return SYNC_UNSTABLE;
  out->period_min = UINT16_MAX;
  out->cnt_min = MINI_FOC_ARR;
  for (unsigned k = 0; k < 3; ++k) out->low[k] = 4095;
  for (unsigned i = 0; i < SYNC_COUNT; ++i)
  {
    uint32_t cnt = s->timer[i] & 0x7fffU;
    if (s->timer[i] & 0x8000U) ++out->down;
    if (cnt < out->cnt_min) out->cnt_min = cnt;
    if (cnt > out->cnt_max) out->cnt_max = cnt;
    if (i)
    {
      uint32_t dt = (uint16_t)(s->time_us[i] - s->time_us[i-1]);
      if (dt < out->period_min) out->period_min = dt;
      if (dt > out->period_max) out->period_max = dt;
    }
    if (i < SYNC_DISCARD) continue;
    for (unsigned k = 0; k < 3; ++k)
    {
      uint16_t v = s->uvw[i][k];
      if (v < out->low[k]) out->low[k] = v;
      if (v > out->high[k]) out->high[k] = v;
    }
  }
  out->elapsed_us = (uint16_t)(s->time_us[SYNC_COUNT-1] - s->time_us[0]);
  const uint32_t expected = (SYNC_COUNT - 1U) * (1000000U / MINI_FOC_HZ);
  /* Timestamp includes ISR entry latency; don't infer trigger count from RCR. */
  if (out->down != SYNC_COUNT || out->cnt_max > MINI_FOC_CC4 ||
      out->period_min < 46U || out->period_max > 54U ||
      out->elapsed_us + 4U < expected || out->elapsed_us > expected + 4U)
    return SYNC_CADENCE;

  MiniAdcConfig adc = {0};
  for (unsigned k = 0; k < 3; ++k)
  {
    if (!out->low[k] || out->high[k] >= 4095) return SYNC_CLIPPED;
    if (out->high[k] - out->low[k] > SYNC_SPAN) return SYNC_UNSTABLE;
  }
  if (MiniAdc_Zero(&adc, s->uvw + SYNC_DISCARD, SYNC_CAL, SYNC_SPAN) != MINI_ADC_OK)
    return SYNC_BIAS;
  for (unsigned k = 0; k < 3; ++k)
  {
    uint32_t sum = 0;
    for (unsigned i = SYNC_DISCARD + SYNC_CAL; i < SYNC_COUNT; ++i) sum += s->uvw[i][k];
    out->check_mean[k] = (sum + SYNC_CHECK / 2U) / SYNC_CHECK;
    int32_t err = (int32_t)sum - adc.zero[k] * SYNC_CHECK;
    out->error_sum[k] = err;
    if (adc.zero[k] < 1920 || adc.zero[k] > 2176 ||
        err < -SYNC_DRIFT * SYNC_CHECK || err > SYNC_DRIFT * SYNC_CHECK)
      return SYNC_BIAS;
  }
  /* 仅在全部三相和独立验证段通过后提交本轮零点。 */
  for (unsigned k = 0; k < 3; ++k) out->zero[k] = adc.zero[k];
  return SYNC_PASS;
}
