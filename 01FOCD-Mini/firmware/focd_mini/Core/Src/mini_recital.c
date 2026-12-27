#include "mini_recital.h"
#include <stddef.h>

/* Original short pitch check. All frequencies are mHz. Starts and rests
 * are exact ticks, and the final note is allowed to decay before stopping. */
_Static_assert(MINI_FOC_HZ == 20000U, "review timing of rehearsal");
const MiniEvent recital_events[] = {
  {0,     2500, 523251, 112}, {3000,  1700, 783991,  94},
  {5200,  3100, 659255, 117}, {8900,  1900, 493883,  98},
  {11300, 2000, 587330, 105}, {14000, 4200, 523251, 120}
};
const uint32_t recital_event_count = sizeof recital_events / sizeof recital_events[0];

void Recital_Observe(RecitalSurvey *s, MiniSpiResult result, const Mt6701Sample *enc)
{
  if (!s) return;
  ++s->count;
  if (!enc || (result == MINI_SPI_OK && (enc->angle >= 16384U || (enc->mg & ~4U))))
    result = MINI_SPI_INVALID;
  if (result != MINI_SPI_OK)
  {
    if (!s->first_error) s->first_error = result;
    if (result == MINI_SPI_CRC) ++s->crc;
    else if (result == MINI_SPI_MAGNET)
    {
      if ((enc->mg & 3U) == 2U) ++s->weak;
      if ((enc->mg & 3U) == 1U) ++s->strong;
      if (enc->mg & 8U) ++s->lost;
    }
    else ++s->invalid;
    return;
  }
  if (!s->ok) s->first = enc->angle;
  s->last = enc->angle;
  uint32_t delta = (s->last - s->first) & 0x3fffU;
  if (delta > 8192U) delta = 16384U - delta;
  if (delta > s->excursion) s->excursion = delta;
  ++s->ok;
}

bool Recital_Stationary(const RecitalSurvey *s)
{
  return s && s->count == RECITAL_SURVEY && s->ok == s->count && !s->first_error &&
         s->first < 16384U && s->last < 16384U && s->excursion <= RECITAL_REST_COUNTS;
}

MiniPlayState Recital_Start(MiniPlayback *p, const RecitalSurvey *s, const MiniAdcConfig *adc)
{
  if (!p) return PLAY_CONFIG;
  if (!Recital_Stationary(s))
  {
    *p = (MiniPlayback){.state = PLAY_ENCODER};
    return p->state;
  }
  if (!adc || adc->vdda_mv < 3000U || adc->vdda_mv > 3550U ||
      adc->gain_mv_per_a != 300 || (adc->polarity != 1 && adc->polarity != -1))
    return MiniPlayback_Start(p, NULL, NULL, 0);
  for (unsigned k = 0; k < 3; ++k)
    if (adc->zero[k] < 1920U || adc->zero[k] > 2176U)
      return MiniPlayback_Start(p, NULL, NULL, 0);

  const MiniPlaybackConfig cfg = {
    .adc = *adc, .foc = {
      .pole_pairs = RECITAL_POLE_PAIRS, .zero_count = (uint16_t)s->first,
      .direction = 1, .max_delta_count = 16, .min_bus_mv = 6500, .max_bus_mv = 8500,
      .max_current_ma = RECITAL_MAX_PHASE_MA, .max_residual_ma = 75,
      .max_voltage_mv = RECITAL_MAX_MV, .guard_ticks = 90,
      .kp_q12 = 2458, .ki_step_q12 = 512
    },
    .peak_ma = RECITAL_PEAK_MA, .max_iq_ma = 45, .phase_rms_ma = 55,
    .max_motion_counts = RECITAL_REST_COUNTS, .max_saturated_ticks = 4,
    .max_vbat_age_ticks = 600, .settle_ticks = RECITAL_SETTLE, .settled_ma = 30,
    .ff_mohm = RECITAL_R_MOHM, .ff_uh = RECITAL_L_UH
  };
  MiniPlayState state = MiniPlayback_Start(p, &cfg, recital_events, recital_event_count);
  if (state == PLAY_ACTIVE)
  {
    /* Also check for shaft motion between the survey and the very first ADC trigger. */
    p->start_count = (uint16_t)s->first;
    p->anchor_set = true;
  }
  return state;
}
