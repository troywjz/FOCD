#include "mini_tone.h"
#include "mini_foc.h"
#include <stddef.h>

#define TICKS_PER_MS (MINI_FOC_HZ / 1000U)
#define EDGE_TICKS (5U * TICKS_PER_MS)
_Static_assert(MINI_FOC_HZ % 1000U == 0U, "integer ticks per millisecond required");

bool MiniTone_Start(MiniTone *tone, uint32_t freq_mhz,
                    uint32_t duration_ms, uint16_t peak_ma)
{
  uint32_t ticks = duration_ms > UINT32_MAX / TICKS_PER_MS ? 0U : duration_ms * TICKS_PER_MS;
  return MiniTone_StartTicks(tone, freq_mhz, ticks, peak_ma);
}

bool MiniTone_StartTicks(MiniTone *tone, uint32_t freq_mhz,
                         uint32_t ticks, uint16_t peak_ma)
{
  if (!tone) return false;
  const uint32_t scale = MINI_FOC_HZ * 1000U;
  if (ticks < 2U || freq_mhz >= scale / 2U || (!freq_mhz && peak_ma))
  {
    *tone = (MiniTone){0};
    return false;
  }

  return MiniTone_StartStep(tone,MiniTone_PhaseStep(freq_mhz),ticks,peak_ma);
}
uint32_t MiniTone_PhaseStep(uint32_t freq_mhz)
{
  /* Round once at event start. Full 32-bit DDS phase avoids pitch drift. */
  /* 2^32 / 20000000 = 215 - 19659/78125. Split the product so it fits
   * uint32_t even for four simultaneous attacks on a Cortex-M3. */
  _Static_assert(MINI_FOC_HZ == 20000U, "recompute DDS fraction");
  uint32_t q = freq_mhz / 78125U;
  uint32_t r = freq_mhz % 78125U;
  return freq_mhz * 215U - q * 19659U - (r * 19659U + 39062U) / 78125U;
}
bool MiniTone_StartStep(MiniTone *tone,uint32_t phase_step,uint32_t ticks,uint16_t peak_ma)
{
  if(!tone)return false;
  if(ticks<2U || phase_step>=0x80000000U || (!phase_step && peak_ma))
  {*tone=(MiniTone){0};return false;}
  tone->phase_step=phase_step;
  tone->phase = 0;
  tone->sample_index = 0;
  tone->sample_count = ticks;
  tone->envelope_samples = tone->sample_count < 2U * EDGE_TICKS
                            ? (uint16_t)(tone->sample_count / 2U) : EDGE_TICKS;
  tone->peak_ma = peak_ma;
  tone->active = true;
  return true;
}

int32_t MiniTone_Next(MiniTone *tone)
{
  if (!tone || !tone->active) return 0;
  uint32_t tail = tone->sample_count - 1U - tone->sample_index;
  uint32_t dist = tone->sample_index < tail ? tone->sample_index : tail;
  uint32_t amplitude = tone->peak_ma;
  /* The smoothstep endpoints are exactly zero. Preserve phase/tick updates
   * while avoiding divisions and sine lookup for these silent samples. */
  if(dist==0U)amplitude=0U;
  else if (dist < tone->envelope_samples)
  {
    /* Q15 smoothstep with exact zero endpoints. */
    uint32_t x = (dist << 15) / tone->envelope_samples;
    uint32_t x2 = (x * x) >> 15;
    uint32_t envelope = (x2 * (98304U - 2U*x)) >> 15;
    amplitude = (amplitude * envelope) >> 15;
  }
  int32_t sample = amplitude ? MiniFoc_SinQ15((uint16_t)(tone->phase >> 16)) * (int32_t)amplitude : 0;
  tone->phase += tone->phase_step;
  if (++tone->sample_index == tone->sample_count) tone->active = false;
  return sample / 32767;
}
