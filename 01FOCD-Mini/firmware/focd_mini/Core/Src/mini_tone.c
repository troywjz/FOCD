#include "mini_tone.h"
#include "mini_foc.h"
#include <stddef.h>

#define TICKS_PER_MS (MINI_FOC_HZ / 1000U)
#define EDGE_TICKS (5U * TICKS_PER_MS)
_Static_assert(MINI_FOC_HZ % 1000U == 0U, "integer ticks per millisecond required");

/* Exact outputs of the existing uint32 Q15 smoothstep for dist=0..99 and
 * envelope_samples=100. One uint16 per 20 kHz tick costs 200 bytes of Flash
 * and adds no per-voice state. Values stay in [0,32767]. */
_Static_assert(MINI_FOC_HZ == 20000U && EDGE_TICKS == 100U,
               "recompute the exact 5 ms envelope table for this FOC rate");
static const uint16_t kEdgeEnvelopeQ15[100] = {
  0, 8, 38, 85, 151, 234, 336, 457, 593, 747,
  915, 1100, 1299, 1515, 1746, 1989, 2245, 2516, 2801, 3096,
  3406, 3725, 4057, 4401, 4755, 5120, 5490, 5874, 6265, 6667,
  7075, 7492, 7915, 8349, 8785, 9230, 9681, 10136, 10597, 11062,
  11532, 12005, 12482, 12964, 13447, 13931, 14420, 14908, 15400, 15891,
  16384, 16873, 17365, 17855, 18344, 18831, 19317, 19800, 20280, 20759,
  21231, 21702, 22167, 22627, 23084, 23534, 23977, 24415, 24847, 25271,
  25688, 26097, 26497, 26890, 27273, 27648, 28009, 28363, 28706, 29038,
  29358, 29667, 29963, 30248, 30518, 30776, 31020, 31249, 31465, 31664,
  31849, 32018, 32171, 32308, 32427, 32529, 32614, 32680, 32728, 32757
};
_Static_assert(sizeof(kEdgeEnvelopeQ15) / sizeof(kEdgeEnvelopeQ15[0]) == EDGE_TICKS,
               "5 ms envelope table length must match EDGE_TICKS");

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
    uint32_t envelope;
    if (tone->envelope_samples == EDGE_TICKS)
      envelope = kEdgeEnvelopeQ15[dist];
    else
    {
      uint32_t x = (dist << 15) / tone->envelope_samples;
      uint32_t x2 = (x * x) >> 15;
      envelope = (x2 * (98304U - 2U*x)) >> 15;
    }
    amplitude = (amplitude * envelope) >> 15;
  }
  int32_t sample = amplitude ? MiniFoc_SinQ15((uint16_t)(tone->phase >> 16)) * (int32_t)amplitude : 0;
  tone->phase += tone->phase_step;
  if (++tone->sample_index == tone->sample_count) tone->active = false;
  return sample / 32767;
}
