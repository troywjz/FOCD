#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "current_sync.h"

static SyncSamples samples;

int main(void)
{
  SyncStats stats;
  for (unsigned i = 0; i < SYNC_COUNT; ++i)
  {
    samples.time_us[i] = (uint16_t)(60000U + i * 50U);
    samples.timer[i] = 0x8000U | 1220U;
    for (unsigned k = 0; k < 3; ++k)
      samples.uvw[i][k] = i < SYNC_DISCARD ? 4095 : 2070 + k + (i & 1U);
  }
  assert(CurrentStats_Analyze(&samples, &stats) == SYNC_PASS);
  assert(stats.zero[0] == 2071 && stats.zero[2] == 2073 && stats.elapsed_us == 19950);
  for (unsigned i = SYNC_DISCARD + SYNC_CAL; i < SYNC_COUNT; ++i)
    samples.uvw[i][2] += 10;
  assert(CurrentStats_Analyze(&samples, &stats) == SYNC_BIAS && !stats.zero[0]);
  samples.uvw[SYNC_COUNT-1][0] = 2200;
  assert(CurrentStats_Analyze(&samples, &stats) == SYNC_UNSTABLE);
  samples.uvw[SYNC_COUNT-1][0] = 4095;
  assert(CurrentStats_Analyze(&samples, &stats) == SYNC_CLIPPED && !stats.zero[1]);
  samples.timer[5] = 1220;
  assert(CurrentStats_Analyze(&samples, &stats) == SYNC_CADENCE);
  samples.timer[5] |= 0x8000;
  samples.time_us[64] += 25;
  assert(CurrentStats_Analyze(&samples, &stats) == SYNC_CADENCE);
  puts("PASS: 20 kHz cadence, wrap, independent bias check, clipping, spread and double trigger");
}
