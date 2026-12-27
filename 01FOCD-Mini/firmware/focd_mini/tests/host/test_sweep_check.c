#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "step_check.h"

/* Two real U+W captures. Same high-side mask, different rotor history.
 * Exercise the exact arithmetic used to trip, without assuming a cause. */
static void replay_capture(void)
{
  const uint32_t ref[2][3] = {{33169,33072,33137},{33128,33091,33155}};
  const uint16_t raw[2][6][3] = {
    {{2073,2052,2087},{2081,2048,2083},{2079,2053,2080},
     {2085,2048,2079},{2088,2045,2079},{2086,2045,2081}},
    {{2074,2058,2079},{2064,2057,2090},{2062,2054,2092},
     {2066,2053,2094},{2065,2053,2095},{2068,2053,2094}}
  };
  StepWindow w[2] = {0};
  for (unsigned i = 0; i < 2; ++i)
  {
    for (unsigned j = 0; j < 6; ++j)
      assert(StepCheck_Accumulate(&w[i],5,raw[i][j],ref[i]));
  }
  assert(w[0].projection_sum == 5412 && w[0].cross_sum == 144);
  assert(w[1].projection_sum == 3986 && w[1].cross_sum == 2158);
  assert(StepCheck_Response(w) && !StepCheck_Response(w+1));
}

int main(void)
{
  replay_capture();
  const unsigned order[] = {1,3,2,6,4,5};
  unsigned cells = 0;
  assert(STEP_WINDOWS == 26 && STEP_SPACING_MS == 48 && STEP_REQUEST != 0x53545033U);
  for (unsigned i = 0; i < STEP_WINDOWS; ++i)
  {
    assert(StepCheck_Mask(i/2) == order[(i/2)%6]);
    assert(StepCheck_Period(i) == (i%2 ? 160 : 200));
    unsigned n = STEP_WINDOW_US / StepCheck_Period(i);
    assert(n <= STEP_MAX_SAMPLES && n*StepCheck_Period(i)+1000 < STEP_TIMEOUT_US);
    assert(STEP_TIMEOUT_US < STEP_SPACING_MS*1000U);
    cells += n;
  }
  assert(cells == 5850 && !StepCheck_Mask(13) && !StepCheck_Period(26));
  StepWindow w = {0};
  const uint16_t adc[] = {2090,2063,2063};
  const uint32_t baseline[] = {2072*16,2072*16,2072*16};
  for (unsigned i = 0; i < 250; ++i)
    assert(StepCheck_Accumulate(&w, 1, adc, baseline));
  assert(StepCheck_Response(&w) && w.projection_sum == 250*48*18);
  assert(!StepCheck_Accumulate(&w, 1, adc, baseline));
  printf("13 positions, 26 windows, %u slots, 2.5 us pulses, max 1.5625%% per active window\n",cells);
}
