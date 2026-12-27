#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "step_check.h"

static const uint32_t baseline[] = {2073*16,2071*16,2074*16};
static StepWindow check(unsigned mask, const int d[3])
{
  StepWindow w = {0};
  uint16_t raw[3];
  for (unsigned j = 0; j < 3; ++j) raw[j] = baseline[j]/16 + d[j];
  for (unsigned j = 0; j < STEP_BATCH; ++j)
    assert(StepCheck_Accumulate(&w, mask, raw, baseline));
  return w;
}

int main(void)
{
  const unsigned masks[] = {1,3,2,6,4,5,1};
  for (unsigned m = 0; m <= 7; ++m)
    assert(StepCheck_Compares(m&1 ? 1260 : 1440, m&2 ? 1260 : 1440,
                              m&4 ? 1260 : 1440, 1440) == (m != 7));
  assert(!StepCheck_Compares(0,1440,1440,1440));
  assert(!StepCheck_Compares(1440,1259,1440,1440));
  assert(!StepCheck_Compares(1440,1440,1261,1440));
  const int ideal[][3] = {
    {12,-6,-6},{6,6,-12},{-6,12,-6},{-12,6,6},{-6,-6,12},{6,-12,6}
  };
  unsigned total = 0;
  for (unsigned i = 0; i < STEP_WINDOWS; ++i)
  {
    unsigned k = i/STEP_REPEATS, mask = StepCheck_Mask(k);
    assert(mask == masks[k] && StepCheck_Period(i) >= 125);
    unsigned cells = 8000/StepCheck_Period(i);
    assert(cells <= STEP_MAX_SAMPLES && cells >= STEP_BATCH);
    total += cells;
    StepWindow w = check(mask, ideal[k%6]);
    assert(StepCheck_Response(&w) && w.projection_sum == 12*48*STEP_BATCH);
    w = check(mask, ideal[(k+3)%6]);
    assert(!StepCheck_Response(&w));
    w = check(mask, ideal[(k+1)%6]);
    assert(!StepCheck_Response(&w));
  }
  assert(total == 1078 && StepCheck_Period(STEP_WINDOWS) == 0 && !StepCheck_Mask(7));
  StepWindow w = check(1, (int[]){2,2,2});
  assert(!StepCheck_Response(&w));
  w = check(1, (int[]){4,-2,-2});
  assert(StepCheck_Response(&w));
  w = check(1, (int[]){2,-1,-1});
  assert(!StepCheck_Response(&w));
  w = check(1, (int[]){12,-12,0});
  assert(!StepCheck_Response(&w));
  uint16_t bad[] = {4095,2071,2074};
  assert(!StepCheck_Accumulate(&w, 1, bad, baseline));
  assert(!StepCheck_Accumulate(&w, 7, bad, baseline));
  assert(!StepCheck_Accumulate(&w, 2, bad, baseline));
  printf("checked six sectors, capture limits, sign, missing phase, weak and common mode; %u slots\n",total);
}
