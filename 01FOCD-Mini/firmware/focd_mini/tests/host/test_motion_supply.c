#include "motion_supply.h"
#undef NDEBUG
#include <assert.h>

int main(void)
{
  MotionSupplySelection s = {0};
  assert(!MotionSupply_Select(3300U, &s));
  assert(MotionSupply_Select(6900U, &s) && s.cells == 2U);
  assert(MotionSupply_Within(&s, 8500U) && !MotionSupply_Within(&s, 8501U));
  assert(!MotionSupply_Select(9000U, &s));
  assert(MotionSupply_Select(10350U, &s) && s.cells == 3U);
  assert(MotionSupply_Within(&s, 12800U));
  assert(!MotionSupply_Within(&s, 8000U) && s.cells == 3U);
  assert(!MotionSupply_Select(13001U, &s));
  return 0;
}
