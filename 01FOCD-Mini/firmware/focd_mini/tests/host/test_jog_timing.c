#undef NDEBUG
#include <assert.h>
#include "bench_jog.h"

int main(void)
{
  const uint32_t start = UINT32_MAX - 507U;
  unsigned count = 0;
  for (uint32_t step = 0; step < 2000; ++step)
  {
    uint32_t now = start + step;
    JogState state = BenchJog_Due(now - start, count);
    if (state == JOG_RUNNING)
    {
      assert(step == 250U * count);
      ++count;
    }
    else if (step < 1000U) assert(state == JOG_IDLE);
    else assert(state == JOG_DONE);
  }
  assert(count == 5);
  assert(BenchJog_Due(252, 1) == JOG_RUNNING);
  assert(BenchJog_Due(253, 1) == JOG_TIMING);
  assert(BenchJog_Due(1000, 1) == JOG_TIMING);
  assert(BenchJog_Due(0, UINT32_MAX) == JOG_DONE);
  assert(JOG_WIDTH == 45 && JOG_FRAMES * JOG_PERIOD_US == 8000);
  assert(JOG_SEGMENTS * JOG_FRAMES * JOG_WIDTH == 36000);
}
