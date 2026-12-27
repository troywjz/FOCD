#undef NDEBUG
#include <assert.h>
#include <stdint.h>

#include "motion_guard.h"

static MotionGuardDecision poll(MotionGuard *g, uint32_t us, uint32_t ms,
                                uint32_t frame, uint32_t frame_us,
                                bool active, bool outputs, bool wdg,
                                bool inhibited)
{
  return MotionGuard_Poll(g, us, ms, frame, frame_us, active, outputs, wdg,
                          inhibited);
}

static void test_active_and_idle(void)
{
  MotionGuard g;
  assert(MotionGuard_Init(&g, 1000U, 1U, 7U));
  assert(poll(&g, 50999U, 50U, 8U, 50999U, true, true, true, false) ==
         MOTION_GUARD_WAIT);
  assert(poll(&g, 51000U, 51U, 8U, 51000U, true, true, true, false) ==
         MOTION_GUARD_FEED);
  assert(poll(&g, 101000U, 101U, 8U, 101000U, true, true, true, false) ==
         MOTION_GUARD_TRIP);
  assert(g.fault == MOTION_GUARD_FAULT_FRAME_STALLED);

  assert(MotionGuard_Init(&g, 2000U, 2U, 4U));
  assert(poll(&g, 52000U, 52U, 4U, 0U, false, true, true, true) ==
         MOTION_GUARD_FEED);

  assert(MotionGuard_Init(&g, 0U, 0U, 0U));
  assert(poll(&g, 50000U, 50U, 1U, 49800U, true, true, true, false) ==
         MOTION_GUARD_FEED);
  assert(MotionGuard_Init(&g, 0U, 0U, 0U));
  assert(poll(&g, 50000U, 50U, 1U, 49799U, true, true, true, false) ==
         MOTION_GUARD_TRIP);
  assert(g.fault == MOTION_GUARD_FAULT_FRAME_STALE);
}

static void test_invalid_and_stale(void)
{
  MotionGuard g;
  assert(MotionGuard_Init(&g, 0U, 0U, 0U));
  assert(poll(&g, 50U, 0U, 1U, 0U, true, false, true, false) ==
         MOTION_GUARD_TRIP);
  assert(g.fault == MOTION_GUARD_FAULT_OUTPUT_STRUCTURE);
  assert(poll(&g, 50000U, 50U, 1U, 50000U, true, true, true, false) ==
         MOTION_GUARD_TRIP);

  assert(MotionGuard_Init(&g, 0U, 0U, 0U));
  assert(poll(&g, 50U, 0U, 1U, 0U, true, true, false, false) ==
         MOTION_GUARD_TRIP);
  assert(g.fault == MOTION_GUARD_FAULT_WATCHDOG_CONFIG);

  assert(MotionGuard_Init(&g, 100U, 0U, 1U));
  assert(poll(&g, 101U, 0U, 2U, 300U, true, true, true, false) ==
         MOTION_GUARD_TRIP);
  assert(g.fault == MOTION_GUARD_FAULT_FRAME_STALE);

  assert(MotionGuard_Init(&g, 0U, 0U, 0U));
  assert(poll(&g, 1U, 0U, 0U, 2U, false, true, true, false) ==
         MOTION_GUARD_TRIP);
  assert(g.fault == MOTION_GUARD_FAULT_NOT_INHIBITED);
}

static void test_clocks_and_deadline(void)
{
  MotionGuard g;
  assert(MotionGuard_Init(&g, 0U, 0U, 0U));
  assert(poll(&g, 50000U, 0U, 1U, 50000U, true, true, true, false) ==
         MOTION_GUARD_TRIP);
  assert(g.fault == MOTION_GUARD_FAULT_CLOCK_DISAGREEMENT);

  assert(MotionGuard_Init(&g, 0U, 0U, 0U));
  assert(poll(&g, 0U, 50U, 1U, 0U, true, true, true, false) ==
         MOTION_GUARD_TRIP);
  assert(g.fault == MOTION_GUARD_FAULT_CLOCK_DISAGREEMENT);

  assert(MotionGuard_Init(&g, 0U, 0U, 0U));
  assert(poll(&g, 200000U, 200U, 1U, 200000U, true, true, true, false) ==
         MOTION_GUARD_TRIP);
  assert(MotionGuard_Init(&g, 0U, 0U, 0U));
  assert(poll(&g, 200001U, 200U, 1U, 200001U, true, true, true, false) ==
         MOTION_GUARD_TRIP);
  assert(g.fault == MOTION_GUARD_FAULT_FEED_DEADLINE);

  assert(MotionGuard_Init(&g, 0U, 0U, 0U));
  assert(poll(&g, 50000U, 0U, 0U, 50000U, false, true, true, true) ==
         MOTION_GUARD_TRIP);
  assert(g.fault == MOTION_GUARD_FAULT_CLOCK_DISAGREEMENT);
}

static void test_wraps_and_latch(void)
{
  MotionGuard g;
  const uint32_t us0 = UINT32_MAX - 24999U;
  const uint32_t ms0 = UINT32_MAX - 24U;
  assert(MotionGuard_Init(&g, us0, ms0, UINT32_MAX));
  assert(poll(&g, us0 + 50000U, ms0 + 50U, 0U, us0 + 50000U,
              true, true, true, false) == MOTION_GUARD_FEED);

  assert(MotionGuard_Init(&g, 0U, 0U, 1U));
  assert(poll(&g, 50000U, 50U, 1U, 50000U, true, true, true, false) ==
         MOTION_GUARD_TRIP);
  assert(poll(&g, 100000U, 100U, 2U, 100000U, true, true, true, false) ==
         MOTION_GUARD_TRIP);
  assert(g.fault == MOTION_GUARD_FAULT_FRAME_STALLED);
}

int main(void)
{
  test_active_and_idle();
  test_invalid_and_stale();
  test_clocks_and_deadline();
  test_wraps_and_latch();
  return 0;
}
