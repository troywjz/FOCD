#include "motion_guard.h"

#include <stddef.h>

static MotionGuardDecision trip(MotionGuard *guard, MotionGuardFault fault)
{
  guard->fault = fault;
  return MOTION_GUARD_TRIP;
}

bool MotionGuard_Init(MotionGuard *guard, uint32_t now_us, uint32_t now_ms,
                      uint32_t control_frame)
{
  if (guard == NULL) return false;
  guard->last_feed_us = now_us;
  guard->last_feed_ms = now_ms;
  guard->last_feed_frame = control_frame;
  guard->fault = MOTION_GUARD_FAULT_NONE;
  guard->initialized = true;
  return true;
}

MotionGuardDecision MotionGuard_Poll(
    MotionGuard *guard, uint32_t now_us, uint32_t now_ms,
    uint32_t control_frame, uint32_t last_frame_us,
    bool scheduler_enabled, bool output_structure_ok,
    bool watchdog_config_ok, bool inhibited_verified)
{
  uint32_t elapsed_us, elapsed_ms, frame_age;
  uint32_t wall_ms, clock_delta;

  if (guard == NULL) return MOTION_GUARD_TRIP;
  if (guard->fault != MOTION_GUARD_FAULT_NONE) return MOTION_GUARD_TRIP;
  if (!guard->initialized)
    return trip(guard, MOTION_GUARD_FAULT_BAD_ARGUMENT);
  if (!output_structure_ok)
    return trip(guard, MOTION_GUARD_FAULT_OUTPUT_STRUCTURE);
  if (!watchdog_config_ok)
    return trip(guard, MOTION_GUARD_FAULT_WATCHDOG_CONFIG);
  if (!scheduler_enabled && !inhibited_verified)
    return trip(guard, MOTION_GUARD_FAULT_NOT_INHIBITED);

  elapsed_us = (uint32_t)(now_us - guard->last_feed_us);
  elapsed_ms = (uint32_t)(now_ms - guard->last_feed_ms);
  /* The platform extends wall_us across wraps. Intervals are bounded far
   * below half the uint32 range, so unsigned deltas remain unambiguous. */
  if (elapsed_us >= MOTION_GUARD_FEED_DEADLINE_US ||
      elapsed_ms >= (MOTION_GUARD_FEED_DEADLINE_US / 1000U))
    return trip(guard, MOTION_GUARD_FAULT_FEED_DEADLINE);

  if (scheduler_enabled) {
    frame_age = (uint32_t)(now_us - last_frame_us);
    if (frame_age > MOTION_GUARD_MAX_FRAME_AGE_US)
      return trip(guard, MOTION_GUARD_FAULT_FRAME_STALE);
  }

  if (elapsed_us < MOTION_GUARD_FEED_INTERVAL_US &&
      elapsed_ms < (MOTION_GUARD_FEED_INTERVAL_US / 1000U))
    return MOTION_GUARD_WAIT;

  /* Reaching the interval on only one clock means the other clock stopped
   * or drifted. Check this before any possible hardware refresh. */
  wall_ms = elapsed_us / 1000U;
  clock_delta = elapsed_ms > wall_ms ? elapsed_ms - wall_ms : wall_ms - elapsed_ms;
  if (clock_delta > MOTION_GUARD_CLOCK_TOLERANCE_MS)
    return trip(guard, MOTION_GUARD_FAULT_CLOCK_DISAGREEMENT);
  if (elapsed_us < MOTION_GUARD_FEED_INTERVAL_US || elapsed_ms < 50U)
    return MOTION_GUARD_WAIT;

  if (scheduler_enabled && control_frame == guard->last_feed_frame)
    return trip(guard, MOTION_GUARD_FAULT_FRAME_STALLED);

  guard->last_feed_us = now_us;
  guard->last_feed_ms = now_ms;
  guard->last_feed_frame = control_frame;
  return MOTION_GUARD_FEED;
}
