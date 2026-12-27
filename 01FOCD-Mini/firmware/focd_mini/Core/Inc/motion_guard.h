#ifndef MOTION_GUARD_H
#define MOTION_GUARD_H

#include <stdbool.h>
#include <stdint.h>

#define MOTION_GUARD_FEED_INTERVAL_US 50000U
#define MOTION_GUARD_FEED_DEADLINE_US 200000U
#define MOTION_GUARD_MAX_FRAME_AGE_US 200U
#define MOTION_GUARD_CLOCK_TOLERANCE_MS 2U

typedef enum {
  MOTION_GUARD_WAIT = 0,
  MOTION_GUARD_FEED,
  MOTION_GUARD_TRIP
} MotionGuardDecision;

typedef enum {
  MOTION_GUARD_FAULT_NONE = 0,
  MOTION_GUARD_FAULT_BAD_ARGUMENT,
  MOTION_GUARD_FAULT_OUTPUT_STRUCTURE,
  MOTION_GUARD_FAULT_WATCHDOG_CONFIG,
  MOTION_GUARD_FAULT_NOT_INHIBITED,
  MOTION_GUARD_FAULT_FRAME_STALE,
  MOTION_GUARD_FAULT_FRAME_STALLED,
  MOTION_GUARD_FAULT_FEED_DEADLINE,
  MOTION_GUARD_FAULT_CLOCK_STALLED,
  MOTION_GUARD_FAULT_CLOCK_DISAGREEMENT
} MotionGuardFault;

typedef struct {
  uint32_t last_feed_us;
  uint32_t last_feed_ms;
  uint32_t last_feed_frame;
  MotionGuardFault fault;
  bool initialized;
} MotionGuard;

/* Seed all independent clocks/counters at startup; no hardware is accessed. */
bool MotionGuard_Init(MotionGuard *guard, uint32_t now_us, uint32_t now_ms,
                      uint32_t control_frame);

/* Poll frequently. FEED is returned only after a healthy interval; caller
 * performs the actual hardware watchdog refresh after receiving FEED. */
MotionGuardDecision MotionGuard_Poll(
    MotionGuard *guard, uint32_t now_us, uint32_t now_ms,
    uint32_t control_frame, uint32_t last_frame_us,
    bool scheduler_enabled, bool output_structure_ok,
    bool watchdog_config_ok, bool inhibited_verified);

#endif
