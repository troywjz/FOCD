#ifndef MOTION_COMMISSION_H
#define MOTION_COMMISSION_H
#include "motion_runtime.h"

/* Explicit measurements required before the board driver can start.
 * These are installation records, not values inferred from a test model. */
enum { COMMISSION_VERSION=1, COMMISSION_SENSOR=1, COMMISSION_PHASES=2,
       COMMISSION_POLARITY=4, COMMISSION_GAIN=8, COMMISSION_ZERO=16,
       COMMISSION_SAMPLE_WINDOW=32, COMMISSION_SHUTDOWN=64, COMMISSION_ALL=127 };
typedef struct {
  uint32_t version, verified, vdda_mv, gain_mv_a, zero_u, zero_v, zero_w;
  uint32_t pole_pairs, electrical_zero, encoder_direction, current_direction;
  uint32_t bus_min_mv, bus_max_mv, phase_limit_ma, residual_limit_ma, voltage_limit_mv;
  uint32_t max_delta, guard_ticks, kp_q12, ki_q12;
  MotionConfig outer;
} MotionCommission;

/* Directions are encoded 1=positive, 2=negative to keep the records unsigned.
 * Validate and build config only; no target memory writes or persistence. */
bool MotionCommission_Config(const MotionCommission *proof,RuntimeConfig *out);
#endif
