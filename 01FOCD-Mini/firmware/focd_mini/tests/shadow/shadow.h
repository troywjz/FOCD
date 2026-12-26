#ifndef MINI_SHADOW_H
#define MINI_SHADOW_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  SHADOW_PENDING, SHADOW_RUNNING, SHADOW_MATCH, SHADOW_MISMATCH, SHADOW_INHIBITED
} ShadowState;

typedef struct {
  ShadowState state;
  uint32_t checked, max_cycles, over_budget, timing_invalid;
  uint32_t sum_cycles, over_period, crossed_tick, max_tick;
  uint32_t control_max, control_sum, control_over, control_invalid;
} ShadowReport;

extern volatile ShadowReport shadow_report;

/* One simulated feedback sample per call. No hardware PWM/ADC or SPI. */
void Shadow_Poll(bool permitted);

#endif
