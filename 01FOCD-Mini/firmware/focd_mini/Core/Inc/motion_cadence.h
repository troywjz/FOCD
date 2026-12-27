#ifndef MOTION_CADENCE_H
#define MOTION_CADENCE_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {
  uint16_t last_entry;
  uint32_t frames, min_period, max_period, max_body, budget;
  bool seen, fault, open;
} MotionCadence;
/* 16-bit TIM3 at 72 MHz. Only use deltas within a single 50 us slot.
 * TIM2 and IWDG independently cover a stalled/wrapped whole control task. */
bool MotionCadence_Begin(MotionCadence *c,uint16_t counter,bool adc_complete,
                         bool downcount,bool update_pending,uint32_t tim1_count);
bool MotionCadence_End(MotionCadence *c,uint16_t counter,bool update_pending,bool adc_pending);
#endif
