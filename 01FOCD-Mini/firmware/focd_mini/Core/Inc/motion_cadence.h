#ifndef MOTION_CADENCE_H
#define MOTION_CADENCE_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {
  uint16_t last_entry;
  uint32_t frames, min_period, max_period, max_body, budget;
  uint32_t last_body, last_end_flags; /* Preserve rejected-frame timing too. */
  bool seen, fault, open;
} MotionCadence;
/* 16-bit TIM3 at 72 MHz. Only use deltas within a single 50 us slot.
 * TIM2 and IWDG independently cover a stalled/wrapped whole control task. */
bool MotionCadence_Begin(MotionCadence *c,uint16_t counter,bool adc_complete,
                         bool downcount,bool update_pending,uint32_t tim1_count);
bool MotionCadence_End(MotionCadence *c,uint16_t counter,bool update_pending,bool adc_pending);
/* The actuator separately proves preloads were committed before its earlier
 * deadline (or remains Hi-Z). Reserve 300 clocks for the ISR epilogue. */
enum { MOTION_FRAME_FINISH_CYCLES=3300U };
bool MotionCadence_EndCommitted(MotionCadence *c,uint16_t counter,
                                bool update_pending,bool adc_pending,bool committed_or_highz);
#endif
