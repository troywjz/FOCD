#ifndef PULSE_CHECK_H
#define PULSE_CHECK_H
#include "stator_pulse.h"

/* All fields are 32-bit for direct SWD inspection. */
typedef struct {
  uint32_t state, frames, digest, elapsed_ms;
  uint32_t mapr, pa_before, sr_before, sr_break, sr_release, stopped;
  uint32_t expected[3], measured[3], positive[3], zero[3];
  uint32_t max_width, max_error, max_start, max_finish, last_channel, last_want, last_got;
  uint32_t pre_sr, post_sr, pa_after, cr1_after, bdtr_after, ccer_after;
  uint32_t flags, debug_cr, first_pa, apb1, apb2, request;
} PulseReport;

extern volatile PulseReport pulse_report;
void PulseCheck_Poll(void);
#endif
