#ifndef BENCH_JOG_H
#define BENCH_JOG_H

#include <stdint.h>
#ifdef FOCD_FIELD_CHECK
#include "field_probe.h"
#endif
#ifdef FOCD_PLAYER
#include "motor_player.h"
#elif defined(FOCD_STEP_CHECK)
#include "step_check.h"
#endif

/* Test-only, one fixed stator vector. No direction command or speed mode.
 * A hardware one-shot ends each high-side interval at CNT rollover. */
enum {
  JOG_TICKS = 1440, JOG_WIDTH = 45, JOG_PERIOD_US = 50,
  JOG_FRAMES = 160, JOG_MAX_US = 10000, JOG_RAW_LIMIT = 40,
  JOG_SEGMENTS = 5, JOG_SPACING_MS = 250, JOG_SETTLE_US = 6
};
typedef enum {
  JOG_IDLE, JOG_RUNNING, JOG_DONE, JOG_PRECONDITION, JOG_DRIVER,
  JOG_TIMING, JOG_ADC, JOG_CURRENT, JOG_GPIO, JOG_RESPONSE
} JogState;
typedef struct {
  uint32_t request, state, count, start_us, stop_us, last_cen, last_bdtr, last_sr;
  uint32_t peak, off_pa, off_pb, off_ccer, off_bdtr, off_cr1, final_spi;
  uint32_t status[9];
#ifdef FOCD_PLAYER
  uint16_t before[8][3], after[8][3], start[8], mask[8];
#elif defined(FOCD_STEP_CHECK)
  uint16_t samples[STEP_MAX_SAMPLES][3];
  StepWindow probe[6];
#elif defined(FOCD_FIELD_CHECK)
  uint16_t samples[FIELD_SLOTS][FIELD_SAMPLES][3];
  uint16_t at[FIELD_SLOTS][FIELD_SAMPLES], pins[FIELD_SLOTS];
#else
  uint16_t samples[JOG_FRAMES][3];
#endif
  uint32_t baseline_sum[3], bus_raw, pin_seen, pin_fault;
} JogReport;

typedef struct {
  uint32_t request, state, count, start_ms, end_ms, at_ms[JOG_SEGMENTS];
} JogSeries;

/* Unsigned elapsed time survives a tick wrap. Never catch up late segments. */
static inline JogState BenchJog_Due(uint32_t elapsed, uint32_t count)
{
  if (count >= JOG_SEGMENTS) return JOG_DONE;
  uint32_t due = count * JOG_SPACING_MS;
  if (elapsed < due) return JOG_IDLE;
  return elapsed - due <= 2U ? JOG_RUNNING : JOG_TIMING;
}

#ifdef FOCD_PLAYER
extern volatile JogReport player_hw;
#else
extern volatile JogReport jog_preview, jog_once;
#endif
#ifndef FOCD_FIELD_CHECK
extern volatile JogSeries jog_series;
extern volatile JogReport jog_segments[JOG_SEGMENTS];
#endif
void BenchJog_Poll(void);
#endif
