#ifndef STEP_CHECK_H
#define STEP_CHECK_H
#include <stdbool.h>
#include <stdint.h>

/* The electrical angle is commanded, never a measured shaft angle.
 * Each window ends in Hi-Z. The longer version has its own command key. */
enum {
#ifdef FOCD_SWEEP_CHECK
  STEP_REPEATS = 2, STEP_POSITIONS = 13, STEP_SPACING_MS = 48,
  STEP_WINDOW_US = 40000, STEP_TIMEOUT_US = 45000, STEP_MAX_SAMPLES = 250,
  STEP_REQUEST = 0x53575032U,
#else
  STEP_REPEATS = 3, STEP_POSITIONS = 7, STEP_SPACING_MS = 24,
  STEP_WINDOW_US = 8000, STEP_TIMEOUT_US = 10000, STEP_MAX_SAMPLES = 64,
  STEP_REQUEST = 0x53545033U,
#endif
  STEP_WINDOWS = STEP_POSITIONS * STEP_REPEATS,
  STEP_PROBE_COUNT = 36, STEP_WIDTH = 180, STEP_BATCH = 6,
  STEP_MIN_COUNTS = 4
};
typedef struct {
  uint32_t mask, count, peak, bus_raw, duration_us, state;
  int32_t projection_sum, cross_sum;
} StepWindow;
typedef struct {
  uint32_t request, state, count, start_ms, end_ms, at_ms[STEP_WINDOWS];
  StepWindow windows[STEP_WINDOWS];
} StepReport;
extern volatile StepReport step_report;

/* Diagnostic data is kept separate from the command and acceptance logic.
 * Preserve the zero-vector settling transient and most recent six pulse
 * pairs even if the next window latches a fault. */
typedef struct {
  uint32_t origin_us, mask, started, finished;
  uint16_t zero[16][3], zero_us[16];
  uint16_t pre[STEP_BATCH][3], post[STEP_BATCH][3];
  uint16_t pre_us[STEP_BATCH], post_us[STEP_BATCH];
} StepTrace;
extern volatile StepTrace step_trace;

static inline uint16_t StepCheck_Mask(unsigned sector)
{
  static const uint8_t masks[] = {1,3,2,6,4,5};
  return sector < STEP_POSITIONS ? masks[sector % 6U] : 0;
}

static inline bool StepCheck_Compares(uint32_t u, uint32_t v, uint32_t w, uint32_t top)
{
  /* All inactive is allowed between cells. Only two distinct compares
   * are legal. The exact sector is checked again before enabling CEN. */
  if (top <= STEP_WIDTH) return false;
  const uint32_t active = top - STEP_WIDTH;
  return (u == top || u == active) && (v == top || v == active) &&
         (w == top || w == active) && (u == top || v == top || w == top);
}

static inline unsigned StepCheck_Period(unsigned window)
{
  static const unsigned us[] = {200,160,125};
  return window < STEP_WINDOWS ? us[window % STEP_REPEATS] : 0U;
}

/* Positive projection means the selected high-side group sourced current.
 * Each estimate uses 16 same-state low-side baseline samples. */
static inline bool StepCheck_Accumulate(StepWindow *w, unsigned mask, const volatile uint16_t *raw,
                                        const volatile uint32_t *baseline)
{
  if (!w || !raw || !baseline || mask == 0 || mask >= 7 || w->count >= STEP_MAX_SAMPLES ||
      (w->mask && w->mask != mask)) return false;
  unsigned axis = mask == 1 || mask == 6 ? 0 : mask == 2 || mask == 5 ? 1 : 2;
  int sign = mask == (1U << axis) ? 1 : -1;
  int32_t d[3];
  for (unsigned k = 0; k < 3; ++k)
  {
    if (raw[k] == 0 || raw[k] >= 4095 || baseline[k] < 1800*16 || baseline[k] > 2300*16)
      return false;
    d[k] = (int32_t)raw[k] * 16 - (int32_t)baseline[k];
  }
  w->mask = mask;
  ++w->count;
  w->projection_sum += sign * (3*d[axis] - d[0] - d[1] - d[2]);
  w->cross_sum += d[(axis+1)%3] - d[(axis+2)%3];
  return true;
}

static inline bool StepCheck_Response(const StepWindow *w)
{
  if (!w || w->count < STEP_BATCH || w->count > STEP_MAX_SAMPLES) return false;
  /* projection_sum / (48*N) in ADC codes. Reject a missing/miswired phase. */
  return w->projection_sum >= (int32_t)(48U * STEP_MIN_COUNTS * w->count) &&
         4*w->cross_sum < w->projection_sum && 4*w->cross_sum > -w->projection_sum;
}
#endif
