#ifndef FIELD_PROBE_H
#define FIELD_PROBE_H

#include <stdbool.h>
#include <stdint.h>

/* Signed U vs (V,W) stationary-axis diagnostic. Each cell is started once,
 * OPM resets all three references to their inactive value on overflow. */
enum { FIELD_SLOTS = 16, FIELD_PERIOD_US = 500, FIELD_MAX_TICKS = 180,
       FIELD_SAMPLES = 5, FIELD_TOP = 1440 };
typedef struct {
  uint16_t compare[3], mask;
  int16_t ticks;
} FieldCommand;

static inline bool FieldProbe_Command(unsigned i, FieldCommand *c)
{
  if (!c) return false;
  *c = (FieldCommand){.compare = {FIELD_TOP, FIELD_TOP, FIELD_TOP}};
  if (i >= FIELD_SLOTS) return false;
  /* First four cells measure drift. ABBA cancels a linear baseline ramp. */
  static const uint16_t widths[] = {0, 45, 108, FIELD_MAX_TICKS};
  const uint16_t width = widths[i/4U];
  bool positive = i%4U == 0 || i%4U == 3;
  c->ticks = positive ? (int16_t)width : -(int16_t)width;
  c->mask = !width ? 0 : positive ? 1U : 6U;
  if (positive) c->compare[0] -= width;
  else c->compare[1] = c->compare[2] = FIELD_TOP - width;
  return true;
}

/* Time zero for ranks 1..4 is observed OPM completion. Rank 0 precedes
 * the pulse. The three phase ADC ranks themselves are sequential. */
static inline uint16_t FieldProbe_Delay(unsigned n)
{
  static const uint16_t delays[] = {0, 6, 40, 120, 320};
  return n < FIELD_SAMPLES ? delays[n] : UINT16_MAX;
}
#endif
