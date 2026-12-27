#include "stator_pulse.h"
#include "mini_recital.h"

_Static_assert(STATOR_SLOT * MINI_FOC_HZ == 72000000U, "review TIM3 pacing");
_Static_assert(STATOR_MAX < STATOR_OPM && STATOR_OPM < STATOR_SLOT, "OPM guard");

PulseState StatorPulse_Init(StatorPulse *p)
{
  if (!p) return PULSE_CONFIG;
  *p = (StatorPulse){.state = PULSE_SCORE};
  /* The DDS peak argument is a dimensionless scale here, in timer ticks.
   * This fixed score has no external inputs, event queue, or loop mode. */
  if (MiniScore_Start(&p->score, recital_events, recital_event_count, STATOR_MAX) == SCORE_PLAYING &&
      p->score.end_tick <= STATOR_LIMIT - STATOR_TAIL)
    p->state = PULSE_BUSY;
  return p->state;
}

bool StatorPulse_Valid(const uint16_t ccr[3])
{
  if (!ccr || ccr[1] != ccr[2] || (ccr[0] != STATOR_OPM && ccr[1] != STATOR_OPM))
    return false;
  for (unsigned k = 0; k < 3; ++k)
    if (ccr[k] > STATOR_OPM || ccr[k] < STATOR_OPM - STATOR_MAX) return false;
  return true;
}

PulseState StatorPulse_Next(StatorPulse *p, uint16_t ccr[3])
{
  if (!ccr) return p ? (p->state = PULSE_CONFIG) : PULSE_CONFIG;
  /* In up-count PWM2 the inactive compare is ARR+1. Zero would be active. */
  for (unsigned k = 0; k < 3; ++k) ccr[k] = STATOR_OPM;
  if (!p) return PULSE_CONFIG;
  if (p->state != PULSE_BUSY) return p->state;
  if (p->tick >= STATOR_LIMIT || p->area > STATOR_BALANCE || p->area < -STATOR_BALANCE)
    return p->state = PULSE_BALANCE;
  int32_t width = 0;
  if (p->tick < p->score.end_tick)
  {
    if (p->score.state != SCORE_PLAYING || p->tick != p->score.tick)
      return p->state = PULSE_SCORE;
    width = MiniScore_Next(&p->score);
    if (p->score.state != SCORE_PLAYING && p->score.state != SCORE_DONE)
      return p->state = PULSE_SCORE;
  }
  else if (p->tick >= p->score.end_tick + STATOR_TAIL)
    return p->state = p->area ? PULSE_BALANCE : PULSE_DONE;
  else if (p->area)
  {
    /* Gradually cancel residual quantization imbalance, never replay a note. */
    width = p->area > 0 ? -1 : 1;
  }
  if (width > STATOR_MAX || width < -STATOR_MAX ||
      p->area + width > STATOR_BALANCE || p->area + width < -STATOR_BALANCE)
    return p->state = PULSE_BALANCE;
  p->area += width;
  /* Fixed alpha axis, V and W equal. No rotating voltage vector. */
  if (width > 0) ccr[0] = (uint16_t)(STATOR_OPM - width);
  else ccr[1] = ccr[2] = (uint16_t)(STATOR_OPM + width);
  ++p->tick;
  return p->state;
}
