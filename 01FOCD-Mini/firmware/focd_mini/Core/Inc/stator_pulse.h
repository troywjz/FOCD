#ifndef STATOR_PULSE_H
#define STATOR_PULSE_H

#include "mini_score.h"

/* Widths in 72 MHz TIM1 ticks. This diagnostic never enables a bridge. */
enum {
  STATOR_SLOT = 3600, STATOR_OPM = 1440, STATOR_MAX = 48,
  STATOR_BALANCE = 512, STATOR_TAIL = 200, STATOR_LIMIT = 20000
};
typedef enum {
  PULSE_IDLE, PULSE_BUSY, PULSE_DONE, PULSE_SCORE, PULSE_BALANCE,
  PULSE_ISOLATION, PULSE_TIME, PULSE_BREAK, PULSE_CAPTURE, PULSE_CONFIG
} PulseState;

typedef struct {
  MiniScore score;
  PulseState state;
  int32_t area;
  uint32_t tick;
} StatorPulse;

/* Compare values only. No software fake rotor position or torque feedback. */
PulseState StatorPulse_Init(StatorPulse *p);
PulseState StatorPulse_Next(StatorPulse *p, uint16_t ccr[3]);
bool StatorPulse_Valid(const uint16_t ccr[3]);

#endif
