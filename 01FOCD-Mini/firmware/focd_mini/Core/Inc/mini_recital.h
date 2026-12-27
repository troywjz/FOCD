#ifndef MINI_RECITAL_H
#define MINI_RECITAL_H

#include "mini_playback.h"

/* 2804 bench rehearsal. The locked-rotor model and the Hi-Z measurement
 * share a score and limits. There is deliberately no hardware output here. */
enum {
  RECITAL_POLE_PAIRS = 7, RECITAL_R_MOHM = 2500, RECITAL_L_UH = 280,
  RECITAL_PEAK_MA = 50, RECITAL_MAX_PHASE_MA = 120, RECITAL_MAX_MV = 260,
  RECITAL_REST_COUNTS = 32, RECITAL_SURVEY = 16, RECITAL_SETTLE = 200
};

typedef struct {
  uint32_t count, ok, weak, strong, lost, crc, invalid;
  uint32_t first, last, excursion, first_error;
} RecitalSurvey;

void Recital_Observe(RecitalSurvey *s, MiniSpiResult result, const Mt6701Sample *enc);
bool Recital_Stationary(const RecitalSurvey *s);
extern const MiniEvent recital_events[];
extern const uint32_t recital_event_count;

/* Reference angle is the stationary start, NOT a calibrated electrical zero.
 * Sign and axis conventions are for model or isolated computation only. */
MiniPlayState Recital_Start(MiniPlayback *p, const RecitalSurvey *s, const MiniAdcConfig *adc);

#endif
