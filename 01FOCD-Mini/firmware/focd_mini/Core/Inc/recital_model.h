#ifndef RECITAL_MODEL_H
#define RECITAL_MODEL_H

#include "mini_recital.h"

/* Standalone test plant. No access to GPIO, timers or hardware commands. */
typedef struct {
  MiniPlayback play;
  int32_t ua[3], delayed_uv[3];
} RecitalModel;

typedef struct {
  uint32_t state, frames, digest, peak_d, peak_q, saturated, min_ccr, max_ccr;
  uint32_t notes, ref_energy, error_energy;
} ModelSummary;

void RecitalModel_Init(RecitalModel *m, ModelSummary *summary);
MiniPlayState RecitalModel_Tick(RecitalModel *m, ModelSummary *summary);

#endif
