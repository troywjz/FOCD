#ifndef MUSIC_CHECK_H
#define MUSIC_CHECK_H

#include "recital_model.h"
#include "current_sync.h"

typedef struct {
  uint32_t stage, spi, elapsed_ms, late, max_cycles, max_start;
  RecitalSurvey sensor;
  uint32_t raw[RECITAL_SURVEY];
  ModelSummary model;
  uint32_t live_state, live_frames, live_cycles, last_ssi, last_rc, peak_ref, min_ccr, max_ccr;
} MusicReport;

extern volatile MusicReport music_report;
extern volatile SyncReport live_window;
void MusicCheck_Poll(void);
bool MusicCheck_Qualify(void);
bool MusicCheck_Start(void);
bool MusicCheck_Step(const uint16_t adc[3], uint32_t index, uint32_t age_ms);
void MusicCheck_Stop(void);
#endif
