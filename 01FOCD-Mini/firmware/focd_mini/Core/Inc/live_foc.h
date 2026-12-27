#ifndef LIVE_FOC_H
#define LIVE_FOC_H

#include "mini_foc.h"
#include "current_sync.h"

/* Inhibited bench profile. The test vectors below are not motor commands. */
enum { LIVE_COUNT = 384, LIVE_BUDGET = 1800, LIVE_PERIOD = 3600 };
enum { LIVE_DOWN = 1, LIVE_UPDATE = 2, LIVE_LATE = 4, LIVE_SAT = 8 };

typedef struct {
  uint16_t raw[3], us, cnt, start, math_cycles, irq_cycles;
  int16_t id_ma, iq_ma, vd_mv, vq_mv;
  uint16_t ccr[3], flags;
} LiveFrame;

typedef struct {
  uint32_t adc_rc, foc_rc, math_max, irq_max, over_budget, missed_period;
  uint32_t late, updates, saturated, min_gap, max_gap, sum_cycles;
  uint32_t min_ccr, max_ccr, safety_violations;
} LiveMetrics;

typedef struct {
  MiniAdcConfig adc;
  MiniFoc foc;
  uint16_t bus_raw;
} LiveControl;

extern volatile SyncReport live_window;
extern LiveFrame live_frames[LIVE_COUNT];
extern LiveMetrics live_metrics;

bool LiveFoc_Init(LiveControl *control, const uint32_t zero[3], uint32_t vdda, uint32_t vbat);
bool LiveFoc_Step(LiveControl *control, unsigned index, LiveFrame *frame);
SyncState LiveFoc_Analyze(void);

#endif
