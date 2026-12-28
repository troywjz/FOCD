#ifndef LOGIC_ADC_TIMING_H
#define LOGIC_ADC_TIMING_H

#include <stdint.h>

typedef enum {
  LOGIC_ADC_TIMING_IDLE = 0U,
  LOGIC_ADC_TIMING_RUNNING = 1U,
  LOGIC_ADC_TIMING_DONE = 2U,
  LOGIC_ADC_TIMING_FAULT = 3U
} LogicAdcTimingState;

typedef enum {
  LOGIC_ADC_TIMING_FAULT_NONE = 0U,
  LOGIC_ADC_TIMING_FAULT_INHIBIT = 1U,
  LOGIC_ADC_TIMING_FAULT_RESOURCE = 2U,
  LOGIC_ADC_TIMING_FAULT_CALIBRATION = 3U,
  LOGIC_ADC_TIMING_FAULT_DMA = 4U,
  LOGIC_ADC_TIMING_FAULT_ADC = 5U,
  LOGIC_ADC_TIMING_FAULT_TIMEOUT = 6U,
  LOGIC_ADC_TIMING_FAULT_BUDGET = 7U,
  LOGIC_ADC_TIMING_FAULT_REGISTER = 8U,
  LOGIC_ADC_TIMING_FAULT_SSI = 9U
} LogicAdcTimingFault;

typedef struct {
  uint32_t state;
  uint32_t fault;
  uint32_t frames;
  uint32_t period_min_cycles;
  uint32_t period_max_cycles;
  uint32_t body_max_cycles;
  uint32_t dma_completions;
  uint32_t last_u;
  uint32_t last_v;
  uint32_t last_w;
  uint32_t vref_min;
  uint32_t vref_max;
  uint32_t inhibit_checks;
  uint32_t stale_updates;
} LogicAdcTimingReport;

/* NULL measures real ADC/DMA IRQ work; a hook adds a synthetic CPU frame. */
void LogicAdcTiming_Start(void (*frame_hook)(void));
void LogicAdcTiming_Poll(uint32_t now_ms);
void LogicAdcTiming_AdcIRQ(void);
#ifdef FOCD_CPU_BENCH_SSI_DMA
/* Diagnostic-only trigger edge, with TIM1 and all bridge pins inhibited. */
void LogicAdcTiming_TimerIRQ(void);
#endif
const volatile LogicAdcTimingReport *LogicAdcTiming_GetReport(void);

#endif
