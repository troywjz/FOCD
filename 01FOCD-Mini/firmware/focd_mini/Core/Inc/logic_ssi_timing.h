#ifndef LOGIC_SSI_TIMING_H
#define LOGIC_SSI_TIMING_H

#include <stdbool.h>
#include <stdint.h>
#include "mini_spi.h"

enum { LOGIC_SSI_STAGE_COUNT = 7U };
typedef enum {
  LOGIC_SSI_IDLE = 0U,
  LOGIC_SSI_STREAMING = 1U,
  LOGIC_SSI_DONE = 2U,
  LOGIC_SSI_FAULT = 3U
} LogicSsiTimingState;
typedef enum {
  LOGIC_SSI_RESTORE_NOT_RUN = 0U,
  LOGIC_SSI_RESTORE_OK = 1U,
  LOGIC_SSI_RESTORE_BUSY = 2U,
  LOGIC_SSI_RESTORE_HAL = 3U,
  LOGIC_SSI_RESTORE_MISMATCH = 4U,
  LOGIC_SSI_RESTORE_END_FAILED = 5U,
  LOGIC_SSI_RESTORE_DMA_FAILED = 6U
} LogicSsiRestoreResult;

typedef struct {
  uint32_t frames;
  uint32_t max_wire_cycles;
  uint32_t last_raw;
  uint32_t last_angle;
  uint32_t last_mg;
  uint32_t valid;
  uint32_t crc_bad;
  uint32_t mag_bad;
  uint32_t other;
  uint32_t classified;
} LogicSsiTimingRow;

typedef struct {
  uint32_t state;
  uint32_t stage;
  uint32_t begin_rc;
  uint32_t read_rc;
  uint32_t end_rc;
  uint32_t restore_rc;
  uint32_t original_cr1;
  uint32_t original_cr2;
  uint32_t final_cr1;
  uint32_t final_cr2;
  LogicSsiTimingRow row[LOGIC_SSI_STAGE_COUNT];
  uint32_t transport_mode; /* 0: polled wire; 1: DMA, max_wire_cycles unmeasured. */
} LogicSsiTimingReport;

extern volatile LogicSsiTimingReport logic_ssi_timing_report;
#ifdef FOCD_CPU_BENCH_SSI_DMA
/* One poll before DMA ownership, compared with the first actual DMA frame.
 * delta_count is a signed circular count difference stored as uint32 bits. */
typedef struct {
  uint32_t magic,version,polled_rc,polled_raw,polled_decode;
  uint32_t first_dma_raw,first_dma_decode,delta_count,compared;
} LogicSsiCompareReport;
extern volatile LogicSsiCompareReport logic_ssi_compare_report;
#endif

/* Main-context exclusive SSI ownership. Frame runs once per ADC IRQ. */
bool LogicSsiTiming_Start(uint32_t stage);
bool LogicSsiTiming_Frame(void);
bool LogicSsiTiming_Finish(void);
#ifdef FOCD_CPU_BENCH_SSI_DMA
bool LogicSsiTiming_Launch(void);
bool LogicSsiTiming_CaptureEntry(void);
void LogicSsiTiming_Abort(void);
#endif

#endif
