#ifndef CURRENT_SYNC_H
#define CURRENT_SYNC_H

#include "mini_spi.h"
#include "mini_adc.h"
#include <stdbool.h>

/* High-impedance diagnostics. Timings assume the 72/12 MHz Mini clocks. */
enum {
  SYNC_DISCARD = 16, SYNC_CAL = 256, SYNC_CHECK = 128,
  SYNC_COUNT = SYNC_DISCARD + SYNC_CAL + SYNC_CHECK,
  SYNC_SPAN = 48, SYNC_DRIFT = 8, SYNC_TIMEOUT_US = 30000,
  SYNC_GAIN_MV_A = 300,
  /* This narrower range applies to fixtures capable of real output.
   * It is checked both before arming and at each divider refresh. */
  BENCH_BUS_MIN_MV = 6900, BENCH_BUS_MAX_MV = 8400, /* Legacy fixture contract; live motion latches supply windows. */
  BENCH_BUS_STEP_CODES = 20
};

typedef enum {
  SYNC_WAIT, SYNC_PREP, SYNC_ARMED, SYNC_RUNNING, SYNC_ANALYZE, SYNC_PASS,
  SYNC_POWER, SYNC_GPIO, SYNC_SPI, SYNC_TRIGGER, SYNC_DRIVER_FAULT,
  SYNC_TIMEOUT, SYNC_CADENCE, SYNC_CLIPPED, SYNC_UNSTABLE, SYNC_BIAS, SYNC_FOC_ERROR,
  SYNC_ENCODER
} SyncState;

typedef struct {
  uint16_t uvw[SYNC_COUNT][3];
  uint16_t time_us[SYNC_COUNT];
  uint16_t timer[SYNC_COUNT]; /* bit 15: down-counting, low 15 bits: CNT at JEOC */
} SyncSamples;

typedef struct {
  uint32_t zero[3], low[3], high[3], check_mean[3];
  int32_t error_sum[3]; /* signed ADC counts, divide by SYNC_CHECK */
  uint32_t period_min, period_max, elapsed_us, down, cnt_min, cnt_max;
} SyncStats;

typedef struct {
  uint32_t request, state, count, elapsed_us, fault_release_us, before_pa, active_pa, after_pa;
  uint32_t vbat_raw, vref_raw, vdda_mv, vbat_mv;
  uint32_t spi, pre[9], configured[9], final[9];
  uint32_t jsqr, cr2, smpr2, tim_cr1, ccer, bdtr, ccr4, high_raw[3];
  SyncStats stats;
  uint32_t tim_cr2, ccmr2, adc_sr, tim_sr;
} SyncReport;

extern volatile SyncReport sync_report;
extern SyncSamples sync_samples;
SyncState CurrentStats_Analyze(const SyncSamples *samples, SyncStats *out);
MiniSpiResult MiniSpi_SyncDriver(uint32_t before[9], uint32_t after[9], uint16_t gain_mv_a);
MiniSpiResult MiniSpi_SyncRead(uint32_t snapshot[9]);
void CurrentSync_Poll(void);
void CurrentSync_AdcIRQ(void);
#ifdef FOCD_BRAKE_CHECK
typedef struct {
  uint32_t state, before, high_z, remap, enabled, request_us;
  uint32_t irq_bdtr, irq_sr, irq_pa, irq_ccer, irq_us, edges;
  uint32_t after, final_bdtr, final_ccer, final_cr1;
} BrakeReport;
extern volatile BrakeReport brake_report;
void CurrentSync_FaultSnapshot(void);
#endif

#endif
