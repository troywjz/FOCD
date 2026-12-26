#ifndef BENCH_SAFETY_H
#define BENCH_SAFETY_H

#include <stdbool.h>
#include "main.h"

/* M1 only: no path to READY/RUN. Timing is identical in Debug and Release. */
enum {
  BENCH_FEED_MS = 50U,
  BENCH_DEADLINE_MS = 200U,
  BENCH_BOOT_LOG_TIMEOUT_MS = 10U
};

typedef enum {
  BENCH_BOOT,
  BENCH_MONITORING,
  BENCH_OUTPUT_UNSAFE,
  BENCH_DEADLINE_MISSED,
  BENCH_IWDG_CONFIG_INVALID,
  BENCH_REFRESH_FAILED
} BenchWatchdogState;

typedef struct {
  uint32_t reset_csr;       /* Boot snapshot before RMVF, multiple flags may coexist. */
  uint32_t driver_fault;    /* nFAULT active at boot or falling edge, sticky until reset. */
  uint32_t last_feed_ms;
  uint32_t feed_count;      /* Successful main-loop refreshes, excludes HAL init. */
  uint32_t boot_log_failed;
  BenchWatchdogState state;
} BenchStatus;

extern volatile BenchStatus bench_status;

void Drive_ForceOff(void);
void BenchSafety_CaptureReset(void);
void BenchSafety_DriverFault(void);
void BenchSafety_SampleFault(void);
void BenchSafety_Begin(uint32_t now_ms);
void BenchSafety_LogBoot(UART_HandleTypeDef *uart);
void BenchSafety_Poll(IWDG_HandleTypeDef *watchdog, uint32_t now_ms);
bool BenchSafety_DiagnosticsAllowed(uint32_t now_ms);

#endif
