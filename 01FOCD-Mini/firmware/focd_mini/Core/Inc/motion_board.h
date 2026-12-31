#ifndef MOTION_BOARD_H
#define MOTION_BOARD_H

#include "main.h"
#include "motion_commission.h"
#include "motion_supply.h"
#include <stdbool.h>
#include <stdint.h>

#ifndef FOCD_MOTION_CURRENT_GAIN_MV_A
#define FOCD_MOTION_CURRENT_GAIN_MV_A 1200U
#endif

enum { MOTION_BOARD_REQUEST = 0x31544f4dU, MOTION_BOARD_ENCODERLESS_REQUEST=0x314c4f4dU,
       MOTION_BOARD_SENSOR_CAL_REQUEST=0x31434f4dU,
       MOTION_BOARD_NEUTRAL_DIAG_REQUEST=0x324c4f4dU,
       MOTION_BOARD_OPERATING_ZERO_REQUEST=0x334c4f4dU,
       MOTION_BOARD_SSI_FAST=0x31495353U, MOTION_BOARD_SSI_SLOW=0x32495353U,
       MOTION_BOARD_SUPPLY_REQUEST=0x3150564dU }; /* MVP1: ADC-only, no actuation. */

typedef enum {
  MOTION_BOARD_IDLE = 0,
  MOTION_BOARD_PRECHECK,
  MOTION_BOARD_ZERO_CAPTURE,
  MOTION_BOARD_ZERO_ANALYZE,
  MOTION_BOARD_ACTIVE,
  MOTION_BOARD_STOPPED,
  MOTION_BOARD_FAULT
} MotionBoardState;

/* Stable diagnostic surface. All fields are 32-bit for atomic Cortex-M3 reads. */
typedef struct {
  uint32_t version, request, state, fault;
  uint32_t frames, last_frame_us, max_cycles, vbat_raw;
  uint32_t vref_raw, vdda_mv, vbat_mv, spi_result;
  uint32_t calibration_state, cadence_min, cadence_max, guard_fault;
} MotionBoardReport;
typedef struct {
  uint32_t magic, code, stage, point, entry_tim3, entry_us, now_us, last_capture_us;
  uint32_t prior_entry_tim3, delta_us, phase, tim1_cr1, tim1_sr, adc_sr, tim2_cnt, tim2_sr;
} MotionBoardFirstFault;
/* Preparation-only register evidence, read after the board reaches ACTIVE/FAULT. */
typedef struct {
  uint32_t gain_mv_a, spi_result, before[9], after[9];
} MotionDriverSetup;
/* Separate 32-byte calibration summary; the stable 64-byte telemetry ABI stays unchanged. */
typedef struct {
  uint32_t highz_zero[3], operating_zero[3], phase, result;
} MotionZeroReport;
/* Fixed 32-byte trace metadata. head is the next slot; count saturates at 400.
 * Samples remain in zero_samples' existing SoA storage: uvw[head][3],
 * time_us[head] (low 16 bits), timer[head] (phase, bit 15 = PWM active).
 * After count reaches 400, chronological order starts at head. active_frames
 * counts captured frames, including overwritten frames; last_seq matches it. */
typedef struct {
  uint32_t magic, head, count, frozen, fault, last_seq, active_frames, reserved;
} MotionAdcTrace;
/* magic-valid first-fault snapshot; cleared only by MotionBoard_Init/reset. */
enum {
  MOTION_BOARD_FAULT_POINT_GENERIC=0U, MOTION_BOARD_FAULT_POINT_PRECHECK=1U,
  MOTION_BOARD_FAULT_POINT_START_STREAM=2U, MOTION_BOARD_FAULT_POINT_CADENCE_BEGIN=3U,
  MOTION_BOARD_FAULT_POINT_CADENCE_DELTA=4U, MOTION_BOARD_FAULT_POINT_ZERO_END=5U,
  MOTION_BOARD_FAULT_POINT_PWM_ADMISSION=6U, MOTION_BOARD_FAULT_POINT_FRAME_END=7U,
  MOTION_BOARD_FAULT_POINT_TIMER_OVERFLOW=8U, MOTION_BOARD_FAULT_POINT_TIMER_COMPARE=9U,
  MOTION_BOARD_FAULT_POINT_EXTERNAL=10U
};

extern volatile MotionCommission motion_installation;
extern volatile MotionBoardReport motion_board_report;
extern volatile MotionBoardFirstFault motion_board_first_fault;
extern volatile MotionDriverSetup motion_driver_setup;
extern volatile MotionZeroReport motion_zero_report;
extern volatile MotionAdcTrace motion_adc_trace;
extern volatile MotionSupplyReport motion_supply_report;

void MotionBoard_Init(void);
bool MotionBoard_OwnsControl(void);
void MotionBoard_Poll(IWDG_HandleTypeDef *watchdog, uint32_t now_ms);
void MotionBoard_AdcIRQ(void);
void MotionBoard_FaultIRQ(void);
void MotionBoard_TimerIRQ(void);

#endif
