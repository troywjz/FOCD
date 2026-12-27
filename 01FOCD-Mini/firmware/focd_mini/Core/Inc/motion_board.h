#ifndef MOTION_BOARD_H
#define MOTION_BOARD_H

#include "main.h"
#include "motion_commission.h"
#include <stdbool.h>
#include <stdint.h>

enum { MOTION_BOARD_REQUEST = 0x31544f4dU, MOTION_BOARD_ENCODERLESS_REQUEST=0x314c4f4dU,
       MOTION_BOARD_SENSOR_CAL_REQUEST=0x31434f4dU };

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

extern volatile MotionCommission motion_installation;
extern volatile MotionBoardReport motion_board_report;

void MotionBoard_Init(void);
bool MotionBoard_OwnsControl(void);
void MotionBoard_Poll(IWDG_HandleTypeDef *watchdog, uint32_t now_ms);
void MotionBoard_AdcIRQ(void);
void MotionBoard_FaultIRQ(void);
void MotionBoard_TimerIRQ(void);

#endif
