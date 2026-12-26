#ifndef FOCD_BOARD_CHECK_H
#define FOCD_BOARD_CHECK_H

#include "main.h"
#include "mini_spi.h"
#define BOARD_SAMPLES 16U

/* One word per field for a consistent SWD snapshot. ADC order: U V W BAT VREF. */
typedef struct {
  uint32_t state, started_ms, completed_ms, pa_before, pa_after;
  uint32_t drv_result, drv_rx[3];
  uint32_t enc_result, enc_raw, enc_angle, enc_mg;
  uint32_t adc_done, mean[5], low[5], high[5];
  uint32_t compare_rc, ctrl[6], frames[2][BOARD_SAMPLES];
  uint32_t request, clear_rc, after_rc, after_pa, after_ctrl2;
  uint32_t lock_before, lock_open, clear_reply, lock_final;
  uint32_t can_result, can_btr, can_rx_id, can_rx_low, can_rx_high, can_stop;
} BoardCheck;

extern volatile BoardCheck board_check;
void BoardCheck_Poll(ADC_HandleTypeDef *adc);
void BoardCheck_CompareSpi(void);
#ifdef FOCD_POR_CHECK
MiniSpiResult BoardCheck_ClearPor(void);
#endif

#endif
