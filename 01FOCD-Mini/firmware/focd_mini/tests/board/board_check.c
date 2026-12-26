#include "board_check.h"
#include "bench_safety.h"
#include "mini_spi.h"

volatile BoardCheck board_check;
extern CAN_HandleTypeDef hcan;

/* RM0008 §24.5.3: SILM + LBKM holds CANTX recessive. Never queue in normal mode. */
static uint32_t silent_loopback(void)
{
  CAN_FilterTypeDef filter = {.FilterMode = CAN_FILTERMODE_IDMASK,
    .FilterScale = CAN_FILTERSCALE_32BIT, .FilterFIFOAssignment = CAN_FILTER_FIFO0,
    .FilterActivation = ENABLE};
  const CAN_TxHeaderTypeDef tx = {.StdId = 0x5A1U, .IDE = CAN_ID_STD,
                                  .RTR = CAN_RTR_DATA, .DLC = 8U};
  uint8_t pattern[8] = {0x46,0x4F,0x43,0x44,0xA5,0x5A,0x00,0xFF};
  CAN_RxHeaderTypeDef rx;
  uint8_t data[8];
  uint32_t mailbox;
  hcan.Init.Mode = CAN_MODE_SILENT_LOOPBACK;
  if (HAL_CAN_Init(&hcan) != HAL_OK || HAL_CAN_ConfigFilter(&hcan, &filter) != HAL_OK)
    return 2;
  board_check.can_btr = CAN1->BTR;
  if ((board_check.can_btr & CAN_MODE_SILENT_LOOPBACK) != CAN_MODE_SILENT_LOOPBACK)
    return 3;
  if (HAL_CAN_Start(&hcan) != HAL_OK) return 4;
  uint32_t result = 5;
  const uint32_t started = HAL_GetTick();
  if ((CAN1->BTR & CAN_MODE_SILENT_LOOPBACK) == CAN_MODE_SILENT_LOOPBACK &&
      HAL_CAN_AddTxMessage(&hcan, &tx, pattern, &mailbox) == HAL_OK)
  {
    result = 6;
    while (HAL_GetTick() - started < 5U)
    {
      if (!HAL_CAN_GetRxFifoFillLevel(&hcan, CAN_RX_FIFO0)) continue;
      if (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &rx, data) != HAL_OK) break;
      board_check.can_rx_id = rx.StdId;
      result = rx.StdId == tx.StdId && rx.DLC == 8 && rx.IDE == CAN_ID_STD &&
               rx.RTR == CAN_RTR_DATA ? 1U : 7U;
      for (unsigned i = 0; i < 4; ++i)
      {
        board_check.can_rx_low |= (uint32_t)data[i] << (8U*i);
        board_check.can_rx_high |= (uint32_t)data[i+4] << (8U*i);
        if (data[i] != pattern[i] || data[i+4] != pattern[i+4]) result = 7;
      }
      break;
    }
  }
  board_check.can_stop = HAL_CAN_Stop(&hcan);
  return result;
}

static bool read_regular(ADC_HandleTypeDef *adc, unsigned i, uint32_t channel)
{
  ADC_ChannelConfTypeDef cfg = {
    .Channel = channel, .Rank = ADC_REGULAR_RANK_1,
    .SamplingTime = ADC_SAMPLETIME_239CYCLES_5
  };
  if (HAL_ADC_ConfigChannel(adc, &cfg) != HAL_OK) return false;
  if (channel == ADC_CHANNEL_VREFINT) HAL_Delay(1);
  uint32_t sum = 0, low = 4095, high = 0;
  for (unsigned j = 0; j <= 16; ++j)
  {
    if (HAL_ADC_Start(adc) != HAL_OK ||
        HAL_ADC_PollForConversion(adc, 2) != HAL_OK) return false;
    uint32_t raw = HAL_ADC_GetValue(adc);
    if (!j) continue; /* Discard first conversion after channel change. */
    sum += raw;
    if (raw < low) low = raw;
    if (raw > high) high = raw;
  }
  if (HAL_ADC_Stop(adc) != HAL_OK) return false;
  board_check.mean[i] = (sum + 8U) / 16U;
  board_check.low[i] = low;
  board_check.high[i] = high;
  board_check.adc_done = i + 1U;
  return true;
}

static bool read_adc(ADC_HandleTypeDef *adc)
{
  board_check.adc_done = 0;
  /* Only regular software conversions. Do not start TIM1 or injected sampling. */
  const uint32_t smpr1 = ADC1->SMPR1, smpr2 = ADC1->SMPR2, sqr3 = ADC1->SQR3;
  const uint32_t internal = ADC1->CR2 & ADC_CR2_TSVREFE;
  const uint32_t channels[] = {ADC_CHANNEL_0, ADC_CHANNEL_1, ADC_CHANNEL_2,
                               ADC_CHANNEL_3, ADC_CHANNEL_VREFINT};
  bool ok = BenchSafety_DiagnosticsAllowed(HAL_GetTick()) &&
            HAL_ADCEx_Calibration_Start(adc) == HAL_OK;
  for (unsigned i = 0; i < 5 && ok; ++i)
    ok = BenchSafety_DiagnosticsAllowed(HAL_GetTick()) && read_regular(adc, i, channels[i]);
  if (!ok) (void)HAL_ADC_Stop(adc);
  ADC1->SMPR1 = smpr1;
  ADC1->SMPR2 = smpr2;
  ADC1->SQR3 = sqr3;
  MODIFY_REG(ADC1->CR2, ADC_CR2_TSVREFE, internal);
  return ok;
}

void BoardCheck_Poll(ADC_HandleTypeDef *adc)
{
  if (board_check.state)
  {
#ifdef FOCD_POR_CHECK
    /* No automatic fault clearing. An explicit RAM request is one-shot per boot. */
    if (board_check.state != 2U || board_check.request != 0x434C5201U) return;
    board_check.request = 0;
    board_check.state = 4U;
    if (board_check.drv_result != MINI_SPI_DRV_ALERT ||
        board_check.compare_rc != MINI_SPI_OK || board_check.ctrl[1] != 0x0160U ||
        !BenchSafety_DiagnosticsAllowed(HAL_GetTick())) return;
    board_check.clear_rc = BoardCheck_ClearPor();
    if (board_check.clear_rc != MINI_SPI_OK) return;
    HAL_Delay(2);
    Drv8316Status after;
    board_check.after_rc = MiniSpi_ReadDriver(&after);
    board_check.after_pa = GPIOA->IDR;
    BoardCheck_CompareSpi();
    board_check.after_ctrl2 = board_check.ctrl[1];
    board_check.state = read_adc(adc) ? 5U : 6U;
#endif
    return;
  }
  if (!BenchSafety_DiagnosticsAllowed(HAL_GetTick())) return;
  board_check.state = 1;
  board_check.started_ms = HAL_GetTick();
  board_check.pa_before = GPIOA->IDR;
  Drv8316Status drv;
  Mt6701Sample enc;
  board_check.drv_result = MiniSpi_ReadDriver(&drv);
  board_check.enc_result = MiniSpi_ReadEncoder(&enc);
  board_check.enc_angle = enc.angle;
  board_check.enc_mg = enc.mg;
  BoardCheck_CompareSpi();
  bool ok = read_adc(adc);
  if (ok && BenchSafety_DiagnosticsAllowed(HAL_GetTick()))
    board_check.can_result = silent_loopback();
  board_check.pa_after = GPIOA->IDR;
  board_check.completed_ms = HAL_GetTick();
  board_check.state = ok ? 2U : 3U; /* SPI result codes are independent. */
}
