#include "main.h"
#include "bench_safety.h"
#include "current_sync.h"
#include "mini_foc.h"

/* Lab only. A single explicit RAM request starts the automatic sequence.
 * No power PWM, no motor, no auto-retry after a reset or a failed check. */
extern ADC_HandleTypeDef hadc1;
volatile SyncReport sync_report;
SyncSamples sync_samples;

#define IN_A (PWM_UL_Pin | PWM_UH_Pin | PWM_VH_Pin | PWM_WH_Pin)
#define IN_B (PWM_VL_Pin | PWM_WL_Pin)
#define SYNC_KEY 0x53594E43U

static bool isolated(void)
{
  /* PA7..10 and PB0..1 are all push-pull GPIO low, not timer outputs. */
  return (GPIOA->CRH & 0xfffU) == 0x222U && (GPIOA->CRL & 0xf0f0ffffU) == 0x20200000U &&
         (GPIOB->CRL & 0xffU) == 0x22U && !((GPIOA->ODR | GPIOA->IDR) & IN_A) &&
         !((GPIOB->ODR | GPIOB->IDR) & IN_B) &&
         !(TIM1->BDTR & TIM_BDTR_MOE) && TIM1->CCER == 0U &&
         !(TIM1->CCR1 | TIM1->CCR2 | TIM1->CCR3);
}

static bool window_ok(void)
{
  return (GPIOA->IDR & (DRV_OFF_Pin | DRV_FAULT_Pin)) == DRV_FAULT_Pin &&
         (TIM2->CR1 & TIM_CR1_CEN) && isolated();
}

static void close_window(SyncState result)
{
  GPIOA->BSRR = DRV_OFF_Pin;
  CLEAR_BIT(TIM1->CR1, TIM_CR1_CEN);
  CLEAR_BIT(ADC1->CR1, ADC_CR1_JEOCIE);
  CLEAR_BIT(ADC1->CR2, ADC_CR2_JEXTTRIG);
  sync_report.elapsed_us = TIM2->CNT;
  sync_report.state = result;
}

/* Independent of ADC, the main loop and the debugger transport. */
void TIM2_IRQHandler(void)
{
  GPIOA->BSRR = DRV_OFF_Pin;
  TIM2->DIER = 0;
  TIM2->SR = 0;
  close_window(SYNC_TIMEOUT);
}

void CurrentSync_AdcIRQ(void)
{
  const uint32_t us = TIM2->CNT;
  const uint32_t cnt = TIM1->CNT;
  const uint32_t dir = TIM1->CR1 & TIM_CR1_DIR;
  const uint32_t i = sync_report.count;
  if (!(ADC1->SR & ADC_SR_JEOC) || sync_report.state != SYNC_RUNNING ||
      i >= SYNC_COUNT || !window_ok())
  {
    close_window(SYNC_DRIVER_FAULT);
    ADC1->SR = 0;
    return;
  }
  sync_samples.time_us[i] = (uint16_t)us;
  sync_samples.timer[i] = (uint16_t)(cnt | (dir ? 0x8000U : 0U));
  sync_samples.uvw[i][0] = (uint16_t)ADC1->JDR1;
  sync_samples.uvw[i][1] = (uint16_t)ADC1->JDR2;
  sync_samples.uvw[i][2] = (uint16_t)ADC1->JDR3;
  ADC1->SR = 0;
  __DMB();
  sync_report.count = i + 1U;
  if (i + 1U == SYNC_COUNT) close_window(SYNC_ANALYZE);
}

static bool regular(unsigned channel, volatile uint32_t *value)
{
  ADC1->SQR3 = channel;
  uint32_t sum = 0;
  for (unsigned n = 0; n <= 16; ++n)
  {
    ADC1->SR = 0;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    unsigned budget = 6000;
    while (!(ADC1->SR & ADC_SR_EOC))
      if (!--budget) return false;
    uint32_t raw = ADC1->DR & 4095U;
    if (n) sum += raw;
  }
  *value = (sum + 8U) / 16U;
  return true;
}

static bool supply_check(void)
{
  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK) return false;
  ADC1->CR1 = 0;
  ADC1->SMPR1 |= 7U << 21;
  ADC1->SMPR2 |= 0xfffU;
  ADC1->CR2 = ADC_CR2_EXTSEL | ADC_CR2_EXTTRIG | ADC_CR2_TSVREFE | ADC_CR2_ADON;
  HAL_Delay(1);
  for (unsigned i = 0; i < 3; ++i)
    if (!regular(i, &sync_report.high_raw[i])) return false;
  if (!regular(3, &sync_report.vbat_raw) || !regular(17, &sync_report.vref_raw))
    return false;
  uint32_t ref = sync_report.vref_raw;
  if (!ref) return false;
  sync_report.vdda_mv = (1200U * 4095U + ref/2) / ref;
  sync_report.vbat_mv = (1200U * 13U * sync_report.vbat_raw + ref/2) / ref;
  /* Nominal VREFINT estimates, only for the current 2S bench fixture. */
  return sync_report.vdda_mv >= 3000 && sync_report.vdda_mv <= 3550 &&
         sync_report.vbat_mv >= 6500 && sync_report.vbat_mv <= 8500;
}

static bool prepare_adc(void)
{
  /* F103 injected sequence is right-aligned: length 3 uses JSQ2, JSQ3, JSQ4. */
  sync_report.jsqr = ADC1->JSQR;
  sync_report.smpr2 = ADC1->SMPR2;
  sync_report.ccr4 = TIM1->CCR4;
  if (ADC1->JSQR != ((2U << ADC_JSQR_JL_Pos) | (1U << ADC_JSQR_JSQ3_Pos) |
                     (2U << ADC_JSQR_JSQ4_Pos)) ||
      (ADC1->SMPR2 & 0x1ffU) != 0x49U || !(ADC1->CR1 & ADC_CR1_SCAN) ||
      (ADC1->CR1 & (ADC_CR1_JAUTO | ADC_CR1_JDISCEN)) ||
      (TIM1->CCMR2 & TIM_CCMR2_CC4S) ||
      TIM1->PSC || TIM1->ARR != MINI_FOC_ARR || TIM1->RCR != 1 ||
      TIM1->CCR4 != MINI_FOC_CC4 || (TIM1->CR1 & TIM_CR1_CMS) != TIM_CR1_CMS_0 ||
      TIM1->DIER || (TIM1->CR1 & TIM_CR1_CEN)) return false;
  /* The direct CC4 route gave CC4IF but no JEOC with CCER=MOE=0.
   * OC4REF rises at the down-count crossing. Only route it internally to TRGO.
   * Keep PA11 as CAN_RX. No HAL_TIM_PWM_Start/OC_Start, even for CH4. */
  MODIFY_REG(TIM1->CCMR2, TIM_CCMR2_OC4M, TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4M_2);
  MODIFY_REG(TIM1->CR2, TIM_CR2_MMS, TIM_TRGO_OC4REF);
  MODIFY_REG(ADC1->CR2, ADC_CR2_JEXTSEL, ADC_EXTERNALTRIGINJECCONV_T1_TRGO);
  sync_report.tim_cr2 = TIM1->CR2;
  sync_report.ccmr2 = TIM1->CCMR2;
  TIM1->CNT = 0;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->SR = 0;
  ADC1->SR = 0;
  ADC1->CR2 |= ADC_CR2_ADON;
  HAL_Delay(1);
  HAL_NVIC_ClearPendingIRQ(ADC1_2_IRQn);
  ADC1->CR1 |= ADC_CR1_JEOCIE;
  ADC1->CR2 |= ADC_CR2_JEXTTRIG;
  sync_report.cr2 = ADC1->CR2;
  return true;
}

static void capture(void)
{
  sync_report.state = SYNC_ARMED;
  __HAL_RCC_TIM2_CLK_ENABLE();
  TIM2->CR1 = TIM_CR1_OPM;
  TIM2->PSC = 71;
  TIM2->ARR = SYNC_TIMEOUT_US - 1U;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->SR = 0;
  HAL_NVIC_SetPriority(TIM2_IRQn, 0, 0);
  HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
  TIM2->DIER = TIM_DIER_UIE;
  TIM2->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;

  /* 3x mode with INLx held low selects Hi-Z. Never enable CCxE, CCxNE or MOE. */
  if (!isolated() || !BenchSafety_DiagnosticsAllowed(HAL_GetTick()) ||
      TIM2->CNT > 30U || !(TIM2->CR1 & TIM_CR1_CEN))
  {
    close_window(SYNC_GPIO);
    return;
  }
  GPIOA->BRR = DRV_OFF_Pin;
  __DSB();
  const uint32_t start = HAL_GetTick();
  while (TIM2->CNT < 500U && (TIM2->CR1 & TIM_CR1_CEN))
  {
    if (!sync_report.fault_release_us && (GPIOA->IDR & DRV_FAULT_Pin))
      sync_report.fault_release_us = TIM2->CNT + 1U;
    if (!isolated() || (GPIOA->IDR & DRV_OFF_Pin) || HAL_GetTick() - start > 1U) break;
  }
  sync_report.active_pa = GPIOA->IDR;
  if (!window_ok() || TIM2->CNT < 500U)
  {
    close_window(SYNC_DRIVER_FAULT);
    return;
  }
  sync_report.state = SYNC_RUNNING;
  TIM1->CR1 |= TIM_CR1_CEN;
  sync_report.tim_cr1 = TIM1->CR1;
  sync_report.ccer = TIM1->CCER;
  sync_report.bdtr = TIM1->BDTR;
  while (sync_report.state == SYNC_RUNNING)
  {
    if (HAL_GetTick() - start >= 28U) close_window(SYNC_TIMEOUT);
    else if (!window_ok() && sync_report.state == SYNC_RUNNING)
      close_window(SYNC_DRIVER_FAULT);
  }
}

void CurrentSync_Poll(void)
{
  if (sync_report.state != SYNC_WAIT || sync_report.request != SYNC_KEY) return;
  sync_report.request = 0;
  sync_report.state = SYNC_PREP;
  if (!BenchSafety_DiagnosticsAllowed(HAL_GetTick()) || __HAL_RCC_TIM2_IS_CLK_ENABLED() ||
      SystemCoreClock != 72000000U || HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_ADC) != 12000000U ||
      __get_PRIMASK() || __get_BASEPRI() || __get_FAULTMASK() ||
      (DBGMCU->CR & (DBGMCU_CR_DBG_IWDG_STOP | DBGMCU_CR_DBG_TIM2_STOP)) ||
      IWDG->PR != 4U || IWDG->RLR != 624U || IWDG->SR || !(RCC->CSR & RCC_CSR_LSIRDY))
  {
    sync_report.state = SYNC_GPIO;
    return;
  }
  Drive_ForceOff();
  const uint32_t cr1 = ADC1->CR1, cr2 = ADC1->CR2, sqr3 = ADC1->SQR3;
  const uint32_t tim_cr2 = TIM1->CR2, ccmr2 = TIM1->CCMR2;
  const uint32_t smpr1 = ADC1->SMPR1, smpr2 = ADC1->SMPR2;
  /* 校零镜像保持六路 GPIO 低，TIM1 只产生内部事件。 */
  GPIOA->BRR = IN_A;
  MODIFY_REG(GPIOA->CRH, 0xfffU, 0x222U);
  sync_report.before_pa = GPIOA->IDR;
  bool power_ok = supply_check();
  ADC1->CR2 = 0;
  ADC1->CR1 = cr1;
  ADC1->SMPR1 = smpr1;
  ADC1->SMPR2 = smpr2;
  ADC1->SQR3 = sqr3;
  ADC1->CR2 = cr2;
  if (!power_ok) { sync_report.state = SYNC_POWER; return; }
  if (!isolated()) { sync_report.state = SYNC_GPIO; return; }
  uint32_t before[9] = {0}, configured[9] = {0}, final[9] = {0};
  sync_report.spi = MiniSpi_SyncDriver(before, configured);
  for (unsigned i = 0; i < 9; ++i)
  {
    sync_report.pre[i] = before[i];
    sync_report.configured[i] = configured[i];
  }
  if (sync_report.spi != MINI_SPI_OK) { sync_report.state = SYNC_SPI; return; }
  if (!prepare_adc()) { sync_report.state = SYNC_TRIGGER; return; }
  capture();
  Drive_ForceOff();
  sync_report.adc_sr = ADC1->SR;
  sync_report.tim_sr = TIM1->SR;
  TIM2->DIER = 0;
  TIM2->CR1 = 0;
  TIM2->SR = 0;
  HAL_NVIC_DisableIRQ(TIM2_IRQn);
  HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
  __HAL_RCC_TIM2_CLK_DISABLE();
  ADC1->CR1 = cr1;
  ADC1->CR2 = cr2;
  TIM1->CR2 = tim_cr2;
  TIM1->CCMR2 = ccmr2;
  ADC1->SR = 0;
  HAL_NVIC_ClearPendingIRQ(ADC1_2_IRQn);
  HAL_Delay(2);
  sync_report.after_pa = GPIOA->IDR;
  sync_report.spi = MiniSpi_SyncRead(final);
  for (unsigned i = 0; i < 9; ++i) sync_report.final[i] = final[i];
  if (sync_report.state != SYNC_ANALYZE) return;
  if (sync_report.spi != MINI_SPI_OK) { sync_report.state = SYNC_SPI; return; }
  for (unsigned i = 0; i < 9; ++i)
    if (final[i] != configured[i]) { sync_report.state = SYNC_SPI; return; }
  if (!isolated() || !(GPIOA->IDR & DRV_OFF_Pin))
  { sync_report.state = SYNC_GPIO; return; }
  SyncStats stats;
  SyncState state = CurrentStats_Analyze(&sync_samples, &stats);
  sync_report.stats = stats;
  sync_report.state = state;
}
