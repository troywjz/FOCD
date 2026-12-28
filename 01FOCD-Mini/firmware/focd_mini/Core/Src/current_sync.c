#include "main.h"
#include "bench_safety.h"
#include "current_sync.h"
#include "mini_foc.h"
#ifdef FOCD_PLAYER
#include "encoder_audit.h"
#endif

/* Lab only. Calibration stays Hi-Z. The dedicated jog build requires an
 * additional, distinct one-shot request. Never auto-retry after reset. */
#ifdef FOCD_JOG_CHECK
#include "bench_jog.h"
#endif
extern ADC_HandleTypeDef hadc1;
volatile SyncReport sync_report;
SyncSamples sync_samples;
static volatile SyncReport *active = &sync_report;

#ifdef FOCD_LIVE_CHECK
#include "live_foc.h"
volatile SyncReport live_window;
static LiveControl control;
#elif defined(FOCD_MUSIC_CHECK)
#include "music_check.h"
static uint32_t bus_start_ms;
#endif

#define IN_A (PWM_UL_Pin | PWM_UH_Pin | PWM_VH_Pin | PWM_WH_Pin)
#define IN_B (PWM_VL_Pin | PWM_WL_Pin)
#ifdef FOCD_BRAKE_CHECK
#define SYNC_KEY 0x42524B31U
#elif defined(FOCD_MUSIC_CHECK)
#define SYNC_KEY 0x4D555343U
#else
#define SYNC_KEY 0x53594E43U
#endif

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
  active->elapsed_us = TIM2->CNT;
  active->state = result;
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
#if defined(FOCD_LIVE_CHECK) || defined(FOCD_MUSIC_CHECK)
  const uint16_t entry = (uint16_t)TIM3->CNT;
#endif
  const uint32_t us = TIM2->CNT;
  const uint32_t cnt = TIM1->CNT;
  const uint32_t dir = TIM1->CR1 & TIM_CR1_DIR;
  const uint32_t i = active->count;
  if (!(ADC1->SR & ADC_SR_JEOC) || active->state != SYNC_RUNNING ||
      i >= SYNC_COUNT || !window_ok())
  {
    close_window(SYNC_DRIVER_FAULT);
    ADC1->SR = 0;
    return;
  }
#ifdef FOCD_LIVE_CHECK
  if (active == &live_window)
  {
    if (i >= LIVE_COUNT) { close_window(SYNC_CADENCE); return; }
    LiveFrame *f = &live_frames[i];
    f->flags = (dir ? LIVE_DOWN : 0U) | ((TIM1->SR & TIM_SR_UIF) ? LIVE_UPDATE : 0U);
    TIM1->SR = 0; /* Detect an update event during this calculation. */
    f->start = entry;
    f->us = (uint16_t)us;
    f->cnt = (uint16_t)cnt;
    f->raw[0] = (uint16_t)ADC1->JDR1;
    f->raw[1] = (uint16_t)ADC1->JDR2;
    f->raw[2] = (uint16_t)ADC1->JDR3;
    ADC1->SR = 0;
    const uint16_t begin = (uint16_t)TIM3->CNT;
    __asm volatile ("" ::: "memory");
    bool ok = LiveFoc_Step(&control, i, f);
    __asm volatile ("" ::: "memory");
    f->math_cycles = (uint16_t)(TIM3->CNT - begin);
    if (TIM1->SR & TIM_SR_UIF) f->flags |= LIVE_LATE;
    if (!window_ok())
    {
      ++live_metrics.safety_violations;
      close_window(SYNC_DRIVER_FAULT);
      return;
    }
    if (!ok) { close_window(SYNC_FOC_ERROR); return; }
    f->irq_cycles = (uint16_t)(TIM3->CNT - entry);
    __DMB();
    active->count = i + 1U;
    if ((ADC1->SR & ADC_SR_JEOC) || f->irq_cycles >= LIVE_PERIOD)
      close_window(SYNC_CADENCE);
    else if (i + 1U == LIVE_COUNT)
      close_window(SYNC_ANALYZE);
    return;
  }
#endif
  sync_samples.time_us[i] = (uint16_t)us;
  sync_samples.timer[i] = (uint16_t)(cnt | (dir ? 0x8000U : 0U));
  sync_samples.uvw[i][0] = (uint16_t)ADC1->JDR1;
  sync_samples.uvw[i][1] = (uint16_t)ADC1->JDR2;
  sync_samples.uvw[i][2] = (uint16_t)ADC1->JDR3;
  ADC1->SR = 0;
#ifdef FOCD_MUSIC_CHECK
  if (active == &live_window)
  {
    bool due = (TIM1->SR & TIM_SR_UIF) && dir;
    TIM1->SR = 0;
    if (!due) { close_window(SYNC_CADENCE); return; }
    if (!MusicCheck_Step(sync_samples.uvw[i], i, HAL_GetTick() - bus_start_ms))
    { close_window(SYNC_FOC_ERROR); return; }
    uint16_t cycles = (uint16_t)(TIM3->CNT - entry);
    if (cycles > music_report.live_cycles) music_report.live_cycles = cycles;
    if (!window_ok() || active->state != SYNC_RUNNING) { close_window(SYNC_DRIVER_FAULT); return; }
    if ((TIM1->SR & TIM_SR_UIF) || (ADC1->SR & ADC_SR_JEOC) || cycles >= 3000U)
    { close_window(SYNC_CADENCE); return; }
  }
#endif
  __DMB();
  active->count = i + 1U;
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
    if (!regular(i, &active->high_raw[i])) return false;
  if (!regular(3, &active->vbat_raw) || !regular(17, &active->vref_raw))
    return false;
  uint32_t ref = active->vref_raw;
  if (!ref) return false;
  active->vdda_mv = (1200U * 4095U + ref/2) / ref;
  active->vbat_mv = (1200U * 13U * active->vbat_raw + ref/2) / ref;
  /* Nominal VREFINT estimates, only for the current 2S bench fixture. */
  if (active->vdda_mv < 3000 || active->vdda_mv > 3550) return false;
#ifdef FOCD_JOG_CHECK
  return active->vbat_mv >= BENCH_BUS_MIN_MV && active->vbat_mv <= BENCH_BUS_MAX_MV;
#else
  return active->vbat_mv >= 6500 && active->vbat_mv <= 8500;
#endif
}

static bool prepare_adc(void)
{
  /* F103 injected sequence is right-aligned: length 3 uses JSQ2, JSQ3, JSQ4. */
  active->jsqr = ADC1->JSQR;
  active->smpr2 = ADC1->SMPR2;
  active->ccr4 = TIM1->CCR4;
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
  active->tim_cr2 = TIM1->CR2;
  active->ccmr2 = TIM1->CCMR2;
  /* Restart in the up direction even after the calibration stopped on down-count. */
  CLEAR_BIT(TIM1->CR1, TIM_CR1_CMS);
  CLEAR_BIT(TIM1->CR1, TIM_CR1_DIR);
  SET_BIT(TIM1->CR1, TIM_CR1_CMS_0);
  TIM1->CNT = 0;
#if defined(FOCD_LIVE_CHECK) || defined(FOCD_MUSIC_CHECK)
  /* UG crosses the timer clock domain. Wait for UIF before changing RCR;
   * an immediate preload write on F103 placed the first update at the valley. */
  if (active == &live_window) TIM1->RCR = 0;
#endif
  TIM1->SR = 0;
  TIM1->EGR = TIM_EGR_UG;
  unsigned wait = 256;
  while (!(TIM1->SR & TIM_SR_UIF) && --wait) {}
  TIM1->RCR = 1U;
  if (!wait) return false;
  TIM1->SR = 0;
  ADC1->SR = 0;
  ADC1->CR2 |= ADC_CR2_ADON;
  HAL_Delay(1);
  HAL_NVIC_ClearPendingIRQ(ADC1_2_IRQn);
  ADC1->CR1 |= ADC_CR1_JEOCIE;
  ADC1->CR2 |= ADC_CR2_JEXTTRIG;
  active->cr2 = ADC1->CR2;
  return true;
}

static void capture(void)
{
  active->state = SYNC_ARMED;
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
    if (!active->fault_release_us && (GPIOA->IDR & DRV_FAULT_Pin))
      active->fault_release_us = TIM2->CNT + 1U;
    if (!isolated() || (GPIOA->IDR & DRV_OFF_Pin) || HAL_GetTick() - start > 1U) break;
  }
  active->active_pa = GPIOA->IDR;
  if (!window_ok() || TIM2->CNT < 500U)
  {
    close_window(SYNC_DRIVER_FAULT);
    return;
  }
  active->state = SYNC_RUNNING;
  TIM1->CR1 |= TIM_CR1_CEN;
  active->tim_cr1 = TIM1->CR1;
  active->ccer = TIM1->CCER;
  active->bdtr = TIM1->BDTR;
  while (active->state == SYNC_RUNNING)
  {
    if (HAL_GetTick() - start >= 28U) close_window(SYNC_TIMEOUT);
    else if (!window_ok() && active->state == SYNC_RUNNING)
      close_window(SYNC_DRIVER_FAULT);
  }
}

static void run_window(void)
{
  active->state = SYNC_PREP;
  if (!BenchSafety_DiagnosticsAllowed(HAL_GetTick()) || __HAL_RCC_TIM2_IS_CLK_ENABLED() ||
      SystemCoreClock != 72000000U || HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_ADC) != 12000000U ||
      __get_PRIMASK() || __get_BASEPRI() || __get_FAULTMASK() ||
      (DBGMCU->CR & (DBGMCU_CR_DBG_IWDG_STOP | DBGMCU_CR_DBG_TIM2_STOP)) ||
      IWDG->PR != 4U || IWDG->RLR != 624U || IWDG->SR || !(RCC->CSR & RCC_CSR_LSIRDY))
  {
    active->state = SYNC_GPIO;
    return;
  }
  Drive_ForceOff();
  const uint32_t cr1 = ADC1->CR1, cr2 = ADC1->CR2, sqr3 = ADC1->SQR3;
  const uint32_t tim_cr2 = TIM1->CR2, ccmr2 = TIM1->CCMR2;
  const uint32_t smpr1 = ADC1->SMPR1, smpr2 = ADC1->SMPR2;
  /* 校零镜像保持六路 GPIO 低，TIM1 只产生内部事件。 */
  GPIOA->BRR = IN_A;
  MODIFY_REG(GPIOA->CRH, 0xfffU, 0x222U);
  active->before_pa = GPIOA->IDR;
#ifdef FOCD_MUSIC_CHECK
  bus_start_ms = HAL_GetTick();
#endif
  bool power_ok = supply_check();
  ADC1->CR2 = 0;
  ADC1->CR1 = cr1;
  ADC1->SMPR1 = smpr1;
  ADC1->SMPR2 = smpr2;
  ADC1->SQR3 = sqr3;
  ADC1->CR2 = cr2;
  if (!power_ok) { active->state = SYNC_POWER; return; }
  if (!isolated()) { active->state = SYNC_GPIO; return; }
  uint32_t before[9] = {0}, configured[9] = {0}, final[9] = {0};
  active->spi = MiniSpi_SyncDriver(before, configured, SYNC_GAIN_MV_A);
  for (unsigned i = 0; i < 9; ++i)
  {
    active->pre[i] = before[i];
    active->configured[i] = configured[i];
  }
  if (active->spi != MINI_SPI_OK) { active->state = SYNC_SPI; return; }
#ifdef FOCD_LIVE_CHECK
  if (active == &live_window)
  {
    uint32_t zero[3];
    for (unsigned k = 0; k < 3; ++k) zero[k] = sync_report.stats.zero[k];
    if (__HAL_RCC_TIM3_IS_CLK_ENABLED() ||
        !LiveFoc_Init(&control, zero, active->vdda_mv, active->vbat_raw))
    { active->state = SYNC_FOC_ERROR; return; }
  }
#endif
  if (!prepare_adc()) { active->state = SYNC_TRIGGER; return; }
#ifdef FOCD_MUSIC_CHECK
  if (__HAL_RCC_TIM3_IS_CLK_ENABLED() ||
      (active == &live_window && !MusicCheck_Start()))
  { close_window(SYNC_FOC_ERROR); return; }
#endif
#if defined(FOCD_LIVE_CHECK) || defined(FOCD_MUSIC_CHECK)
  /* Free-running 16-bit TIM3 at 72 MHz, no pin or interrupt. Unsigned deltas
   * are valid across wrap because a control period is 3600 timer ticks. */
  __HAL_RCC_TIM3_CLK_ENABLE();
  TIM3->CR1 = 0;
  TIM3->CCER = 0;
  TIM3->DIER = 0;
  TIM3->PSC = 0;
  TIM3->ARR = 65535U;
  TIM3->EGR = TIM_EGR_UG;
  TIM3->CR1 = TIM_CR1_CEN;
#endif
  capture();
  Drive_ForceOff();
#ifdef FOCD_MUSIC_CHECK
  if (active == &live_window) MusicCheck_Stop();
#endif
#if defined(FOCD_LIVE_CHECK) || defined(FOCD_MUSIC_CHECK)
  TIM3->CR1 = 0;
  __HAL_RCC_TIM3_CLK_DISABLE();
#endif
  active->adc_sr = ADC1->SR;
  active->tim_sr = TIM1->SR;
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
  active->after_pa = GPIOA->IDR;
  active->spi = MiniSpi_SyncRead(final);
  for (unsigned i = 0; i < 9; ++i) active->final[i] = final[i];
  if (active->state != SYNC_ANALYZE) return;
  if (active->spi != MINI_SPI_OK) { active->state = SYNC_SPI; return; }
  for (unsigned i = 0; i < 9; ++i)
    if (final[i] != configured[i]) { active->state = SYNC_SPI; return; }
  if (!isolated() || !(GPIOA->IDR & DRV_OFF_Pin))
  { active->state = SYNC_GPIO; return; }
#ifdef FOCD_MUSIC_CHECK
  if (active == &live_window && (music_report.spi != MINI_SPI_OK ||
      music_report.live_frames != SYNC_COUNT || !music_report.peak_ref ||
      music_report.min_ccr < 600 || music_report.max_ccr > 1200))
  { active->state = SYNC_FOC_ERROR; return; }
#endif
#ifdef FOCD_LIVE_CHECK
  if (active == &live_window)
  {
    active->state = active->count == LIVE_COUNT ? LiveFoc_Analyze() : SYNC_CADENCE;
    return;
  }
#endif
  SyncStats stats;
  SyncState state = CurrentStats_Analyze(&sync_samples, &stats);
  active->stats = stats;
  active->state = state;
}


#ifdef FOCD_BRAKE_CHECK
volatile BrakeReport brake_report;
enum { BRAKE_IDLE, BRAKE_RELEASE, BRAKE_ARMED, BRAKE_PASS, BRAKE_BLOCKED };

/* First observation in the PA6 callback, before software touches BDTR. */
void CurrentSync_FaultSnapshot(void)
{
  if (brake_report.state != BRAKE_ARMED) return;
  if (!brake_report.edges)
  {
    brake_report.irq_bdtr = TIM1->BDTR;
    brake_report.irq_sr = TIM1->SR;
    brake_report.irq_pa = GPIOA->IDR;
    brake_report.irq_ccer = TIM1->CCER;
    brake_report.irq_us = TIM2->CNT;
  }
  ++brake_report.edges;
}

static void check_break(void)
{
  volatile BrakeReport *b = &brake_report;
  b->state = BRAKE_BLOCKED;
  b->before = GPIOA->IDR;
  if (!BenchSafety_DiagnosticsAllowed(HAL_GetTick()) || !isolated() ||
      (b->before & DRV_FAULT_Pin) || __HAL_RCC_TIM2_IS_CLK_ENABLED() ||
      (TIM1->CR1 & TIM_CR1_CEN) || TIM1->DIER || TIM1->BDTR != TIM_BDTR_BKP ||
      (sync_report.final[4] & 0xffU) != 0x64U || (sync_report.final[3] & 0xffU) != 6U)
    return;
  const uint32_t map = (AFIO->MAPR & ~AFIO_MAPR_SWJ_CFG) | AFIO_MAPR_SWJ_CFG_JTAGDISABLE;
  AFIO->MAPR = (map & ~AFIO_MAPR_TIM1_REMAP) | AFIO_MAPR_TIM1_REMAP_PARTIALREMAP;
  b->remap = AFIO->MAPR;
  __HAL_RCC_TIM2_CLK_ENABLE();
  TIM2->CR1 = TIM_CR1_OPM;
  TIM2->PSC = 71;
  TIM2->ARR = 2999;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->SR = 0;
  HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
  TIM2->DIER = TIM_DIER_UIE;
  TIM2->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
  bool pass = false;
  if ((b->remap & AFIO_MAPR_TIM1_REMAP) != AFIO_MAPR_TIM1_REMAP_PARTIALREMAP ||
      !isolated() || !(TIM2->CR1 & TIM_CR1_CEN) || TIM2->CNT >= 30U) goto done;
  /* 3x INL=0. GPIO low, CCER=0, CEN=0 through the entire experiment. */
  b->state = BRAKE_RELEASE;
  GPIOA->BRR = DRV_OFF_Pin;
  __DSB();
  while (TIM2->CNT < 500U && (TIM2->CR1 & TIM_CR1_CEN))
    if (!isolated() || (GPIOA->IDR & DRV_OFF_Pin)) goto done;
  b->high_z = GPIOA->IDR;
  if (!window_ok() || (TIM1->CR1 & TIM_CR1_CEN) || TIM2->CNT >= 700U) goto done;
  TIM1->BDTR = TIM_BDTR_BKE;
  TIM1->SR = 0;
  __DSB();
  if (!window_ok() || TIM1->BDTR != TIM_BDTR_BKE || (TIM1->SR & TIM_SR_BIF)) goto done;
  b->state = BRAKE_ARMED;
  TIM1->BDTR = TIM_BDTR_BKE | TIM_BDTR_MOE;
  __DSB();
  /* RM0008 p.323: resynchronization delays MOE readback after a write. */
  for (unsigned i = 0; i < 72; ++i) __NOP();
  b->enabled = TIM1->BDTR;
  if (!(GPIOA->IDR & DRV_FAULT_Pin) || (TIM1->SR & TIM_SR_BIF) ||
      b->edges || TIM1->CCER || (TIM1->CR1 & TIM_CR1_CEN)) goto done;
  b->request_us = TIM2->CNT;
  GPIOA->BSRR = DRV_OFF_Pin;
  __DSB();
  while (!b->edges && (TIM2->CR1 & TIM_CR1_CEN) && TIM2->CNT < 2000U) {}
  pass = b->enabled == (TIM_BDTR_BKE | TIM_BDTR_MOE) && b->edges == 1U &&
         b->irq_bdtr == TIM_BDTR_BKE && (b->irq_sr & TIM_SR_BIF) && !b->irq_ccer &&
         (b->irq_pa & (DRV_OFF_Pin | DRV_FAULT_Pin)) == DRV_OFF_Pin &&
         b->irq_us >= b->request_us && b->irq_us < 2000U && (TIM2->CR1 & TIM_CR1_CEN);
done:
  Drive_ForceOff();
  TIM2->DIER = TIM2->CR1 = TIM2->SR = 0;
  HAL_NVIC_DisableIRQ(TIM2_IRQn);
  HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
  __HAL_RCC_TIM2_CLK_DISABLE();
  TIM1->BDTR = TIM_BDTR_BKP;
  AFIO->MAPR = map;
  __DSB();
  TIM1->SR = 0;
  b->after = GPIOA->IDR;
  b->final_bdtr = TIM1->BDTR;
  b->final_ccer = TIM1->CCER;
  b->final_cr1 = TIM1->CR1;
  b->state = pass && isolated() && (b->after & DRV_OFF_Pin) &&
             !(b->final_cr1 & TIM_CR1_CEN) && sync_report.state == SYNC_PASS ?
             BRAKE_PASS : BRAKE_BLOCKED;
}
#endif

void CurrentSync_Poll(void)
{
#ifdef FOCD_PLAYER
  /* Hand-turn testing owns this entire boot. Drop conflicting requests,
   * even after it ends, so no queued action can energize the motor. */
  if (sync_report.state == SYNC_WAIT && (encoder_audit.request || encoder_audit.state))
  {
    EncoderAudit_Poll();
    sync_report.request = 0;
    player_input.command = 0;
    return;
  }
#endif
#ifdef FOCD_JOG_CHECK
  if (sync_report.state == SYNC_PASS && brake_report.state == BRAKE_PASS)
    BenchJog_Poll();
#endif
#ifdef FOCD_MUSIC_CHECK
  MusicCheck_Poll();
#endif
  if (sync_report.state != SYNC_WAIT || sync_report.request != SYNC_KEY) return;
  sync_report.request = 0;
#ifdef FOCD_MUSIC_CHECK
  if (!MusicCheck_Qualify()) { sync_report.state = SYNC_ENCODER; return; }
#endif
  run_window();
#ifdef FOCD_BRAKE_CHECK
  if (sync_report.state == SYNC_PASS) check_break();
#endif
#if defined(FOCD_LIVE_CHECK) || defined(FOCD_MUSIC_CHECK)
  /* Only a complete and independently verified zero batch admits live input. */
  if (sync_report.state != SYNC_PASS) return;
  active = &live_window;
  run_window();
  active = &sync_report;
#endif
}
