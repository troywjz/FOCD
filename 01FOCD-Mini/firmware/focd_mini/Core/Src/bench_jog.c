#include "bench_jog.h"
#include "bench_safety.h"
#include "current_sync.h"

/* Bounded commissioning windows. No software delay can
 * extend a pulse: PWM2 is inactive at CNT=0 and hardware OPM clears CEN.
 * The jog uses only PA8. The separate response probe drives U or V+W.
 * Neither image arms automatically at boot. */
_Static_assert(JOG_WIDTH <= 45 && JOG_TICKS == 1440 && JOG_PERIOD_US >= 50,
               "review pulse width and rate");
_Static_assert(JOG_FRAMES * JOG_PERIOD_US + 1000 < JOG_MAX_US && JOG_MAX_US <= 10000,
               "review the absolute TIM2 cutoff");

#ifdef FOCD_PLAYER
volatile JogReport player_hw;
static const SongWindow *audio_plan;
static PlayerResult *audio_result;
static unsigned audio_axis;
_Static_assert(SONG_HIGH_TICKS == 180 && SONG_MIN_GAP_US >= 200, "review audio pulse bounds");
#else
volatile JogReport jog_preview, jog_once;
#endif
#ifdef FOCD_FIELD_CHECK
#ifdef FOCD_STEP_CHECK
volatile StepReport step_report;
volatile StepTrace step_trace;
static volatile JogReport step_capture;
static uint32_t checked_ms;
_Static_assert(STEP_WIDTH <= 180 && STEP_WINDOW_US + 1000 < STEP_TIMEOUT_US &&
               STEP_TIMEOUT_US <= 45000 && STEP_TIMEOUT_US < STEP_SPACING_MS * 1000U,
               "check winding impulse bound");
#endif
_Static_assert((int)FIELD_TOP == (int)JOG_TICKS && FIELD_MAX_TICKS <= 180 &&
               FIELD_PERIOD_US >= 500 && FIELD_SLOTS * FIELD_PERIOD_US + 1000 < JOG_MAX_US,
               "review differential pulse and thermal budget");
#define CHANNELS (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E)
#define GPIO_MODE 0xbbbU
#else
volatile JogSeries jog_series;
volatile JogReport jog_segments[JOG_SEGMENTS];
#define CHANNELS TIM_CCER_CC1E
#define GPIO_MODE 0x22bU
#endif
#ifndef FOCD_PLAYER
static uint32_t preview_ms;
#endif
_Static_assert(JOG_SEGMENTS == 5 && JOG_SPACING_MS >= 250, "check total energy and cooling");
#define HIGHS (PWM_UH_Pin | PWM_VH_Pin | PWM_WH_Pin)
#define LOW_B (PWM_VL_Pin | PWM_WL_Pin)

static bool safe_idle(void)
{
  return BenchSafety_DiagnosticsAllowed(HAL_GetTick()) &&
      !(GPIOA->IDR & (HIGHS | DRV_FAULT_Pin)) && (GPIOA->CRH & 0xfffU) == 0x222U &&
      (GPIOA->CRL & 0xfff00000U) == 0x24200000U && (GPIOB->CRL & 0xffU) == 0x22U &&
      !TIM1->CCER && !TIM1->DIER && !TIM1->CCR1 && !TIM1->CCR2 && !TIM1->CCR3;
}

static bool ready(bool power)
{
  uint32_t pa = GPIOA->IDR, pb = GPIOB->IDR;
  return (pa & (DRV_OFF_Pin | DRV_FAULT_Pin | HIGHS | PWM_UL_Pin)) ==
         (DRV_FAULT_Pin | (power ? PWM_UL_Pin : 0U)) &&
         (pb & LOW_B) == (power ? LOW_B : 0U) &&
         (TIM2->CR1 & TIM_CR1_CEN) && TIM1->CR1 == TIM_CR1_OPM &&
         TIM1->BDTR == (TIM_BDTR_BKE | TIM_BDTR_MOE) && !(TIM1->SR & TIM_SR_BIF) &&
         !TIM1->CNT && TIM1->CCER == CHANNELS && !TIM1->RCR && !TIM1->PSC &&
         TIM1->ARR == JOG_TICKS - 1U && !TIM1->SMCR && (GPIOA->CRH & 0xfffU) == GPIO_MODE &&
#ifdef FOCD_FIELD_CHECK
         TIM1->CCMR1 == (TIM_OCMODE_PWM2 | (TIM_OCMODE_PWM2 << 8)) &&
         TIM1->CCMR2 == TIM_OCMODE_PWM2 &&
#ifdef FOCD_PLAYER
         (TIM1->CCR1 == FIELD_TOP || TIM1->CCR1 == FIELD_TOP - SONG_HIGH_TICKS) &&
         (TIM1->CCR2 == FIELD_TOP || TIM1->CCR2 == FIELD_TOP - SONG_HIGH_TICKS) &&
         (TIM1->CCR3 == FIELD_TOP || TIM1->CCR3 == FIELD_TOP - SONG_HIGH_TICKS) &&
         (TIM1->CCR1 == FIELD_TOP || TIM1->CCR2 == FIELD_TOP || TIM1->CCR3 == FIELD_TOP);
#elif defined(FOCD_STEP_CHECK)
         StepCheck_Compares(TIM1->CCR1, TIM1->CCR2, TIM1->CCR3, FIELD_TOP);
#else
         TIM1->CCR1 >= FIELD_TOP - FIELD_MAX_TICKS && TIM1->CCR1 <= FIELD_TOP &&
         TIM1->CCR2 >= FIELD_TOP - FIELD_MAX_TICKS && TIM1->CCR2 <= FIELD_TOP &&
         TIM1->CCR3 == TIM1->CCR2 && (TIM1->CCR1 == FIELD_TOP || TIM1->CCR2 == FIELD_TOP);
#endif
#else
         TIM1->CCR1 == JOG_TICKS - JOG_WIDTH && TIM1->CCMR1 == TIM_OCMODE_PWM2;
#endif
}

static JogState sample(volatile uint16_t *out, volatile JogReport *r, uint32_t limit)
{
  ADC1->SR = 0;
  ADC1->CR2 |= ADC_CR2_JSWSTART;
  unsigned wait = 160;
  while (!(ADC1->SR & ADC_SR_JEOC) && --wait) {}
  if (!wait) return JOG_ADC;
  uint32_t adc[3] = {ADC1->JDR1, ADC1->JDR2, ADC1->JDR3};
  int32_t sum = 0;
  for (unsigned k = 0; k < 3; ++k)
  {
    if (out) out[k] = (uint16_t)adc[k];
    int32_t diff = (int32_t)adc[k] - (int32_t)sync_report.stats.zero[k];
    sum += diff;
    uint32_t mag = (uint32_t)(diff < 0 ? -diff : diff);
    if (mag > r->peak) r->peak = mag;
    if (mag > limit) return JOG_CURRENT;
  }
  return (sum < -30 || sum > 30) ? JOG_CURRENT : JOG_RUNNING;
}

#ifdef FOCD_FIELD_CHECK
static JogState emit_cell(volatile JogReport *r, bool power, unsigned i, FieldCommand c)
{
  /* Direct writes at rest, then one hardware-terminated interval. */
  TIM1->CCR1 = c.compare[0];
  TIM1->CCR2 = c.compare[1];
  TIM1->CCR3 = c.compare[2];
  if (!ready(power) || TIM1->CCR1 != c.compare[0] || TIM1->CCR2 != c.compare[1] ||
      TIM1->CCR3 != c.compare[2]) return JOG_DRIVER;
  TIM1->SR = ~TIM_SR_UIF & 0xffffU;
  TIM1->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
  unsigned wait = 512;
  uint32_t observed = 0;
  while ((TIM1->CR1 & TIM_CR1_CEN) && --wait) observed |= GPIOA->IDR;
  uint16_t pins = (uint16_t)((observed & HIGHS) >> 8);
#if !defined(FOCD_STEP_CHECK) && !defined(FOCD_PLAYER)
  r->pins[i] = pins;
#endif
  r->count = i + 1U;
  if (pins != c.mask || (observed & (DRV_OFF_Pin | (power ? 0U : PWM_UL_Pin))))
  { r->pin_fault = i + 1; return JOG_GPIO; }
  if (c.mask) ++r->pin_seen;
  if (!wait || !(TIM1->SR & TIM_SR_UIF) || !ready(power)) return JOG_TIMING;
  return JOG_RUNNING;
}

#ifdef FOCD_PLAYER
/* Average for the directional test only. Every individual reading still goes
 * through sample() and its unchanged phase-current and residual interlocks. */
static JogState audio_average(uint16_t average[3], volatile JogReport *r, bool power)
{
  uint32_t sum[3] = {0};
  for (unsigned n = 0; n < SONG_ADC_READS; ++n)
  {
    uint16_t raw[3];
    if (!ready(power) || MotorPlayer_Cancelled()) return JOG_DRIVER;
    JogState rc = sample(raw, r, power ? JOG_RAW_LIMIT : 16U);
    if (rc != JOG_RUNNING) return rc;
    for (unsigned k = 0; k < 3; ++k) sum[k] += raw[k];
  }
  for (unsigned k = 0; k < 3; ++k)
    average[k] = (uint16_t)((sum[k] + SONG_ADC_READS/2U) / SONG_ADC_READS);
  return JOG_RUNNING;
}

static bool audio_supply(volatile JogReport *r)
{
  ADC1->SR = 0;
  ADC1->CR2 |= ADC_CR2_SWSTART;
  unsigned budget = 512;
  while (!(ADC1->SR & ADC_SR_EOC) && --budget) {}
  if (!budget) return false;
  r->bus_raw = ADC1->DR;
  if (r->bus_raw > 4095) return false;
  uint32_t mv = (r->bus_raw * sync_report.vdda_mv * 13U + 2047U) / 4095U;
  return mv >= BENCH_BUS_MIN_MV && mv <= BENCH_BUS_MAX_MV &&
         r->bus_raw + BENCH_BUS_STEP_CODES >= sync_report.vbat_raw &&
         r->bus_raw <= sync_report.vbat_raw + BENCH_BUS_STEP_CODES;
}

static JogState measure_response(volatile JogReport *r, bool power)
{
  const SongWindow *p = audio_plan;
  PlayerResult *result = audio_result;
  if (!result || !MotorSong_Check(p, audio_axis)) return JOG_PRECONDITION;
  SongResponse recent = {0};
  r->start_us = TIM2->CNT + 60U;
  if (r->start_us > 1500U) return JOG_TIMING;
  uint32_t supply_us = r->start_us;
  for (unsigned i = 0; i < p->count; ++i)
  {
    uint32_t due = r->start_us + p->at_us[i];
    const unsigned mask = p->mask[i];
    if (mask != audio_axis && mask != (7U ^ audio_axis)) return JOG_GPIO;
    FieldCommand c = {.mask = (uint16_t)mask};
    for (unsigned k = 0; k < 3; ++k)
      c.compare[k] = FIELD_TOP - ((mask & (1U << k)) ? SONG_HIGH_TICKS : 0U);
    /* No catch-up. A stale cell is dropped with a latched timing error. */
    while (TIM2->CNT < due && (TIM2->CR1 & TIM_CR1_CEN) && (GPIOA->IDR & DRV_FAULT_Pin))
      if (MotorPlayer_Cancelled()) return JOG_DRIVER;
    if (!ready(power) || MotorPlayer_Cancelled()) return JOG_DRIVER;
    uint32_t late = TIM2->CNT - due;
    if (late > result->max_late_us) result->max_late_us = late;
    if (late > 12U) return JOG_TIMING;
    uint16_t pre[3], post[3];
    JogState rc = audio_average(pre, r, power);
    if (rc != JOG_RUNNING) return rc;
    if (MotorPlayer_Cancelled() || TIM2->CNT > due + SONG_PRE_BUDGET_US) return JOG_TIMING;
    unsigned slot = i % 8;
    r->start[slot] = (uint16_t)TIM2->CNT;
    r->mask[slot] = (uint16_t)mask;
    result->last_mask = mask;
    rc = emit_cell(r, power, i, c);
    if (rc != JOG_RUNNING) return rc;
    uint32_t at = TIM2->CNT + JOG_SETTLE_US;
    while (TIM2->CNT < at && (TIM2->CR1 & TIM_CR1_CEN)) {}
    if (!ready(power) || TIM2->CNT > at + 6U) return JOG_TIMING;
    rc = audio_average(post, r, power);
    if (rc != JOG_RUNNING) return rc;
    for (unsigned k = 0; k < 3; ++k)
    {
      r->before[slot][k] = pre[k];
      r->after[slot][k] = post[k];
      int32_t d = (int32_t)pre[k] - (int32_t)sync_report.stats.zero[k];
      uint32_t mag = (uint32_t)(d < 0 ? -d : d);
      if (mag > result->response.pre_peak) result->response.pre_peak = mag;
    }
    if (power)
    {
      if (!MotorSong_Measure(&result->response, audio_axis, mask, pre, post) ||
          !MotorSong_Measure(&recent, audio_axis, mask, pre, post)) return JOG_RESPONSE;
      if (recent.pairs >= 6 && recent.negative == recent.positive)
      {
        if (!MotorSong_Response(&recent)) return JOG_RESPONSE;
        recent = (SongResponse){0};
      }
    }
    if (TIM2->CNT - supply_us >= 4000U)
    {
      if (!audio_supply(r)) return JOG_ADC;
      supply_us = TIM2->CNT;
    }
  }
  if (power && !MotorSong_Response(&result->response)) return JOG_RESPONSE;
  return r->pin_seen == p->count ? JOG_DONE : JOG_GPIO;
}
#elif defined(FOCD_STEP_CHECK)
static JogState measure_response(volatile JogReport *r, bool power)
{
  bool sweeping = r == &step_capture;
  unsigned index = step_report.count;
  unsigned period = sweeping ? StepCheck_Period(index) : 200U;
  if (!period) return JOG_TIMING;
  unsigned length = sweeping ? STEP_WINDOW_US / period : STEP_PROBE_COUNT;
  if (length > STEP_MAX_SAMPLES) return JOG_TIMING;
  StepWindow w = {0};
#ifdef FOCD_SWEEP_CHECK
  StepWindow recent = {0};
#endif
  /* Finish setting up the accumulator before scheduling the first cell.
   * Leave a quiet interval for the first compare calculation. */
  r->start_us = TIM2->CNT + 50U;
  if (r->start_us >= 1000U) return JOG_TIMING;
  for (unsigned i = 0; i < length; ++i)
  {
    unsigned sector = sweeping ? index / STEP_REPEATS : i / STEP_BATCH;
    unsigned mask = StepCheck_Mask(sector);
    if (!mask) return JOG_GPIO;
    FieldCommand c = {.mask = (uint16_t)mask};
    for (unsigned k = 0; k < 3; ++k)
      c.compare[k] = FIELD_TOP - ((mask & (1U << k)) ? STEP_WIDTH : 0U);
    uint32_t due = r->start_us + i * period;
    while (TIM2->CNT < due && (TIM2->CR1 & TIM_CR1_CEN) && (GPIOA->IDR & DRV_FAULT_Pin)) {}
    if (!ready(power)) return JOG_DRIVER;
    if (TIM2->CNT > due + 12U) return JOG_TIMING;
    unsigned slot = i % STEP_BATCH;
    step_trace.mask = mask;
    step_trace.pre_us[slot] = (uint16_t)TIM2->CNT;
    step_trace.started = i + 1U;
    JogState before = sample(step_trace.pre[slot], r, power ? JOG_RAW_LIMIT : 16U);
    if (before != JOG_RUNNING) return before;
    if (!ready(power) || TIM2->CNT > due + 30U) return JOG_TIMING;
    JogState rc = emit_cell(r, power, i, c);
    if (rc != JOG_RUNNING) return rc;
    uint32_t at = TIM2->CNT + JOG_SETTLE_US;
    while (TIM2->CNT < at && (TIM2->CR1 & TIM_CR1_CEN)) {}
    if (!ready(power) || TIM2->CNT > at + 6U) return JOG_TIMING;
    step_trace.post_us[slot] = (uint16_t)TIM2->CNT;
    rc = sample(r->samples[i], r, power ? JOG_RAW_LIMIT : 16U);
    if (rc != JOG_RUNNING) return rc;
    for (unsigned k = 0; k < 3; ++k) step_trace.post[slot][k] = r->samples[i][k];
    step_trace.finished = i + 1U;
    if (!StepCheck_Accumulate(&w, mask, r->samples[i], r->baseline_sum)) return JOG_ADC;
#ifdef FOCD_SWEEP_CHECK
    if (sweeping)
    {
      if (!StepCheck_Accumulate(&recent, mask, r->samples[i], r->baseline_sum)) return JOG_ADC;
    }
#endif
    if (w.count % STEP_BATCH == 0 || i + 1U == length)
    {
      w.peak = r->peak;
      w.bus_raw = r->bus_raw;
      w.duration_us = TIM2->CNT - r->start_us;
      if (sweeping) step_report.windows[index] = w;
      else r->probe[sector] = w;
      if (power && !StepCheck_Response(&w)) return JOG_RESPONSE;
#ifdef FOCD_SWEEP_CHECK
      /* Publish this batch before returning, also on a local response trip. */
      if (sweeping && recent.count == 24)
      {
        if (!StepCheck_Response(&recent)) return JOG_RESPONSE;
        recent = (StepWindow){0};
      }
#endif
      if (!sweeping) w = (StepWindow){0};
    }
  }
  return r->pin_seen == length ? JOG_DONE : JOG_GPIO;
}
#else
static JogState measure_response(volatile JogReport *r, bool power)
{
  for (unsigned i = 0; i < FIELD_SLOTS; ++i)
  {
    FieldCommand c;
    if (!FieldProbe_Command(i, &c) || !ready(power)) return JOG_DRIVER;
    const uint32_t due = r->start_us + i * FIELD_PERIOD_US;
    while (TIM2->CNT < due && (TIM2->CR1 & TIM_CR1_CEN) && (GPIOA->IDR & DRV_FAULT_Pin)) {}
    if (TIM2->CNT > due + 10U) return JOG_TIMING;
    if (!ready(power)) return JOG_DRIVER;
    r->at[i][0] = (uint16_t)TIM2->CNT;
    JogState rc = sample(r->samples[i][0], r, 16);
    if (rc != JOG_RUNNING) return rc;
    rc = emit_cell(r, power, i, c);
    uint32_t end = TIM2->CNT;
    if (rc != JOG_RUNNING) return rc;
    for (unsigned n = 1; n < FIELD_SAMPLES; ++n)
    {
      uint32_t at = end + FieldProbe_Delay(n);
      while (TIM2->CNT < at && (TIM2->CR1 & TIM_CR1_CEN) && (GPIOA->IDR & DRV_FAULT_Pin)) {}
      if (!ready(power)) return JOG_DRIVER;
      r->at[i][n] = (uint16_t)TIM2->CNT;
      if (r->at[i][n] > at + 6U) return JOG_TIMING;
      rc = sample(r->samples[i][n], r, power ? JOG_RAW_LIMIT : 16U);
      if (rc != JOG_RUNNING) return rc;
    }
  }
  return r->pin_seen == 12 ? JOG_DONE : JOG_RESPONSE;
}
#endif
#endif

static void burst(volatile JogReport *r, bool power)
{
  r->state = JOG_PRECONDITION;
#ifdef FOCD_STEP_CHECK
  step_trace = (StepTrace){0};
#endif
  if (!safe_idle() || __HAL_RCC_TIM2_IS_CLK_ENABLED() ||
      (DBGMCU->CR & (DBGMCU_CR_DBG_TIM1_STOP | DBGMCU_CR_DBG_TIM2_STOP | DBGMCU_CR_DBG_IWDG_STOP)) ||
      __get_PRIMASK() || __get_BASEPRI() || __get_FAULTMASK() ||
      sync_report.vbat_mv < BENCH_BUS_MIN_MV || sync_report.vbat_mv > BENCH_BUS_MAX_MV ||
      (sync_report.final[3] & 255U) != 6U || (sync_report.final[4] & 255U) != 0x64U ||
      (sync_report.final[6] & 255U) != 0x10U || (sync_report.final[7] & 255U) != 1U ||
      ADC1->JSQR != 0x00210400U || (ADC1->SMPR2 & 0x1ffU) != 0x49U) return;
  uint32_t regs[9] = {0};
  if (MiniSpi_SyncRead(regs) != MINI_SPI_OK) return;
  for (unsigned k = 0; k < 9; ++k)
    if (regs[k] != sync_report.final[k]) return;
  if (!safe_idle()) return;

  const uint32_t map = (AFIO->MAPR & ~AFIO_MAPR_SWJ_CFG) | AFIO_MAPR_SWJ_CFG_JTAGDISABLE;
  const uint32_t old1 = ADC1->CR1, old2 = ADC1->CR2, old3 = ADC1->SQR3;
  AFIO->MAPR = (map & ~AFIO_MAPR_TIM1_REMAP) | AFIO_MAPR_TIM1_REMAP_PARTIALREMAP;
  ADC1->CR1 = ADC_CR1_SCAN;
  ADC1->SQR3 = 3;
  ADC1->CR2 = ADC_CR2_JEXTSEL | ADC_CR2_JEXTTRIG | ADC_CR2_EXTSEL |
              ADC_CR2_EXTTRIG | ADC_CR2_ADON;
  /* DIR is read-only until we have left center-aligned mode. */
  TIM1->CR1 = 0;
  TIM1->CR1 = TIM_CR1_OPM;
  TIM1->CR2 = TIM1->SMCR = 0;
  TIM1->CCMR1 = TIM_OCMODE_PWM2;
  TIM1->CCMR2 = 0;
  TIM1->PSC = TIM1->RCR = 0;
  TIM1->ARR = JOG_TICKS - 1U;
#ifdef FOCD_FIELD_CHECK
  TIM1->CCMR1 = TIM_OCMODE_PWM2 | (TIM_OCMODE_PWM2 << 8);
  TIM1->CCMR2 = TIM_OCMODE_PWM2;
  TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = FIELD_TOP;
#else
  TIM1->CCR1 = JOG_TICKS - JOG_WIDTH;
#endif
  TIM1->EGR = TIM_EGR_UG;
  __HAL_RCC_TIM2_CLK_ENABLE();
  TIM2->CR1 = TIM_CR1_OPM;
  TIM2->PSC = 71;
  TIM2->ARR = JOG_MAX_US - 1U;
#ifdef FOCD_PLAYER
  /* Bound the power stage independently of the host and of note length. */
  if (audio_plan && audio_plan->span_us > 7000U) TIM2->ARR = 45000U - 1U;
#endif
#ifdef FOCD_STEP_CHECK
  if (r == &step_capture) TIM2->ARR = STEP_TIMEOUT_US - 1U;
#endif
  TIM2->EGR = TIM_EGR_UG;
  TIM2->SR = 0;
  HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
  TIM2->DIER = TIM_DIER_UIE;
  TIM2->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
  JogState reason = JOG_DRIVER;
  if (!(TIM1->SR & TIM_SR_UIF) || TIM1->CNT || !(TIM2->CR1 & TIM_CR1_CEN) ||
      (AFIO->MAPR & AFIO_MAPR_TIM1_REMAP) != AFIO_MAPR_TIM1_REMAP_PARTIALREMAP ||
      !BenchSafety_DiagnosticsAllowed(HAL_GetTick()) || TIM2->CNT > 30U) goto stop;
  GPIOA->BRR = DRV_OFF_Pin;
  __DSB();
  while (TIM2->CNT < 500U && (TIM2->CR1 & TIM_CR1_CEN)) {}
  if (!(TIM2->CR1 & TIM_CR1_CEN) || (GPIOA->IDR & (DRV_OFF_Pin | DRV_FAULT_Pin |
      HIGHS | PWM_UL_Pin)) != DRV_FAULT_Pin || (GPIOB->IDR & LOW_B)) goto stop;
  /* Refresh the actual divider reading before every segment, still Hi-Z. */
  for (unsigned n = 0; n < 2; ++n)
  {
    ADC1->SR = 0;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    unsigned budget = 512;
    while (!(ADC1->SR & ADC_SR_EOC) && --budget) {}
    if (!budget) { reason = JOG_ADC; goto stop; }
    r->bus_raw = ADC1->DR;
  }
  if (r->bus_raw + BENCH_BUS_STEP_CODES < sync_report.vbat_raw ||
      r->bus_raw > sync_report.vbat_raw + BENCH_BUS_STEP_CODES)
  { reason = JOG_PRECONDITION; goto stop; }
#ifdef FOCD_PLAYER
  if (!audio_supply(r) || MotorPlayer_Cancelled()) { reason = JOG_PRECONDITION; goto stop; }
#endif
  TIM1->BDTR = TIM_BDTR_BKE;
  TIM1->SR = 0;
  TIM1->CCER = CHANNELS;
  TIM1->BDTR = TIM_BDTR_BKE | TIM_BDTR_MOE;
  MODIFY_REG(GPIOA->CRH, 0xfffU, GPIO_MODE);
  __DSB();
  for (unsigned n = 0; n < 16; ++n) __NOP();
  if (!ready(false)) goto stop;
  reason = sample(NULL, r, 16);
  if (reason != JOG_RUNNING) goto stop;
  r->state = JOG_RUNNING;
  if (power)
  {
    /* All INH are observed low. First connect the common low-side zero
     * vector. A lost nFAULT permission never re-enables DRVOFF here. */
    if (!ready(false)) { reason = JOG_DRIVER; goto stop; }
    GPIOB->BSRR = LOW_B;
    GPIOA->BSRR = PWM_UL_Pin;
    __DSB();
  }
  /* Compare the switching samples against the same low-side zero vector,
   * not only against the high-impedance offset. Never change the trip limits. */
#ifdef FOCD_STEP_CHECK
  step_trace.origin_us = TIM2->CNT;
#endif
  for (unsigned n = 0; n < 16; ++n)
  {
    uint16_t baseline[3];
    if (!ready(power)) { reason = JOG_DRIVER; goto stop; }
#ifdef FOCD_STEP_CHECK
    step_trace.zero_us[n] = (uint16_t)TIM2->CNT;
#endif
    reason = sample(baseline, r, 16U);
    if (reason != JOG_RUNNING) goto stop;
    for (unsigned k = 0; k < 3; ++k) r->baseline_sum[k] += baseline[k];
#ifdef FOCD_STEP_CHECK
    for (unsigned k = 0; k < 3; ++k) step_trace.zero[n][k] = baseline[k];
#endif
  }
  r->start_us = TIM2->CNT;
  if (r->start_us >= 1000U) { reason = JOG_TIMING; goto stop; }
#ifdef FOCD_FIELD_CHECK
  reason = measure_response(r, power);
#else
  for (unsigned i = 0; i < JOG_FRAMES; ++i)
  {
    uint32_t due = r->start_us + i * JOG_PERIOD_US;
    while (TIM2->CNT < due && (TIM2->CR1 & TIM_CR1_CEN) && (GPIOA->IDR & DRV_FAULT_Pin)) {}
    if (!ready(power)) { reason = JOG_DRIVER; goto stop; }
    if (TIM2->CNT > due + 6U) { reason = JOG_TIMING; goto stop; }
    TIM1->SR = ~TIM_SR_UIF & 0xffffU;
    TIM1->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
    unsigned wait = 512;
    /* Read the actual PA8 input buffer throughout the pulse. The IDR
     * verifies the MCU pad only, not the driver input or phase voltage. */
    uint32_t observed = 0;
    while ((TIM1->CR1 & TIM_CR1_CEN) && --wait) observed |= GPIOA->IDR;
    if (observed & PWM_UH_Pin) ++r->pin_seen;
    r->pin_fault |= observed & (DRV_OFF_Pin | PWM_VH_Pin | PWM_WH_Pin |
                                 (power ? 0U : PWM_UL_Pin));
    r->count = i + 1U;
    if (r->pin_fault) { reason = JOG_GPIO; goto stop; }
    if (!wait || !(TIM1->SR & TIM_SR_UIF) || !ready(power))
    { reason = JOG_TIMING; goto stop; }
    uint32_t sample_at = TIM2->CNT + JOG_SETTLE_US;
    while (TIM2->CNT < sample_at && (TIM2->CR1 & TIM_CR1_CEN)) {}
    if (!ready(power)) { reason = JOG_DRIVER; goto stop; }
    reason = sample(r->samples[i], r, power ? JOG_RAW_LIMIT : 16U);
    if (reason != JOG_RUNNING) goto stop;
  }
  /* A missing PA8 sample may also be due to interrupt latency. */
  reason = r->pin_seen >= JOG_FRAMES - 2U ? JOG_DONE : JOG_RESPONSE;
#endif
stop:
  GPIOA->BSRR = DRV_OFF_Pin;
  r->last_cen = TIM1->CR1;
  r->last_bdtr = TIM1->BDTR;
  r->last_sr = TIM1->SR;
  r->stop_us = TIM2->CNT;
  Drive_ForceOff();
  TIM2->DIER = TIM2->CR1 = TIM2->SR = 0;
  HAL_NVIC_DisableIRQ(TIM2_IRQn);
  HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
  __HAL_RCC_TIM2_CLK_DISABLE();
  MODIFY_REG(GPIOA->CRH, 0xfffU, 0x222U);
  GPIOA->BRR = HIGHS;
  TIM1->CCER = 0;
  TIM1->BDTR = TIM_BDTR_BKP;
  AFIO->MAPR = map;
  TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CMS_0;
  TIM1->CCMR1 = 0x6868;
  TIM1->CCMR2 = 0x68;
  TIM1->ARR = 1800;
  TIM1->RCR = 1;
  TIM1->CCR4 = 1650;
  TIM1->EGR = TIM_EGR_UG;
  ADC1->CR2 = 0;
  ADC1->SR = 0;
  ADC1->CR1 = old1;
  ADC1->SQR3 = old3;
  ADC1->CR2 = old2;
  TIM1->SR = 0;
  HAL_Delay(2);
  r->off_pa = GPIOA->IDR;
  r->off_pb = GPIOB->IDR;
  r->off_cr1 = TIM1->CR1;
  r->off_ccer = TIM1->CCER;
  r->off_bdtr = TIM1->BDTR;
  if (!safe_idle() || sync_report.state != SYNC_PASS) reason = JOG_GPIO;
  r->final_spi = MiniSpi_SyncRead(regs);
  for (unsigned k = 0; k < 9; ++k)
  {
    r->status[k] = regs[k];
    if (r->final_spi || regs[k] != sync_report.final[k]) reason = JOG_DRIVER;
  }
  r->state = reason;
}

#ifdef FOCD_PLAYER
static bool audio_run(const SongWindow *w, unsigned axis, bool power, PlayerResult *out)
{
  if (!MotorSong_Check(w, axis) || !out || MotorPlayer_Cancelled()) return false;
  audio_plan = w;
  audio_result = out;
  audio_axis = axis;
  player_hw = (JogReport){0};
  burst(&player_hw, power);
  audio_plan = NULL;
  audio_result = NULL;
  out->status = player_hw.state;
  out->pulses = player_hw.count;
  out->peak = player_hw.peak;
  out->bus_raw = player_hw.bus_raw;
  out->duration_us = player_hw.stop_us - player_hw.start_us;
  return player_hw.state == JOG_DONE && safe_idle();
}
#endif

void BenchJog_Poll(void)
{
#ifdef FOCD_PLAYER
  MotorPlayer_Poll(HAL_GetTick(), safe_idle(), audio_run);
#elif defined(FOCD_STEP_CHECK)
  volatile StepReport *s = &step_report;
  if (jog_preview.state == JOG_IDLE && jog_preview.request == 0x53545031U)
  {
    jog_preview.request = jog_once.request = s->request = 0;
    burst(&jog_preview, false);
    preview_ms = HAL_GetTick();
    return;
  }
  if (jog_once.state == JOG_IDLE && jog_once.request == 0x53545032U)
  {
    jog_once.request = s->request = 0;
    if (jog_preview.state != JOG_DONE || HAL_GetTick() - preview_ms > 60000U)
    { jog_once.state = JOG_PRECONDITION; return; }
    burst(&jog_once, true);
    checked_ms = HAL_GetTick();
    return;
  }
  if (s->state == JOG_IDLE && s->request == STEP_REQUEST)
  {
    s->request = 0;
    if (jog_once.state != JOG_DONE || HAL_GetTick() - checked_ms > 90000U ||
        !safe_idle() || s->count) { s->state = JOG_PRECONDITION; return; }
    s->start_ms = HAL_GetTick();
    s->state = JOG_RUNNING;
  }
  if (s->state != JOG_RUNNING) return;
  unsigned i = s->count;
  uint32_t elapsed = HAL_GetTick() - s->start_ms;
  if (i >= STEP_WINDOWS) { s->state = JOG_TIMING; return; }
  if (elapsed < i * STEP_SPACING_MS) return;
  if (elapsed > i * STEP_SPACING_MS + 2 || !safe_idle())
  { s->state = JOG_TIMING; return; }
  s->at_ms[i] = elapsed;
  step_capture = (JogReport){0};
  burst(&step_capture, true);
  s->windows[i].state = step_capture.state;
  s->end_ms = HAL_GetTick();
  if (step_capture.state != JOG_DONE) { s->state = step_capture.state; return; }
  s->count = i + 1U;
  if (s->count == STEP_WINDOWS) s->state = JOG_DONE;
#elif defined(FOCD_FIELD_CHECK)
  if (jog_preview.state == JOG_IDLE && jog_preview.request == 0x46505231U)
  {
    jog_preview.request = jog_once.request = 0;
    burst(&jog_preview, false);
    preview_ms = HAL_GetTick();
    return;
  }
  if (jog_once.state != JOG_IDLE || jog_once.request != 0x464C4431U) return;
  jog_once.request = 0;
  if (jog_preview.state != JOG_DONE || HAL_GetTick() - preview_ms > 60000U)
  { jog_once.state = JOG_PRECONDITION; return; }
  burst(&jog_once, true);
#else
  /* Separate fresh requests. A failed preview or a reboot always disarms. */
  if (jog_preview.state == JOG_IDLE && jog_preview.request == 0x485A3031U)
  {
    jog_preview.request = jog_once.request = jog_series.request = 0;
    burst(&jog_preview, false);
    preview_ms = HAL_GetTick();
    return;
  }
  if (jog_once.state != JOG_IDLE) return;
  volatile JogSeries *s = &jog_series;
  if (s->state == JOG_IDLE)
  {
    bool one = jog_once.request == 0x4A4F4731U;
    bool series = s->request == 0x53525331U;
    if (!one && !series) return;
    jog_once.request = s->request = 0;
    if (one == series || jog_preview.state != JOG_DONE || HAL_GetTick() - preview_ms > 60000U)
    { s->state = JOG_PRECONDITION; return; }
    if (one) { burst(&jog_once, true); return; }
    s->start_ms = HAL_GetTick();
    s->state = JOG_RUNNING;
  }
  if (s->state != JOG_RUNNING) return;
  uint32_t elapsed = HAL_GetTick() - s->start_ms;
  JogState due = BenchJog_Due(elapsed, s->count);
  if (due == JOG_IDLE) return;
  if (due != JOG_RUNNING || !safe_idle())
  { s->state = due == JOG_RUNNING ? JOG_GPIO : due; return; }
  unsigned i = s->count;
  s->at_ms[i] = elapsed;
  burst(&jog_segments[i], true);
  s->end_ms = HAL_GetTick();
  if (jog_segments[i].state != JOG_DONE)
  { s->state = jog_segments[i].state; return; }
  s->count = i + 1U;
  if (s->count == JOG_SEGMENTS) s->state = JOG_DONE;
#endif
}
