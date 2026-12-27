#include "pulse_check.h"
#include "bench_safety.h"

/* Inhibited timing experiment only. No code path drives an IN pin high,
 * releases DRVOFF, enables CCER/MOE, or clears a real driver fault. */
volatile PulseReport pulse_report;
static StatorPulse source;
static uint32_t initial_map, start_ms;
#define PHASE_A (PWM_UL_Pin | PWM_UH_Pin | PWM_VH_Pin | PWM_WH_Pin)
#define PHASE_B (PWM_VL_Pin | PWM_WL_Pin)

static bool isolated(void)
{
  return (GPIOA->IDR & (DRV_OFF_Pin | PHASE_A)) == DRV_OFF_Pin &&
         (GPIOA->ODR & (DRV_OFF_Pin | PHASE_A)) == DRV_OFF_Pin &&
         !((GPIOB->IDR | GPIOB->ODR) & PHASE_B) && (GPIOA->CRH & 0xfffU) == 0x222U &&
         (GPIOA->CRL & 0xfff00000U) == 0x24200000U && (GPIOB->CRL & 0xffU) == 0x22U &&
         !TIM1->CCER && !(TIM1->BDTR & (TIM_BDTR_MOE | TIM_BDTR_AOE)) && !TIM1->DIER;
}

static void end_run(PulseState state)
{
  Drive_ForceOff();
  TIM3->CR1 = TIM2->CR1 = 0;
  TIM2->SMCR = 0;
  __HAL_RCC_TIM3_CLK_DISABLE();
  __HAL_RCC_TIM2_CLK_DISABLE();
  /* Never restore a live timer snapshot. Return to CubeMX idle settings,
   * leaving the bridge disconnected from the timer at the GPIO mux. */
  TIM1->CCER = 0;
  TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CMS_0;
  TIM1->CR2 = 0;
  TIM1->BDTR = TIM_BDTR_BKP;
  TIM1->CCMR1 = 0x6868U;
  TIM1->CCMR2 = 0x68U;
  TIM1->ARR = MINI_FOC_ARR;
  TIM1->RCR = 1;
  TIM1->CCR4 = MINI_FOC_CC4;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->SR = 0;
  AFIO->MAPR = initial_map;
  pulse_report.elapsed_ms = HAL_GetTick() - start_ms;
  pulse_report.pa_after = GPIOA->IDR;
  pulse_report.cr1_after = TIM1->CR1;
  pulse_report.bdtr_after = TIM1->BDTR;
  pulse_report.ccer_after = TIM1->CCER;
  if (!isolated() || (TIM1->CR1 & TIM_CR1_CEN) || TIM1->CCR1 || TIM1->CCR2 || TIM1->CCR3)
    state = PULSE_ISOLATION;
  pulse_report.state = state;
}

static void begin_run(void)
{
  Drive_ForceOff();
  GPIOA->BRR = PHASE_A;
  MODIFY_REG(GPIOA->CRH, 0xfffU, 0x222U);
  __DSB();
  pulse_report.first_pa = GPIOA->IDR;
  pulse_report.debug_cr = DBGMCU->CR;
  pulse_report.apb1 = HAL_RCC_GetPCLK1Freq();
  pulse_report.apb2 = HAL_RCC_GetPCLK2Freq();
  pulse_report.flags = (!isolated() ? 1U : 0U) |
      ((SystemCoreClock != 72000000U || pulse_report.apb1 != 36000000U ||
        pulse_report.apb2 != 72000000U) ? 2U : 0U) |
      ((!__HAL_RCC_AFIO_IS_CLK_ENABLED() || __HAL_RCC_TIM2_IS_CLK_ENABLED() ||
        __HAL_RCC_TIM3_IS_CLK_ENABLED()) ? 4U : 0U) |
      ((pulse_report.debug_cr & (DBGMCU_CR_DBG_TIM1_STOP | DBGMCU_CR_DBG_IWDG_STOP)) ? 8U : 0U) |
      ((StatorPulse_Init(&source) != PULSE_BUSY) ? 16U : 0U);
  if (pulse_report.flags)
  { pulse_report.state = PULSE_CONFIG; return; }
  /* F1 SWJ_CFG reads are undefined. Explicitly keep SWD and disable JTAG. */
  initial_map = (AFIO->MAPR & ~AFIO_MAPR_SWJ_CFG) | AFIO_MAPR_SWJ_CFG_JTAGDISABLE;
  AFIO->MAPR = (initial_map & ~AFIO_MAPR_TIM1_REMAP) | AFIO_MAPR_TIM1_REMAP_PARTIALREMAP;
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();
  start_ms = HAL_GetTick();
  pulse_report.mapr = AFIO->MAPR;
  pulse_report.pa_before = GPIOA->IDR;
  /* Check low-active BKIN with the already low nFAULT at DRVOFF=1.
   * The output stage stays masked also during this routing test. */
  TIM1->BDTR = 0;
  TIM1->SR = 0;
  pulse_report.sr_before = TIM1->SR;
  TIM1->BDTR = TIM_BDTR_BKE;
  unsigned wait = 256;
  while (!(TIM1->SR & TIM_SR_BIF) && --wait) {}
  pulse_report.sr_break = TIM1->SR;
  TIM1->BDTR = 0;
  /* PA6 remains physically low. Allow the internal break path to deassert
   * after disabling BKE before acknowledging this routing test's flag. */
  __DSB();
  for (unsigned n = 0; n < 72; ++n) __NOP();
  TIM1->SR = 0;
  __DSB();
  pulse_report.sr_release = TIM1->SR;
  if ((pulse_report.mapr & AFIO_MAPR_TIM1_REMAP) != AFIO_MAPR_TIM1_REMAP_PARTIALREMAP ||
      (pulse_report.pa_before & DRV_FAULT_Pin) || (pulse_report.sr_before & TIM_SR_BIF) ||
      !wait || (pulse_report.sr_release & TIM_SR_BIF))
  { end_run(PULSE_BREAK); return; }

  /* Up-count PWM2, direct (unbuffered) compares. At CNT=0 all references
   * are inactive. A single overflow returns to the same state, CEN=0. */
  TIM1->CR1 = TIM_CR1_OPM;
  TIM1->CR2 = 0;
  TIM1->SMCR = 0;
  TIM1->CCMR1 = TIM_OCMODE_PWM2 | (TIM_OCMODE_PWM2 << 8);
  TIM1->CCMR2 = TIM_OCMODE_PWM2;
  TIM1->PSC = TIM1->RCR = 0;
  TIM1->ARR = STATOR_OPM - 1U;
  TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = STATOR_OPM;
  TIM1->EGR = TIM_EGR_UG;
  wait = 256;
  while (!(TIM1->SR & TIM_SR_UIF) && --wait) {}
  TIM1->SR = 0;
  if (!wait || !isolated()) { end_run(PULSE_CONFIG); return; }
  /* TIM2 ITR0 = TIM1 TRGO. Count only while selected OCxREF is high. */
  TIM2->CR1 = TIM3->CR1 = 0;
  TIM2->CCER = TIM3->CCER = 0;
  TIM2->DIER = TIM3->DIER = 0;
  TIM2->PSC = TIM3->PSC = 0;
  TIM2->ARR = 65535;
  TIM3->ARR = STATOR_SLOT - 1U;
  TIM2->EGR = TIM3->EGR = TIM_EGR_UG;
  TIM2->SMCR = TIM_SLAVEMODE_GATED | TIM_TS_ITR0;
  TIM2->CR1 = TIM_CR1_CEN;
  pulse_report.digest = 2166136261U;
  pulse_report.state = PULSE_BUSY;
  TIM3->SR = 0;
  TIM3->CR1 = TIM_CR1_CEN;
}

void PulseCheck_Poll(void)
{
  if (pulse_report.state == PULSE_IDLE)
  {
    /* ES096 §2.2.2: DBGMCU may be inaccessible without an active debug port.
     * Keep the freeze check, run only after an explicit, inspected SWD request. */
    if (pulse_report.request != 0x504C5345U) return;
    pulse_report.request = 0;
    if (bench_status.feed_count >= 10U && BenchSafety_DiagnosticsAllowed(HAL_GetTick())) begin_run();
    else pulse_report.state = PULSE_ISOLATION;
    return;
  }
  if (pulse_report.state != PULSE_BUSY) return;
  if (!BenchSafety_DiagnosticsAllowed(HAL_GetTick()) || !isolated())
  { end_run(PULSE_ISOLATION); return; }
  if (HAL_GetTick() - start_ms > 950U) { end_run(PULSE_TIME); return; }
  if (!(TIM3->SR & TIM_SR_UIF)) return;
  TIM3->SR = 0;
  uint32_t start = TIM3->CNT;
  if (start > pulse_report.max_start) pulse_report.max_start = start;
  uint16_t c[3];
  PulseState state = StatorPulse_Next(&source, c);
  if (state != PULSE_BUSY)
  {
    uint32_t elapsed = HAL_GetTick() - start_ms;
    if (state == PULSE_DONE && (elapsed < 919 || elapsed > 921)) state = PULSE_TIME;
    end_run(state);
    return;
  }
  unsigned k = pulse_report.frames % 3U;
  if (!StatorPulse_Valid(c) || TIM1->CR1 != TIM_CR1_OPM || TIM1->CNT ||
      TIM1->RCR || TIM1->ARR != STATOR_OPM - 1U || TIM1->PSC)
  { end_run(PULSE_CONFIG); return; }
  TIM1->CCR1 = c[0];
  TIM1->CCR2 = c[1];
  TIM1->CCR3 = c[2];
  TIM1->CR2 = TIM_TRGO_OC1REF + k * TIM_CR2_MMS_0;
  TIM1->SR = 0;
  TIM2->CNT = 0;
  pulse_report.pre_sr = TIM1->SR;
  if (!isolated() || TIM3->CNT >= STATOR_SLOT - STATOR_OPM - 300U || (TIM3->SR & TIM_SR_UIF))
  { end_run(PULSE_TIME); return; }
  TIM1->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
  unsigned wait = 512;
  while ((TIM1->CR1 & TIM_CR1_CEN) && --wait) {}
  pulse_report.post_sr = TIM1->SR;
  if (!wait || !(pulse_report.post_sr & TIM_SR_UIF) || TIM1->CNT || !isolated())
  { end_run(PULSE_TIME); return; }
  ++pulse_report.stopped;
  uint32_t got = TIM2->CNT, want = STATOR_OPM - c[k];
  uint32_t err = got > want ? got - want : want - got;
  pulse_report.last_channel = k;
  pulse_report.last_want = want;
  pulse_report.last_got = got;
  pulse_report.expected[k] += want;
  pulse_report.measured[k] += got;
  if (want) ++pulse_report.positive[k];
  else ++pulse_report.zero[k];
  if (got > pulse_report.max_width) pulse_report.max_width = got;
  if (err > pulse_report.max_error) pulse_report.max_error = err;
  if (err > 1U || (!want && got)) { end_run(PULSE_CAPTURE); return; }
  pulse_report.digest = (pulse_report.digest ^ (uint32_t)(c[1] - c[0])) * 16777619U;
  ++pulse_report.frames;
  uint32_t finish = TIM3->CNT;
  if (finish > pulse_report.max_finish) pulse_report.max_finish = finish;
  if (finish < start || (TIM3->SR & TIM_SR_UIF)) end_run(PULSE_TIME);
}
