#include "motion_export.h"
#include "main.h"
#include "mini_foc.h"
#include "motion_pwm.h"

#define MOTION_PHASE_CCER (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E)
#define MOTION_ALL_LOW (PWM_UL_Pin | PWM_VL_Pin | PWM_WL_Pin)
#define MOTION_HIGH_PINS (PWM_UH_Pin | PWM_VH_Pin | PWM_WH_Pin)
#define MOTION_CCR_MAX MINI_FOC_COMPARE_MAX
#define MOTION_CCR_MIN (MINI_FOC_ARR - MOTION_CCR_MAX)
#define MOTION_SAMPLE_MIN 1050U
#define MOTION_SAMPLE_MAX (MINI_FOC_CC4 - MINI_FOC_ADC_TICKS)

#ifndef MOTION_GPIO_SET
#define MOTION_GPIO_SET(port, pins) ((port)->BSRR = (pins))
#define MOTION_GPIO_CLEAR(port, pins) ((port)->BRR = (pins))
#endif
#ifndef MOTION_TIM1_CLEAR_UIF
#define MOTION_TIM1_CLEAR_UIF() (TIM1->SR = (uint32_t)~TIM_SR_UIF)
#endif
#ifndef MOTION_PWM_IRQ_SAVE
#define MOTION_PWM_IRQ_SAVE() (__get_PRIMASK())
#define MOTION_PWM_IRQ_DISABLE() __disable_irq()
#define MOTION_PWM_IRQ_RESTORE(state) do { if ((state) == 0U) __enable_irq(); } while (0)
#endif

static volatile bool commissioned;
static volatile bool fault_latched;
static volatile bool sample_permit;
static bool deadline_set;
static volatile bool preload_committed;
static uint16_t deadline_entry,deadline_budget;
MOTION_SWDEXPORT volatile uint32_t motion_pwm_sample_fault;
MOTION_SWDEXPORT volatile uint32_t motion_pwm_callback_fault;

static bool fault_input_ok(void)
{
  return (GPIOA->IDR & DRV_FAULT_Pin) != 0U && (TIM1->SR & TIM_SR_BIF) == 0U;
}

static bool gpio_structure_ok(void)
{
  /* PA5 DRV_OFF, PA6 BKIN, PA7 INL-U; PA8..10 are TIM1 CH1..3. */
  return __HAL_RCC_GPIOA_IS_CLK_ENABLED() && __HAL_RCC_GPIOB_IS_CLK_ENABLED() &&
         __HAL_RCC_AFIO_IS_CLK_ENABLED() &&
         (GPIOA->CRL & 0xfff00000U) == 0x24200000U &&
         (GPIOA->CRH & 0x00000fffU) == 0x00000bbbU &&
         (GPIOB->CRL & 0x000000ffU) == 0x00000022U &&
         (AFIO->MAPR & AFIO_MAPR_TIM1_REMAP) == AFIO_MAPR_TIM1_REMAP_PARTIALREMAP;
}

static MOTION_OUTLINE bool timer_structure_ok(void)
{
  const uint32_t mode1 = TIM_CCMR1_OC1M | TIM_CCMR1_OC1PE | TIM_CCMR1_CC1S |
                         TIM_CCMR1_OC2M | TIM_CCMR1_OC2PE | TIM_CCMR1_CC2S;
  const uint32_t mode2 = TIM_CCMR2_OC3M | TIM_CCMR2_OC3PE | TIM_CCMR2_CC4S |
                         TIM_CCMR2_OC4M | TIM_CCMR2_CC3S;
  const uint32_t expected1 = TIM_OCMODE_PWM1 | TIM_CCMR1_OC1PE |
                             (TIM_OCMODE_PWM1 << 8) | TIM_CCMR1_OC2PE;
  const uint32_t expected2 = TIM_OCMODE_PWM1 | TIM_CCMR2_OC3PE |
                             (TIM_OCMODE_PWM1 << 8);
  const uint32_t cr1_mode = TIM_CR1_CMS | TIM_CR1_CEN | TIM_CR1_ARPE | TIM_CR1_OPM | TIM_CR1_UDIS;
  const uint32_t expected_cr1 = TIM_CR1_CMS_0 | TIM_CR1_CEN | TIM_CR1_ARPE;
  return __HAL_RCC_TIM1_IS_CLK_ENABLED() &&
         (TIM1->CR1 & cr1_mode) == expected_cr1 && TIM1->PSC == 0U &&
         TIM1->ARR == MINI_FOC_ARR && TIM1->RCR == 1U && TIM1->SMCR == 0U &&
         (TIM1->CCMR1 & mode1) == expected1 &&
         (TIM1->CCMR2 & mode2) == expected2 &&
         (TIM1->CR2 & (TIM_CR2_MMS | TIM_CR2_CCPC | TIM_CR2_CCUS)) == TIM_TRGO_OC4REF &&
         TIM1->CCR4 == MINI_FOC_CC4 &&
         (TIM1->BDTR & (TIM_BDTR_BKE | TIM_BDTR_BKP | TIM_BDTR_AOE)) == TIM_BDTR_BKE;
}

static bool pins_safe_active(void)
{
  const uint32_t ao=GPIOA->ODR,ai=GPIOA->IDR,bo=GPIOB->ODR,bi=GPIOB->IDR;
  const uint32_t low=PWM_VL_Pin | PWM_WL_Pin;
  return (ao & (DRV_OFF_Pin | PWM_UL_Pin)) == PWM_UL_Pin &&
         (ai & (DRV_OFF_Pin | PWM_UL_Pin | DRV_FAULT_Pin)) ==
           (PWM_UL_Pin | DRV_FAULT_Pin) &&
         (bo & low) == low && (bi & low) == low;
}

#ifdef FOCD_SERVO_PAIRED_ADC
MOTION_OUTLINE
#endif
static void pwm_off(void)
{
  sample_permit = false;
  deadline_set = false;
  preload_committed = false;
  if (__HAL_RCC_GPIOA_IS_CLK_ENABLED())
  {
    MOTION_GPIO_SET(GPIOA, DRV_OFF_Pin);
    MOTION_GPIO_CLEAR(GPIOA, PWM_UL_Pin);
  }
  if (__HAL_RCC_GPIOB_IS_CLK_ENABLED()) MOTION_GPIO_CLEAR(GPIOB, PWM_VL_Pin | PWM_WL_Pin);
  if (__HAL_RCC_TIM1_IS_CLK_ENABLED())
  {
    CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    TIM1->CCER = 0U;
    TIM1->CCR1 = 0U;
    TIM1->CCR2 = 0U;
    TIM1->CCR3 = 0U;
  }
}

void MotionPwm_Fault(void)
{
  fault_latched = true;
  pwm_off();
}

bool MotionPwm_FaultLatched(void)
{
  /* An EXTI can arrive after the detail word is published but before the
   * generic latch/store in MotionPwm_Fault(). That detail already owns first. */
  return fault_latched || motion_pwm_callback_fault!=0U || motion_pwm_sample_fault!=0U;
}

#ifdef FOCD_MOTION_SERVO
MOTION_OUTLINE
#endif
static void reject_callback(uint32_t reason)
{
  /* Publish the first callback cause before DRV_OFF can assert nFAULT and
   * preempt this callback through EXTI. Preserve the incoming PRIMASK. */
  uint32_t primask=MOTION_PWM_IRQ_SAVE();
  MOTION_PWM_IRQ_DISABLE();
  if(!motion_pwm_callback_fault)
    motion_pwm_callback_fault=(reason<<16)|(uint16_t)((uint16_t)TIM3->CNT-deadline_entry);
  MOTION_PWM_IRQ_RESTORE(primask);
  MotionPwm_Fault();
}

#ifdef FOCD_MOTION_SERVO
static inline __attribute__((always_inline)) bool trip_if_fault(void)
#else
static bool trip_if_fault(void)
#endif
{
  if (fault_latched || !fault_input_ok())
  {
    reject_callback(8U);
    return true;
  }
  return false;
}

#ifdef FOCD_SERVO_PAIRED_ADC
static inline __attribute__((always_inline)) bool active_levels_ok(void)
#else
#ifdef FOCD_MOTION_SERVO
MOTION_FASTCODE
#endif
static bool active_levels_ok(void)
#endif
{
#ifdef FOCD_MOTION_SERVO
  /* One volatile read per compare. The IRQ owns writes and all live
   * fault, enable and preload checks still run before the next commit. */
  if(!pins_safe_active())return false;
  const uint32_t u=TIM1->CCR1,v=TIM1->CCR2,w=TIM1->CCR3;
  return u>=MOTION_CCR_MIN && u<=MOTION_CCR_MAX &&
         v>=MOTION_CCR_MIN && v<=MOTION_CCR_MAX &&
         w>=MOTION_CCR_MIN && w<=MOTION_CCR_MAX &&
#else
  return pins_safe_active() &&
         TIM1->CCR1 >= MOTION_CCR_MIN && TIM1->CCR1 <= MOTION_CCR_MAX &&
         TIM1->CCR2 >= MOTION_CCR_MIN && TIM1->CCR2 <= MOTION_CCR_MAX &&
         TIM1->CCR3 >= MOTION_CCR_MIN && TIM1->CCR3 <= MOTION_CCR_MAX &&
#endif
         TIM1->CCER == MOTION_PHASE_CCER &&
         (TIM1->BDTR & (TIM_BDTR_MOE | TIM_BDTR_BKE)) ==
           (TIM_BDTR_MOE | TIM_BDTR_BKE);
}

static bool highz_levels_ok(void)
{
  return
         (GPIOA->ODR & DRV_OFF_Pin) == 0U && (GPIOA->IDR & DRV_OFF_Pin) == 0U &&
         (GPIOA->IDR & DRV_FAULT_Pin) != 0U &&
         (GPIOA->ODR & PWM_UL_Pin) == 0U && (GPIOA->IDR & PWM_UL_Pin) == 0U &&
         (GPIOB->ODR & (PWM_VL_Pin | PWM_WL_Pin)) == 0U &&
         (GPIOB->IDR & (PWM_VL_Pin | PWM_WL_Pin)) == 0U &&
         TIM1->CCER == 0U && (TIM1->BDTR & TIM_BDTR_MOE) == 0U &&
         TIM1->CCR1 == 0U && TIM1->CCR2 == 0U && TIM1->CCR3 == 0U;
}

#ifdef FOCD_SERVO_PAIRED_ADC
__attribute__((optimize("Os")))
#endif
static MOTION_FASTCODE bool pwm_arm(void)
{
  if (!commissioned || fault_latched)
  {
    pwm_off();
    return false;
  }
  if (!sample_permit || (TIM1->SR & TIM_SR_UIF) != 0U ||
      !timer_structure_ok() || !gpio_structure_ok() ||
      (GPIOA->ODR & DRV_OFF_Pin) != 0U || (GPIOA->IDR & DRV_OFF_Pin) != 0U ||
      (GPIOA->IDR & DRV_FAULT_Pin) == 0U ||
      (GPIOA->ODR & PWM_UL_Pin) != 0U || (GPIOA->IDR & PWM_UL_Pin) != 0U ||
      (GPIOB->ODR & (PWM_VL_Pin | PWM_WL_Pin)) != 0U ||
      (GPIOB->IDR & (PWM_VL_Pin | PWM_WL_Pin)) != 0U ||
      TIM1->CCER != 0U || (TIM1->BDTR & TIM_BDTR_MOE) != 0U ||
      (TIM1->BDTR & TIM_BDTR_BKE) == 0U)
  {
    reject_callback(2U);
    return false;
  }

  /* Neutral values are preloaded while all outputs remain inhibited. No UG,
   * counter reset or direction change is allowed in this callback. */
  if(!deadline_set || !__HAL_RCC_TIM3_IS_CLK_ENABLED() ||
      (uint16_t)((uint16_t)TIM3->CNT-deadline_entry)>deadline_budget ||
      (TIM1->SR&TIM_SR_UIF))
  {reject_callback(7U);return false;}
  TIM1->CCR1 = 900U;
  TIM1->CCR2 = 900U;
  TIM1->CCR3 = 900U;
  if(TIM1->SR&TIM_SR_UIF){reject_callback(6U);return false;}
  if (trip_if_fault()) return false;

  TIM1->CCER = MOTION_PHASE_CCER;
  if (trip_if_fault()) return false;
  SET_BIT(TIM1->BDTR, TIM_BDTR_MOE);
  if (trip_if_fault()) return false;

  MOTION_GPIO_SET(GPIOA, PWM_UL_Pin);
  if (trip_if_fault()) return false;
  MOTION_GPIO_SET(GPIOB, PWM_VL_Pin);
  if (trip_if_fault()) return false;
  MOTION_GPIO_SET(GPIOB, PWM_WL_Pin);
  if (trip_if_fault()) return false;
  if(!active_levels_ok())
  {
    reject_callback(3U);
    return false;
  }
  preload_committed=true;
  return true;
}

#ifdef FOCD_SERVO_PAIRED_ADC
static inline __attribute__((always_inline)) bool pwm_ready(void)
#else
static MOTION_FASTCODE bool pwm_ready(void)
#endif
{
  if(!commissioned)
  {
    pwm_off();
    return false;
  }
  if (trip_if_fault()) return false;
  /* Full static configuration is checked at arm and by main supervision.
   * This intermediate gate
   * checks live enable/fault levels; apply also enforces the frame deadline. */
  if (!pins_safe_active() || TIM1->CCER!=MOTION_PHASE_CCER ||
      (TIM1->BDTR&(TIM_BDTR_MOE|TIM_BDTR_BKE|TIM_BDTR_BKP|TIM_BDTR_AOE))!=
        (TIM_BDTR_MOE|TIM_BDTR_BKE))
  {
    reject_callback(3U);
    return false;
  }
  return true;
}

static MOTION_FASTCODE bool pwm_apply(const uint16_t compare[3])
{
  if (compare == NULL || !sample_permit || !deadline_set || !pwm_ready() ||
      /* The sample permit certifies dynamic sample/output admission. Board
       * ownership, arm and main supervise static mux/timer configuration.
       * Recheck live clock/enable/deadline state before stores. */
      TIM1->ARR!=MINI_FOC_ARR || TIM1->PSC!=0U ||
      (TIM1->CR1&(TIM_CR1_CEN|TIM_CR1_CMS|TIM_CR1_ARPE|TIM_CR1_OPM|TIM_CR1_UDIS))!=
        (TIM_CR1_CEN|TIM_CR1_CMS_0|TIM_CR1_ARPE) ||
      (TIM1->SR & TIM_SR_UIF) != 0U ||
      compare[0] < MOTION_CCR_MIN || compare[0] > MOTION_CCR_MAX ||
      compare[1] < MOTION_CCR_MIN || compare[1] > MOTION_CCR_MAX ||
      compare[2] < MOTION_CCR_MIN || compare[2] > MOTION_CCR_MAX)
  {
    reject_callback(4U);
    return false;
  }
  /* The structure validation above also consumes CPU cycles. Check the
   * independent clock last, leaving the cadence budget's hardware margin. */
  if(!__HAL_RCC_TIM3_IS_CLK_ENABLED() ||
     (uint16_t)((uint16_t)TIM3->CNT-deadline_entry)>deadline_budget ||
     (TIM1->SR & TIM_SR_UIF))
  {
    reject_callback(5U);
    return false;
  }
  sample_permit = false;
  deadline_set = false;
  TIM1->CCR1 = compare[0];
  TIM1->CCR2 = compare[1];
  TIM1->CCR3 = compare[2];
  if ((TIM1->SR & TIM_SR_UIF) != 0U)
  {
    reject_callback(6U);
    return false;
  }
  if (trip_if_fault()) return false;
  preload_committed=true;
  return true;
}

#if defined(FOCD_MOTION_CONTROL_DIVIDER) && FOCD_MOTION_CONTROL_DIVIDER == 2
static MOTION_FASTCODE bool pwm_quiesce(void)
#else
static bool pwm_quiesce(void)
#endif
{
  /* TI SLVSH07 table 8-4: INL=0 selects Hi-Z in verified 3x PWM mode.
   * Keep DRV_OFF low so ADC and nFAULT remain valid while the shaft coasts. */
  if(!commissioned || trip_if_fault()
#if !defined(FOCD_MOTION_CONTROL_DIVIDER) || FOCD_MOTION_CONTROL_DIVIDER != 2
     || !timer_structure_ok() || !gpio_structure_ok()
#endif
     )
  {
    MotionPwm_Fault();
    return false;
  }
  /* Interleaved control already verifies static mux/timer configuration at
   * arm and in main supervision. Quiesce prioritizes gate-off writes, with
   * the complete physical Hi-Z readback still authoritative below. */
  MOTION_GPIO_CLEAR(GPIOA, PWM_UL_Pin);
  MOTION_GPIO_CLEAR(GPIOB, PWM_VL_Pin | PWM_WL_Pin);
  CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
  TIM1->CCER = 0U;
  TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = 0U;
  sample_permit=false;
  deadline_set=false;
  preload_committed=false;
  if(trip_if_fault() || !highz_levels_ok())
  {
    MotionPwm_Fault();
    return false;
  }
  return true;
}

static const MotionActuator callbacks = {
  .arm = pwm_arm,
  .ready = pwm_ready,
  .apply = pwm_apply,
  .off = pwm_off,
  .quiesce = pwm_quiesce
};

const MotionActuator *MotionPwm_Bind(bool is_commissioned)
{
  commissioned = is_commissioned;
  sample_permit = false;
  deadline_set=false;preload_committed=false;
  if(!commissioned)pwm_off();
  return &callbacks;
}

bool MotionPwm_ConfigurationValid(void)
{
  return timer_structure_ok() && gpio_structure_ok();
}

bool MotionPwm_SampleBegin(void)
{
  const uint16_t entry=(uint16_t)TIM3->CNT;
  const uint16_t count=(uint16_t)TIM1->CNT;
  const bool down=(TIM1->CR1&TIM_CR1_DIR)!=0U;
  const bool update=(TIM1->SR&TIM_SR_UIF)!=0U;
  return MotionPwm_SampleBeginAt(entry,count,down,update);
}

MOTION_FASTCODE bool MotionPwm_SampleBeginAt(uint16_t entry,uint16_t count,bool down,bool update)
{
  deadline_set=false;
  preload_committed=false;
  if(!down || !update || count<MOTION_SAMPLE_MIN || count>MOTION_SAMPLE_MAX)
  {
    motion_pwm_sample_fault=0x01000000U|count;
    MotionPwm_Fault();return false;
  }
  if (trip_if_fault() ||
      /* CCER selects the expected state. Active frames need no speculative
       * Hi-Z GPIO reads; both branches still validate their complete levels. */
      !(TIM1->CCER == 0U ? highz_levels_ok() : active_levels_ok()))
  {
    motion_pwm_sample_fault=0x02000000U|((TIM1->SR&255U)<<16)|(TIM1->CNT&65535U);
    MotionPwm_Fault();
    return false;
  }
  uint32_t budget=(uint32_t)count+MINI_FOC_ARR-100U;
  if(budget>MINI_FOC_PRELOAD_MAX_CYCLES)budget=MINI_FOC_PRELOAD_MAX_CYCLES;
  if (!__HAL_RCC_TIM3_IS_CLK_ENABLED() || (TIM1->SR&TIM_SR_UIF)==0U ||
      (uint16_t)((uint16_t)TIM3->CNT-entry)>budget)
  {
    motion_pwm_sample_fault=0x03000000U|((TIM1->SR&255U)<<16)|(TIM1->CNT&65535U);
    MotionPwm_Fault();
    return false;
  }
  /* Clear this frame's crest update. apply() rejects a later UIF, which means
   * the control calculation missed its preload deadline. */
  MOTION_TIM1_CLEAR_UIF();
  sample_permit = true;
  return true;
}

MOTION_FASTCODE bool MotionPwm_SetDeadline(uint16_t entry,uint16_t budget)
{
  if(!sample_permit || deadline_set || budget<500U || budget>MINI_FOC_PRELOAD_MAX_CYCLES || fault_latched)
  {
    MotionPwm_Fault();
    return false;
  }
  deadline_entry=entry;deadline_budget=budget;deadline_set=true;
  return true;
}

bool MotionPwm_FrameComplete(void)
{
  if(!commissioned || fault_latched || !fault_input_ok())return false;
  return preload_committed || highz_levels_ok();
}
