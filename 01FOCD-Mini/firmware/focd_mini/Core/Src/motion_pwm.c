#include "main.h"
#include "mini_foc.h"
#include "motion_pwm.h"

#define MOTION_PHASE_CCER (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E)
#define MOTION_ALL_LOW (PWM_UL_Pin | PWM_VL_Pin | PWM_WL_Pin)
#define MOTION_HIGH_PINS (PWM_UH_Pin | PWM_VH_Pin | PWM_WH_Pin)
#define MOTION_CCR_MIN 600U
#define MOTION_CCR_MAX 1200U
#define MOTION_SAMPLE_MIN 1050U
#define MOTION_SAMPLE_MAX (MINI_FOC_CC4 - MINI_FOC_ADC_TICKS)

#ifndef MOTION_GPIO_SET
#define MOTION_GPIO_SET(port, pins) ((port)->BSRR = (pins))
#define MOTION_GPIO_CLEAR(port, pins) ((port)->BRR = (pins))
#endif
#ifndef MOTION_TIM1_CLEAR_UIF
#define MOTION_TIM1_CLEAR_UIF() (TIM1->SR = (uint32_t)~TIM_SR_UIF)
#endif

static volatile bool commissioned;
static volatile bool fault_latched;
static volatile bool sample_permit;
static bool deadline_set;
static uint16_t deadline_entry,deadline_budget;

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

static bool timer_structure_ok(void)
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
  return (GPIOA->ODR & DRV_OFF_Pin) == 0U &&
         (GPIOA->IDR & DRV_OFF_Pin) == 0U &&
         (GPIOA->IDR & DRV_FAULT_Pin) != 0U &&
         (GPIOA->ODR & PWM_UL_Pin) != 0U && (GPIOA->IDR & PWM_UL_Pin) != 0U &&
         (GPIOB->ODR & (PWM_VL_Pin | PWM_WL_Pin)) == (PWM_VL_Pin | PWM_WL_Pin) &&
         (GPIOB->IDR & (PWM_VL_Pin | PWM_WL_Pin)) == (PWM_VL_Pin | PWM_WL_Pin);
}

static void pwm_off(void)
{
  sample_permit = false;
  deadline_set = false;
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

static bool trip_if_fault(void)
{
  if (fault_latched || !fault_input_ok())
  {
    MotionPwm_Fault();
    return true;
  }
  return false;
}

static bool active_structure_ok(void)
{
  return timer_structure_ok() && gpio_structure_ok() && pins_safe_active() &&
         TIM1->CCR1 >= MOTION_CCR_MIN && TIM1->CCR1 <= MOTION_CCR_MAX &&
         TIM1->CCR2 >= MOTION_CCR_MIN && TIM1->CCR2 <= MOTION_CCR_MAX &&
         TIM1->CCR3 >= MOTION_CCR_MIN && TIM1->CCR3 <= MOTION_CCR_MAX &&
         TIM1->CCER == MOTION_PHASE_CCER &&
         (TIM1->BDTR & TIM_BDTR_MOE) != 0U &&
         (TIM1->BDTR & (TIM_BDTR_MOE | TIM_BDTR_BKE)) ==
           (TIM_BDTR_MOE | TIM_BDTR_BKE) && fault_input_ok();
}

static bool highz_structure_ok(void)
{
  return timer_structure_ok() && gpio_structure_ok() &&
         (GPIOA->ODR & DRV_OFF_Pin) == 0U && (GPIOA->IDR & DRV_OFF_Pin) == 0U &&
         (GPIOA->IDR & DRV_FAULT_Pin) != 0U &&
         (GPIOA->ODR & PWM_UL_Pin) == 0U && (GPIOA->IDR & PWM_UL_Pin) == 0U &&
         (GPIOB->ODR & (PWM_VL_Pin | PWM_WL_Pin)) == 0U &&
         (GPIOB->IDR & (PWM_VL_Pin | PWM_WL_Pin)) == 0U &&
         TIM1->CCER == 0U && (TIM1->BDTR & TIM_BDTR_MOE) == 0U &&
         TIM1->CCR1 == 0U && TIM1->CCR2 == 0U && TIM1->CCR3 == 0U;
}

static bool pwm_arm(void)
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
    MotionPwm_Fault();
    return false;
  }

  /* Neutral values are preloaded while all outputs remain inhibited. No UG,
   * counter reset or direction change is allowed in this callback. */
  TIM1->CCR1 = 900U;
  TIM1->CCR2 = 900U;
  TIM1->CCR3 = 900U;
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
  if(!active_structure_ok())
  {
    MotionPwm_Fault();
    return false;
  }
  return true;
}

static bool pwm_ready(void)
{
  if(!commissioned)
  {
    pwm_off();
    return false;
  }
  if (trip_if_fault()) return false;
  if (!active_structure_ok())
  {
    MotionPwm_Fault();
    return false;
  }
  return true;
}

static bool pwm_apply(const uint16_t compare[3])
{
  if (compare == NULL || !sample_permit || !deadline_set || !pwm_ready() ||
      (TIM1->SR & TIM_SR_UIF) != 0U ||
      compare[0] < MOTION_CCR_MIN || compare[0] > MOTION_CCR_MAX ||
      compare[1] < MOTION_CCR_MIN || compare[1] > MOTION_CCR_MAX ||
      compare[2] < MOTION_CCR_MIN || compare[2] > MOTION_CCR_MAX)
  {
    MotionPwm_Fault();
    return false;
  }
  /* The structure validation above also consumes CPU cycles. Check the
   * independent clock last, leaving the cadence budget's hardware margin. */
  if(!__HAL_RCC_TIM3_IS_CLK_ENABLED() ||
     (uint16_t)((uint16_t)TIM3->CNT-deadline_entry)>deadline_budget ||
     (TIM1->SR & TIM_SR_UIF))
  {
    MotionPwm_Fault();
    return false;
  }
  sample_permit = false;
  deadline_set = false;
  TIM1->CCR1 = compare[0];
  TIM1->CCR2 = compare[1];
  TIM1->CCR3 = compare[2];
  if ((TIM1->SR & TIM_SR_UIF) != 0U)
  {
    MotionPwm_Fault();
    return false;
  }
  if (trip_if_fault()) return false;
  return true;
}

static bool pwm_quiesce(void)
{
  /* TI SLVSH07 table 8-4: INL=0 selects Hi-Z in verified 3x PWM mode.
   * Keep DRV_OFF low so ADC and nFAULT remain valid while the shaft coasts. */
  if(!commissioned || trip_if_fault() || !timer_structure_ok() || !gpio_structure_ok())
  {
    MotionPwm_Fault();
    return false;
  }
  MOTION_GPIO_CLEAR(GPIOA, PWM_UL_Pin);
  MOTION_GPIO_CLEAR(GPIOB, PWM_VL_Pin | PWM_WL_Pin);
  CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
  TIM1->CCER = 0U;
  TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = 0U;
  sample_permit=false;
  deadline_set=false;
  if(trip_if_fault() || !highz_structure_ok())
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
  if(!commissioned)pwm_off();
  return &callbacks;
}

bool MotionPwm_SampleBegin(void)
{
  deadline_set=false;
  if (trip_if_fault() || (!highz_structure_ok() && !active_structure_ok()))
  {
    MotionPwm_Fault();
    return false;
  }
  const uint32_t cnt = TIM1->CNT;
  if ((TIM1->CR1 & TIM_CR1_DIR) == 0U || cnt < MOTION_SAMPLE_MIN ||
      cnt > MOTION_SAMPLE_MAX || (TIM1->SR & TIM_SR_UIF) == 0U)
  {
    MotionPwm_Fault();
    return false;
  }
  /* Clear this frame's crest update. apply() rejects a later UIF, which means
   * the control calculation missed its preload deadline. */
  MOTION_TIM1_CLEAR_UIF();
  sample_permit = true;
  return true;
}

bool MotionPwm_SetDeadline(uint16_t entry,uint16_t budget)
{
  if(!sample_permit || deadline_set || budget<500U || budget>2900U || fault_latched)
  {
    MotionPwm_Fault();
    return false;
  }
  deadline_entry=entry;deadline_budget=budget;deadline_set=true;
  return true;
}
