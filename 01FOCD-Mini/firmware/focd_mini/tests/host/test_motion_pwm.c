/* Compile the production callbacks against RAM-backed STM32 register types. */
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "main.h"
#include "mini_foc.h"
#include "motion_pwm.h"
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>

static TIM_TypeDef mock_tim1, mock_tim3;
static GPIO_TypeDef mock_gpioa, mock_gpiob;
static AFIO_TypeDef mock_afio;
static uint32_t mock_primask;
static unsigned mock_irq_disables;

#undef TIM1
#undef TIM3
#undef GPIOA
#undef GPIOB
#undef AFIO
#define TIM1 (&mock_tim1)
#define TIM3 (&mock_tim3)
#define GPIOA (&mock_gpioa)
#define GPIOB (&mock_gpiob)
#define AFIO (&mock_afio)

#undef __get_PRIMASK
#undef __disable_irq
#undef __enable_irq
#define __get_PRIMASK() mock_primask
#define __disable_irq() do { mock_primask=1U; ++mock_irq_disables; } while (0)
#define __enable_irq() do { mock_primask=0U; } while (0)
#define MOTION_PWM_IRQ_SAVE() (__get_PRIMASK())
#define MOTION_PWM_IRQ_DISABLE() __disable_irq()
#define MOTION_PWM_IRQ_RESTORE(state) do { if ((state)==0U) __enable_irq(); } while (0)

#undef __HAL_RCC_GPIOA_IS_CLK_ENABLED
#undef __HAL_RCC_GPIOB_IS_CLK_ENABLED
#undef __HAL_RCC_AFIO_IS_CLK_ENABLED
#undef __HAL_RCC_TIM1_IS_CLK_ENABLED
#define __HAL_RCC_GPIOA_IS_CLK_ENABLED() 1
#define __HAL_RCC_GPIOB_IS_CLK_ENABLED() 1
#define __HAL_RCC_AFIO_IS_CLK_ENABLED() 1
#define __HAL_RCC_TIM1_IS_CLK_ENABLED() 1
#undef __HAL_RCC_TIM3_IS_CLK_ENABLED
#define __HAL_RCC_TIM3_IS_CLK_ENABLED() 1

/* Host-only write semantics for BSRR/BRR and the timer's W0C status bit. */
#define MOTION_GPIO_SET(port, pins) do { \
  (port)->BSRR = (pins); (port)->ODR |= (pins); (port)->IDR |= (pins); \
} while (0)
#define MOTION_GPIO_CLEAR(port, pins) do { \
  (port)->BRR = (pins); (port)->ODR &= ~(pins); (port)->IDR &= ~(pins); \
} while (0)
#define MOTION_TIM1_CLEAR_UIF() (TIM1->SR &= ~TIM_SR_UIF)

#include "../../Core/Src/motion_pwm.c"

static bool sample_begin(void)
{
  if(!MotionPwm_SampleBegin())return false;
  return MotionPwm_SetDeadline((uint16_t)TIM3->CNT,2750);
}

static void prepare_highz(void)
{
  mock_tim1 = (TIM_TypeDef){
    .CR1 = TIM_CR1_CEN | TIM_CR1_CMS_0 | TIM_CR1_ARPE | TIM_CR1_DIR,
    .CR2 = TIM_TRGO_OC4REF,
    .CCMR1 = TIM_OCMODE_PWM1 | TIM_CCMR1_OC1PE |
             (TIM_OCMODE_PWM1 << 8) | TIM_CCMR1_OC2PE,
    .CCMR2 = TIM_OCMODE_PWM1 | TIM_CCMR2_OC3PE | (TIM_OCMODE_PWM1 << 8),
    .SR = TIM_SR_UIF, .ARR = MINI_FOC_ARR, .RCR = 1U, .CCR4 = MINI_FOC_CC4,
    .BDTR = TIM_BDTR_BKE, .CNT = 1221U
  };
  mock_gpioa = (GPIO_TypeDef){.CRL = 0x24200000U, .CRH = 0xbbbU,
                              .IDR = DRV_FAULT_Pin};
  mock_gpiob = (GPIO_TypeDef){.CRL = 0x22U};
  mock_afio.MAPR = AFIO_MAPR_TIM1_REMAP_PARTIALREMAP;
}

int main(void)
{
  motion_pwm_callback_fault=0U;mock_primask=0U;mock_irq_disables=0U;
  prepare_highz();
  const MotionActuator *act = MotionPwm_Bind(false);
  assert(act != NULL);
  assert(MotionPwm_ConfigurationValid());
  assert(!sample_permit && !act->arm());
  prepare_highz();
  act = MotionPwm_Bind(true);
  assert(sample_begin());             /* JEOC entry, 1221 down-count */
  assert(act->arm());                          /* First frame arms from Hi-Z. */
  assert((TIM1->CR1 & TIM_CR1_CEN) != 0U);     /* PWM callback never stops TIM1. */
  assert(act->ready());
  const uint16_t first[3] = {600U, 900U, 1200U};
  TIM1->CR1 &= ~TIM_CR1_DIR; TIM1->CNT=500;
  assert(act->ready()); /* FOC may finish during the up-count half cycle. */
  assert(act->apply(first));
  assert(MotionPwm_FrameComplete());
  TIM1->SR|=TIM_SR_UIF; /* Commit was before this normal crest update. */
  assert(MotionPwm_FrameComplete());
  assert(TIM1->CCR1 == 600U && TIM1->CCR2 == 900U && TIM1->CCR3 == 1200U);
  assert((TIM1->BDTR & TIM_BDTR_MOE) != 0U && TIM1->CCER == 0x111U);

  assert(act->quiesce());
  assert(MotionPwm_FrameComplete());
  assert(!(GPIOA->ODR & DRV_OFF_Pin) && !TIM1->CCER && !(TIM1->BDTR&TIM_BDTR_MOE));
  assert(!TIM1->CCR1 && !TIM1->CCR2 && !TIM1->CCR3);
  assert(!act->arm()); /* No stale sample permit survives a normal stop. */
  /* Separate fixture reset after the deliberately invalid arm above. */
  commissioned=fault_latched=sample_permit=false;
  prepare_highz();act=MotionPwm_Bind(true);
  TIM1->CNT=1050;
  assert(sample_begin());assert(act->arm());assert(act->apply(first));
  assert(act->quiesce());
  TIM1->SR |= TIM_SR_UIF;TIM1->CNT=1221;
  assert(sample_begin());assert(act->arm());assert(act->apply(first));

  TIM1->SR |= TIM_SR_UIF;
  TIM1->CR1 |= TIM_CR1_DIR;
  TIM1->CNT = 1221U;
  assert(sample_begin());
  MotionPwm_Fault();                         /* Asynchronous protection path. */
  assert(!MotionPwm_FrameComplete());
  assert((GPIOA->ODR & DRV_OFF_Pin) != 0U);
  assert((GPIOA->ODR & PWM_UL_Pin) == 0U && (GPIOB->ODR & 3U) == 0U);
  assert((TIM1->BDTR & TIM_BDTR_MOE) == 0U && (TIM1->CCER & 0x111U) == 0U);
  assert((TIM1->CR1 & TIM_CR1_CEN) != 0U && TIM1->CCR1 == 0U &&
         TIM1->CCR2 == 0U && TIM1->CCR3 == 0U);
  assert(!act->apply(first) && (TIM1->BDTR & TIM_BDTR_MOE) == 0U);
  assert(!act->arm());                       /* Fault remains latched. */
  for(unsigned test=0;test<12;test++)
  {
    /* Independent test MCU resets, not a production fault-clear path. */
    commissioned=fault_latched=sample_permit=false;
    prepare_highz();act=MotionPwm_Bind(true);
    if(test==0)
    { assert(!act->arm());continue; } /* no ADC permit */
    if(test==1)
    { TIM1->BDTR |= TIM_BDTR_BKP;assert(sample_begin());assert(!act->arm());continue; }
    if(test>=8)
    {
      if(test==8)TIM1->CCMR1 |= TIM_CCMR1_CC1S_0;
      if(test==9)TIM1->CCMR2 |= TIM_CCMR2_CC3S_0;
      if(test==10)TIM1->CR1 |= TIM_CR1_UDIS;
      if(test==11)TIM1->CR2 |= TIM_CR2_CCPC;
      assert(!MotionPwm_ConfigurationValid());
      assert(!sample_permit && !deadline_set && !fault_latched);
      assert(!act->arm());
      assert((mock_gpioa.ODR & DRV_OFF_Pin) && !(TIM1->BDTR&TIM_BDTR_MOE));
      continue;
    }
    assert(sample_begin());assert(act->arm());
    if(test==2)TIM1->SR|=TIM_SR_UIF;
    if(test==3)mock_gpioa.IDR &= ~DRV_FAULT_Pin;
    if(test==4)TIM1->ARR=1801;
    if(test==5)MotionPwm_Bind(false);
    const uint16_t bad[]={599,900,1200};
    if(test==6)assert(!act->apply(bad));
    else if(test==7){assert(act->apply(first));assert(!act->apply(first));}
    else assert(!act->apply(first));
    assert((mock_gpioa.ODR & DRV_OFF_Pin) && !(TIM1->BDTR&TIM_BDTR_MOE) && !TIM1->CCER);
    assert(!TIM1->CCR1 && !TIM1->CCR2 && !TIM1->CCR3);
  }
  /* Supervisor validation checks timer and GPIO structures without changing
   * registers or granting the one-frame sample permit. */
  commissioned=fault_latched=sample_permit=false;prepare_highz();act=MotionPwm_Bind(true);
  TIM1->SR|=TIM_SR_UIF;TIM1->CNT=1221U;
  const uint32_t old_cr1=TIM1->CR1, old_sr=TIM1->SR, old_ccer=TIM1->CCER;
  const uint32_t old_odr=GPIOA->ODR, old_bsrr=GPIOA->BSRR, old_brr=GPIOA->BRR;
  const uint32_t old_gpioa_crl=GPIOA->CRL;
  assert(MotionPwm_ConfigurationValid());
  assert(TIM1->CR1==old_cr1 && TIM1->SR==old_sr && TIM1->CCER==old_ccer);
  assert(GPIOA->CRL==old_gpioa_crl && GPIOA->ODR==old_odr &&
         GPIOA->BSRR==old_bsrr && GPIOA->BRR==old_brr);
  assert(!sample_permit && !deadline_set && !fault_latched);
  for(unsigned i=0;i<4;i++)
  {
    commissioned=fault_latched=sample_permit=false;prepare_highz();act=MotionPwm_Bind(true);
    if(i==0)GPIOA->CRL^=0x00100000U;
    if(i==1)GPIOA->CRH^=0x00000001U;
    if(i==2)GPIOB->CRL^=0x00000001U;
    if(i==3)AFIO->MAPR=0U;
    assert(!MotionPwm_ConfigurationValid());
    assert(!sample_permit && !deadline_set && !fault_latched);
    assert(sample_begin());
    assert(!act->arm());
  }
  for(unsigned late=0;late<2;late++)
  {
    commissioned=fault_latched=sample_permit=false;
    prepare_highz();act=MotionPwm_Bind(true);
    assert(sample_begin());assert(act->arm());
    TIM3->CNT += 2750U+late;
    assert(act->apply(first)==!late);
    if(late)
      assert((GPIOA->ODR&DRV_OFF_Pin) && !(TIM1->BDTR&TIM_BDTR_MOE) && !TIM1->CCER);
  }
  commissioned=fault_latched=sample_permit=false;
  motion_pwm_callback_fault=0U;
  prepare_highz();act=MotionPwm_Bind(true);TIM3->CNT=950U;deadline_entry=900U;
  reject_callback(5U);
  assert(motion_pwm_callback_fault==((5U<<16)|50U));
  assert(mock_irq_disables>0U && mock_primask==0U);
  TIM3->CNT=975U;reject_callback(8U);
  assert(motion_pwm_callback_fault==((5U<<16)|50U));
  motion_pwm_callback_fault=0U;mock_primask=1U;
  commissioned=fault_latched=sample_permit=false;prepare_highz();MotionPwm_Bind(true);
  deadline_entry=900U;TIM3->CNT=925U;reject_callback(5U);
  assert(motion_pwm_callback_fault==((5U<<16)|25U) && mock_primask==1U);
  /* Hardware counter keeps moving during ISR bookkeeping and validation.
   * Admission uses the actual JEOC-entry window, not the later CNT value. */
  commissioned=fault_latched=sample_permit=false;
  prepare_highz();act=MotionPwm_Bind(true);
  TIM3->CNT=321U;TIM1->CNT=900U;
  assert(MotionPwm_SampleBeginAt(0U,1221U,true,true));
  assert(MotionPwm_SetDeadline(0U,2750U));
  assert(act->arm());assert(act->apply(first));
  for(unsigned bad=0;bad<4;bad++)
  {
    commissioned=fault_latched=sample_permit=false;
    prepare_highz();MotionPwm_Bind(true);TIM3->CNT=bad==3?(1221U+MINI_FOC_ARR-100U+1U):0U;
    assert(!MotionPwm_SampleBeginAt(0U,bad==0?1049U:1221U,bad!=1,bad!=2));
    assert(!(TIM1->BDTR&TIM_BDTR_MOE) && TIM1->CCER==0U);
  }
  return 0;
}
