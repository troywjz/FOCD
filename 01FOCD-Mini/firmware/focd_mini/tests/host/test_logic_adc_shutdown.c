/* Production diagnostic shutdown against RAM registers; no hardware timing claim. */
#undef NDEBUG
#define FOCD_CPU_BENCH_SSI 1
#define FOCD_CPU_BENCH_SSI_DMA 1
#include "main.h"
#include "logic_adc_timing.h"
#include <assert.h>
#include <stdio.h>
static GPIO_TypeDef ga,gb;
static TIM_TypeDef t1,t2;
static ADC_TypeDef adc;
static DMA_TypeDef dma;
static DMA_Channel_TypeDef channel1;
static RCC_TypeDef rcc;
static DWT_Type dwt;
static CoreDebug_Type debug;
static NVIC_Type nvic;
#undef GPIOA
#undef GPIOB
#undef TIM1
#undef TIM2
#undef ADC1
#undef DMA1
#undef DMA1_Channel1
#undef RCC
#undef DWT
#undef CoreDebug
#undef NVIC
#define GPIOA (&ga)
#define GPIOB (&gb)
#define TIM1 (&t1)
#define TIM2 (&t2)
#define ADC1 (&adc)
#define DMA1 (&dma)
#define DMA1_Channel1 (&channel1)
#define RCC (&rcc)
#define DWT (&dwt)
#define CoreDebug (&debug)
#define NVIC (&nvic)
static uint32_t mask;
static bool inject_timer,pending_timer,launch_ok;
static unsigned launches,aborts;
static void restore_mask(uint32_t value)
{
  mask=value;
  if(!mask&&pending_timer){pending_timer=false;LogicAdcTiming_TimerIRQ();}
}
#undef __get_PRIMASK
#undef __disable_irq
#undef __set_PRIMASK
#undef __DMB
#define __get_PRIMASK() (mask)
#define __disable_irq() (mask=1U)
#define __set_PRIMASK(value) restore_mask(value)
#define __DMB() ((void)0)
#define LOGIC_ADC_FIRST_FAULT_HOOK() do { if(inject_timer){assert(mask==1U);pending_timer=true;} } while(0)
void Drive_ForceOff(void)
{
  ga.ODR|=DRV_OFF_Pin;ga.IDR|=DRV_OFF_Pin;
  ga.ODR&=~(PWM_UL_Pin|PWM_UH_Pin|PWM_VH_Pin|PWM_WH_Pin);
  ga.IDR&=~(PWM_UL_Pin|PWM_UH_Pin|PWM_VH_Pin|PWM_WH_Pin);
  gb.ODR&=~(PWM_VL_Pin|PWM_WL_Pin);gb.IDR&=~(PWM_VL_Pin|PWM_WL_Pin);
  t1.CR1&=~TIM_CR1_CEN;t1.BDTR&=~TIM_BDTR_MOE;t1.CCER=0;
}
bool LogicSsiTiming_Launch(void){++launches;return launch_ok;}
void LogicSsiTiming_Abort(void){++aborts;}
bool LogicSsiTiming_CaptureEntry(void){return true;}
bool LogicSsiTiming_Frame(void){return true;}
ADC_HandleTypeDef hadc1;
uint32_t HAL_GetTick(void){return 0U;}
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *h)
{(void)h;return HAL_OK;}
void HAL_NVIC_ClearPendingIRQ(IRQn_Type irq)
{nvic.ISPR[(uint32_t)irq>>5U]&=~(1UL<<((uint32_t)irq&31U));}
void HAL_NVIC_DisableIRQ(IRQn_Type irq)
{nvic.ISER[(uint32_t)irq>>5U]&=~(1UL<<((uint32_t)irq&31U));}
void HAL_NVIC_EnableIRQ(IRQn_Type irq)
{nvic.ISER[(uint32_t)irq>>5U]|=1UL<<((uint32_t)irq&31U);}
void HAL_NVIC_SetPriority(IRQn_Type irq,uint32_t preempt,uint32_t sub)
{(void)sub;nvic.IP[(uint32_t)irq]=(uint8_t)(preempt<<(8U-__NVIC_PRIO_BITS));}
#include "../../Core/Src/logic_adc_timing.c"
static void fixture(void)
{
  ga=(GPIO_TypeDef){.IDR=DRV_OFF_Pin,.ODR=DRV_OFF_Pin};
  gb=(GPIO_TypeDef){0};t1=(TIM_TypeDef){0};
  t2=(TIM_TypeDef){.CR1=TIM_CR1_CEN,.DIER=TIM_DIER_CC1IE,.SR=TIM_SR_CC1IF};
  report=(LogicAdcTimingReport){.state=LOGIC_ADC_TIMING_RUNNING};
  mask=0;inject_timer=pending_timer=false;launch_ok=true;launches=aborts=0;
  cleanup_pending=0;trigger_running=true;
}
int main(void)
{
  fixture();inject_timer=true;fail(LOGIC_ADC_TIMING_FAULT_BUDGET);
  assert(report.fault==LOGIC_ADC_TIMING_FAULT_BUDGET&&cleanup_pending&&!trigger_running);
  assert(mask==0U&&!pending_timer&&launches==0U&&aborts==1U);
  assert(!(t2.CR1&TIM_CR1_CEN)&&!(t2.DIER&TIM_DIER_CC1IE));
  inject_timer=false;fail(LOGIC_ADC_TIMING_FAULT_SSI);
  assert(report.fault==LOGIC_ADC_TIMING_FAULT_BUDGET);

  fixture();mask=1;inject_timer=true;fail(LOGIC_ADC_TIMING_FAULT_SSI);
  assert(mask==1U&&pending_timer&&launches==0U);
  restore_mask(0U);assert(!pending_timer&&launches==0U);

  fixture();trigger_running=false;cleanup_pending=1;LogicAdcTiming_TimerIRQ();
  assert(launches==0U&&!(t2.DIER&TIM_DIER_CC1IE)&&!(t2.SR&TIM_SR_CC1IF));
  fixture();t2.SR|=TIM_SR_CC2IF|TIM_SR_UIF;LogicAdcTiming_TimerIRQ();
  assert(launches==1U&&!report.fault); /* Disabled CC flags are harmless. */
  fixture();launch_ok=false;LogicAdcTiming_TimerIRQ();
  assert(report.fault==LOGIC_ADC_TIMING_FAULT_SSI&&aborts==1U&&!trigger_running);
  fixture();ga.IDR&=~DRV_OFF_Pin;LogicAdcTiming_TimerIRQ();
  assert(report.fault==LOGIC_ADC_TIMING_FAULT_INHIBIT&&launches==0U);
  puts("PASS: diagnostic first cause, preserved mask and late-trigger shutdown");
}
