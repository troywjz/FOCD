#undef NDEBUG
#include "main.h"
#include <assert.h>
#include <stdio.h>
static TIM_TypeDef timer;
static GPIO_TypeDef ga,gb;
static DWT_Type dw;
static CoreDebug_Type cd;
#undef TIM1
#undef GPIOA
#undef GPIOB
#undef DWT
#undef CoreDebug
#define TIM1 (&timer)
#define GPIOA (&ga)
#define GPIOB (&gb)
#define DWT (&dw)
#define CoreDebug (&cd)
#define __DSB() ((void)0)
#define __ISB() ((void)0)
#undef __NOP
#define __NOP() ((void)0)
static uint32_t cycle;
#define CPU_BENCH_CYCLES() (cycle+=32U)
void Drive_ForceOff(void)
{
  ga.ODR|=DRV_OFF_Pin;ga.IDR|=DRV_OFF_Pin;
  ga.ODR&=~PWM_UL_Pin;ga.IDR&=~PWM_UL_Pin;
  gb.ODR&=~(PWM_VL_Pin|PWM_WL_Pin);gb.IDR&=~(PWM_VL_Pin|PWM_WL_Pin);
  timer.CR1&=~TIM_CR1_CEN;timer.BDTR&=~TIM_BDTR_MOE;
  timer.CCER=timer.CCR1=timer.CCR2=timer.CCR3=0;
}
#include "../../Core/Src/motion_cpu_bench.c"
int main(void)
{
  Drive_ForceOff();timer.CCR4=1790U;
  assert(MotionCpuBench_Init());
  for(unsigned id=0;id<MOTION_CPU_BENCH_CASES;id++)
  {
    assert(MotionCpuBench_BeginCase((MotionCpuBenchCase)id));
    unsigned frames=0;
    while(MotionCpuBench_StepFrame()){MotionCpuBench_ServiceMain();assert(++frames<6001U);}
    const volatile MotionCpuBenchRow *r=&motion_cpu_bench_report.rows[id];
    printf("case %u: frames=%lu fault=%lu runtime=%u music=%u\n",id,
           (unsigned long)r->frames,(unsigned long)r->fault,runtime.fault,runtime.music.fault);
    fflush(stdout);
    assert(r->fault==0 && r->frames==2000U);
    assert(r->max_cycles==32U);
    assert(!timer.CCER && !(timer.BDTR&TIM_BDTR_MOE) && !timer.CCR1);
  }
  MotionCpuBench_Finish();assert(dw.CTRL==0U && cd.DEMCR==0U);
  assert(MotionCpuBench_BeginCase(MOTION_CPU_CURRENT_SENSOR));
  assert(MotionCpuBench_StepFrame());MotionCpuBench_Finish();
  assert(MotionCpuBench_BeginCase(MOTION_CPU_CURRENT_SENSOR));
  timer.BDTR|=TIM_BDTR_MOE;
  assert(!MotionCpuBench_StepFrame());assert(!(timer.BDTR&TIM_BDTR_MOE));
  MotionCpuBench_Finish();assert(dw.CTRL==0 && cd.DEMCR==0);
  return 0;
}
