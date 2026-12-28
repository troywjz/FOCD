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
#define __DMB() ((void)0)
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
    if(id==MOTION_CPU_MUSIC_FOUR_VOICE_SYNTHETIC)
    {
      MotionCpuBench_ServiceMain(); /* Consume the INIT packet in main. */
      assert(runtime.music.seq==1U&&runtime.music.queue.loaded==0U);
    }
    unsigned frames=0;
    while(MotionCpuBench_StepFrame())
    {
      ++frames;
      if(id==MOTION_CPU_MUSIC_FOUR_VOICE_SYNTHETIC && frames<60U)continue;
      MotionCpuBench_ServiceMain();
      if(id==MOTION_CPU_MUSIC_FOUR_VOICE_SYNTHETIC && frames==60U)
      {
        assert(runtime.music.seq==2U&&runtime.music.queue.loaded==4U);
        MotionCpuBench_ServiceMain(); /* Repeated call must not republish. */
        assert(runtime.music.seq==2U&&runtime.music.queue.loaded==4U);
      }
      assert(frames<6001U);
    }
    const volatile MotionCpuBenchRow *r=&motion_cpu_bench_report.rows[id];
    printf("case %u: frames=%lu fault=%lu runtime=%u music=%u\n",id,
           (unsigned long)r->frames,(unsigned long)r->fault,runtime.fault,runtime.music.fault);
    fflush(stdout);
    assert(r->fault==0 && r->frames==2400U);
    assert(r->max_cycles==32U);
    if(id==MOTION_CPU_MUSIC_FOUR_VOICE_SYNTHETIC)
    {
      assert(runtime.music.seq==4U&&runtime.music.queue.loaded==12U&&music_upload.commit==0U);
      assert(runtime.music.queue.consumed==12U&&runtime.music.state==MOTION_MUSIC_DONE);
      assert(!runtime.music.tail_ticks&&!runtime.motor.running&&!runtime.foc_active);
    }
    assert(!timer.CCER && !(timer.BDTR&TIM_BDTR_MOE) && !timer.CCR1);
  }
  MotionCpuBench_Finish();assert(dw.CTRL==0U && cd.DEMCR==0U);
  assert(MotionCpuBench_BeginCase(MOTION_CPU_CURRENT_SENSOR));
  MotionCpuBench_SetExternalGuard(true);
  for(unsigned i=0;i<2400U;i++)
  {
    MotionCpuBench_ServiceMain();(void)MotionCpuBench_StepFrame();
    assert(runtime.previous_raw_angle==4000U+((i/20U)&1U));
    assert(runtime.previous_seq==i);
  }
  assert(motion_cpu_bench_report.rows[MOTION_CPU_CURRENT_SENSOR].frames==2400U);
  assert(motion_cpu_bench_report.rows[MOTION_CPU_CURRENT_SENSOR].min_cycles==0U);
  assert(motion_cpu_bench_report.rows[MOTION_CPU_CURRENT_SENSOR].max_cycles==0U);
  assert(motion_cpu_bench_report.rows[MOTION_CPU_CURRENT_SENSOR].fault==0U);
  assert(motion_cpu_bench_report.reserved[2]&1U);
  MotionCpuBench_SetExternalGuard(false);MotionCpuBench_Finish();
  /* A corrupted final fixture state must fail acceptance, even after all
   * computation frames have returned RUN_OK. */
  assert(MotionCpuBench_BeginCase(MOTION_CPU_MUSIC_FOUR_VOICE_SYNTHETIC));
  for(unsigned i=0;i<2399U;i++)
  {MotionCpuBench_ServiceMain();assert(MotionCpuBench_StepFrame());}
  runtime.music.queue.consumed=11U;
  assert(!MotionCpuBench_StepFrame());
  assert(motion_cpu_bench_report.status==MOTION_CPU_BENCH_FAULT);
  assert(motion_cpu_bench_report.rows[MOTION_CPU_MUSIC_FOUR_VOICE_SYNTHETIC].fault==0x101U);
  MotionCpuBench_Finish();assert(MotionCpuBench_Init());
  assert(MotionCpuBench_BeginCase(MOTION_CPU_CURRENT_SENSOR));
  assert(MotionCpuBench_StepFrame());MotionCpuBench_Finish();
  assert(MotionCpuBench_BeginCase(MOTION_CPU_CURRENT_SENSOR));
  for(unsigned i=0;i<19U;i++)assert(MotionCpuBench_StepFrame());
  assert(motion_cpu_bench_report.rows[MOTION_CPU_CURRENT_SENSOR].frames==19U);
  timer.BDTR|=TIM_BDTR_MOE;
  MotionCpuBench_ServiceMain();
  assert(motion_cpu_bench_report.status==MOTION_CPU_BENCH_FAULT&&mailbox_upload.commit==0U);
  assert(!(timer.BDTR&TIM_BDTR_MOE));MotionCpuBench_Finish();
  assert(MotionCpuBench_Init());
  assert(MotionCpuBench_BeginCase(MOTION_CPU_CURRENT_SENSOR));
  timer.BDTR|=TIM_BDTR_MOE;
  assert(!MotionCpuBench_StepFrame());assert(!(timer.BDTR&TIM_BDTR_MOE));
  MotionCpuBench_Finish();assert(dw.CTRL==0 && cd.DEMCR==0);
  return 0;
}
