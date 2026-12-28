#include "logic_bench_runner.h"
#include "logic_adc_timing.h"
#include "motion_cpu_bench.h"
#include "motion_export.h"
#include "bench_safety.h"
#ifdef FOCD_CPU_BENCH_SSI
#include "logic_ssi_timing.h"
#endif

/* Dedicated image: no endpoint, commissioning or actuator callback is called.
 * Real ADC values are observations; synthetic current inputs stay in the CPU
 * harness. TIM1 remains stopped throughout all tests. */
typedef struct {
  uint32_t magic, version, state, cpu_case, adc_stage, error;
  uint32_t adc_completed, adc_faults;
  MotionCpuBenchReport cpu_main;
  LogicAdcTimingReport adc[1U+MOTION_CPU_BENCH_CASES];
  MotionCpuBenchRow cpu_irq[MOTION_CPU_BENCH_CASES];
} LogicBenchReport;
MOTION_SWDEXPORT volatile LogicBenchReport logic_bench_report={.magic=0x31474f4cU,.version=1U};
static bool case_started, adc_started;
#ifdef FOCD_CPU_PROFILE
extern volatile uint32_t motion_cpu_peak_sections[6][4];
MOTION_SWDEXPORT volatile uint32_t logic_cpu_main_sections[6][4];
#endif

static void frame_hook(void) { (void)MotionCpuBench_StepFrame(); }
static void fail(uint32_t code)
{
  Drive_ForceOff();
  logic_bench_report.error=code;
  logic_bench_report.state=4U;
  MotionCpuBench_Finish();
}
void LogicBench_Poll(uint32_t now_ms)
{
  if(logic_bench_report.state>=3U)return;
  if(!BenchSafety_DiagnosticsAllowed(now_ms))return;
  MotionCpuBench_ServiceMain();
  if(logic_bench_report.state==0U)
  {
    if(!MotionCpuBench_Init()){fail(1U);return;}
    logic_bench_report.state=1U;
  }
  if(logic_bench_report.state==1U)
  {
    uint32_t id=logic_bench_report.cpu_case;
    if(id>=MOTION_CPU_BENCH_CASES)
    {
      logic_bench_report.cpu_main=motion_cpu_bench_report;
#ifdef FOCD_CPU_PROFILE
      for(unsigned i=0;i<6;i++)for(unsigned j=0;j<4;j++)
        logic_cpu_main_sections[i][j]=motion_cpu_peak_sections[i][j];
#endif
      logic_bench_report.state=2U;
      return;
    }
    if(!case_started)
    {
      if(!MotionCpuBench_BeginCase((MotionCpuBenchCase)id)){fail(2U+id);return;}
      case_started=true;
    }
    if(!MotionCpuBench_StepFrame())
    {
      if(motion_cpu_bench_report.status==MOTION_CPU_BENCH_FAULT){fail(10U+id);return;}
      case_started=false;++logic_bench_report.cpu_case;
    }
    return;
  }
  uint32_t stage=logic_bench_report.adc_stage;
  if(stage> MOTION_CPU_BENCH_CASES)
  {
    MotionCpuBench_Finish();
    logic_bench_report.state=3U;
    return;
  }
  if(!adc_started)
  {
    if(stage && !MotionCpuBench_BeginCase((MotionCpuBenchCase)(stage-1U)))
    {fail(30U+stage);return;}
    MotionCpuBench_SetExternalGuard(stage!=0U);
#ifdef FOCD_CPU_BENCH_SSI
    if(!LogicSsiTiming_Start(stage))
    { (void)LogicSsiTiming_Finish(); fail(80U+stage);return; }
#endif
    LogicAdcTiming_Start(stage ? frame_hook : 0);
    adc_started=true;
    return; /* Start/calibration can cross SysTick; poll with a fresh timestamp. */
  }
  LogicAdcTiming_Poll(now_ms);
  const volatile LogicAdcTimingReport *r=LogicAdcTiming_GetReport();
  if(r->state==LOGIC_ADC_TIMING_DONE || r->state==LOGIC_ADC_TIMING_FAULT)
  {
    const bool adc_fault=(r->state==LOGIC_ADC_TIMING_FAULT);
    logic_bench_report.adc[stage]=*r;
    MotionCpuBench_SetExternalGuard(false);
    if(stage)logic_bench_report.cpu_irq[stage-1U]=motion_cpu_bench_report.rows[stage-1U];
    if(adc_fault)++logic_bench_report.adc_faults;
    else ++logic_bench_report.adc_completed;
#ifdef FOCD_CPU_BENCH_SSI
    const bool ssi_finished=LogicSsiTiming_Finish();
#endif
    /* A measured overrun is retained and ends the run, with all outputs off. */
    if(adc_fault){fail(50U+stage);return;}
#ifdef FOCD_CPU_BENCH_SSI
    if(!ssi_finished){fail(80U+stage);return;}
#endif
    if(stage && motion_cpu_bench_report.status==MOTION_CPU_BENCH_FAULT)
    {fail(70U+stage);return;}
    MotionCpuBench_Finish();
    adc_started=false;++logic_bench_report.adc_stage;
  }
}
