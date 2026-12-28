#include "motion_cpu_bench.h"

#include "bench_safety.h"
#include "main.h"
#include "motion_export.h"
#include "motion_cpu_profile.h"
#ifdef FOCD_CPU_PROFILE
MOTION_SWDEXPORT volatile uint32_t motion_cpu_peak_sections[6][4];
#endif
#include "motion_runtime.h"

#define BENCH_MAX_STEP_CYCLES 100000U
#define BENCH_BUS_COUNT 726U /* Synthetic 7.6 V at 3.3 V VDDA and 13:1 divider. */
#ifndef CPU_BENCH_CYCLES
#define CPU_BENCH_CYCLES() (DWT->CYCCNT)
#endif

MOTION_SWDEXPORT volatile MotionCpuBenchReport motion_cpu_bench_report;

/* Static scratch keeps the largest workspace out of the caller's stack. */
static MotionRuntime runtime;
static RuntimeInput input_frame;
static RuntimeOutput discarded_output;
static volatile MotionUpload mailbox_upload;
static volatile MotionMusicUpload music_upload;
static uint8_t prepared_ssi[2][3];
static MotionUpload prepared_motion;
static MotionMusicUpload prepared_music[4];
static uint32_t frame_index, frame_limit, saved_demcr, saved_dwt_ctrl;
static uint32_t overhead_cycles;
static uint32_t sensor_next_frame;
static unsigned sensor_next_index;
static MotionCpuBenchCase active_case_id;
static bool dwt_active;
static volatile bool case_active;
static bool external_guard;
static bool motion_packet_published;
static uint8_t music_packet_index;
void MotionCpuBench_SetExternalGuard(bool enabled)
{
  external_guard=enabled;
  if(enabled && case_active)
  {
    motion_cpu_bench_report.rows[active_case_id].min_cycles=0U;
    motion_cpu_bench_report.reserved[2]|=1U; /* IRQ kernel timings unmeasured. */
  }
}
/* Test-fixture injection is word-bounded. A nano-libc byte memcpy here would
 * add artificial core work that real host AHB writes do not execute. */
static void publish_words_commit_last(volatile void *dst,const void *src,unsigned words)
{
  typedef uint32_t Word __attribute__((may_alias));
  volatile Word *d=(volatile Word *)dst;
  const Word *s=(const Word *)src;
  d[0]=0U;
  for(unsigned i=1;i<words;i++)d[i]=s[i];
  __DMB();
  d[0]=s[0];
}

static bool hardware_inert(void)
{
  /* PA7/PB0/PB1 are the three INL pins in the board's 3x driver mode. */
  return (GPIOA->ODR & DRV_OFF_Pin) && (GPIOA->IDR & DRV_OFF_Pin) &&
         !(GPIOA->ODR & PWM_UL_Pin) && !(GPIOA->IDR & PWM_UL_Pin) &&
         !(GPIOB->ODR & (PWM_VL_Pin | PWM_WL_Pin)) &&
         !(GPIOB->IDR & (PWM_VL_Pin | PWM_WL_Pin)) &&
         !(TIM1->CR1 & TIM_CR1_CEN) && !(TIM1->BDTR & TIM_BDTR_MOE) &&
         TIM1->CCER == 0U;
}

static void emergency_inhibit(void)
{
  Drive_ForceOff();
  motion_cpu_bench_report.status = MOTION_CPU_BENCH_FAULT;
  case_active = false;
}

static uint8_t mt_crc6(uint32_t payload)
{
  uint8_t crc = 0U;
  for (int bit = 17; bit >= 0; --bit)
  {
    const unsigned feedback=((crc>>5)^((payload>>bit)&1U))&1U;
    crc=(uint8_t)((crc<<1)&63U);
    if(feedback)crc^=3U;
  }
  return (uint8_t)(crc & 0x3FU);
}

static void make_sensor_frame(uint16_t angle, uint8_t bytes[3])
{
  const uint32_t payload = ((uint32_t)(angle & 0x3FFFU) << 4) | 4U;
  const uint32_t frame = (payload << 6) | mt_crc6(payload);
  bytes[0] = (uint8_t)(frame >> 16);
  bytes[1] = (uint8_t)(frame >> 8);
  bytes[2] = (uint8_t)frame;
}

static RuntimeConfig make_config(MotionCpuBenchCase id)
{
  RuntimeConfig c = {
    .adc = {.vdda_mv=3300U, .gain_mv_per_a=300U,
            .zero={2048U,2048U,2048U}, .polarity=1},
    .foc = {.zero_count=4000U, .pole_pairs=7U, .direction=1,
            .max_delta_count=128U, .min_bus_mv=7000U, .max_bus_mv=9000U,
            .max_current_ma=150U, .max_residual_ma=30U,
            .max_voltage_mv=800U, .guard_ticks=90U,
            .kp_q12=4096U, .ki_step_q12=128U},
    .motion = {.lease_ms=1000U, .max_duration_ms=10000U,
               .max_speed=10000U, .accel=20000U, .current_slew=10000U,
               .min_position=-100000, .max_position=100000,
               .max_current=100U, .max_error=3000U,
               .position_kp_q12=4096U, .speed_kp_q12=512U,
               .speed_ki_q12=4U},
    .calibration_valid=true
  };
  if (id == MOTION_CPU_PROBE_SENSOR ||
      id == MOTION_CPU_ALIGN_QUALIFIED_SYNTHETIC ||
      id == MOTION_CPU_ROTATE_QUALIFIED_SYNTHETIC)
  {
    c.encoderless = true;
    c.sensor_tracking = true;
  }
  return c;
}

static MotionMode case_mode(MotionCpuBenchCase id)
{
  switch (id)
  {
    case MOTION_CPU_CURRENT_SENSOR: return MOT_CURRENT;
    case MOTION_CPU_PROBE_SENSOR: return MOT_CURRENT_PROBE;
    case MOTION_CPU_ALIGN_QUALIFIED_SYNTHETIC: return MOT_ALIGN;
    case MOTION_CPU_ROTATE_QUALIFIED_SYNTHETIC: return MOT_OPENLOOP;
    case MOTION_CPU_MUSIC_FOUR_VOICE_SYNTHETIC: return MOT_MUSIC;
    default: return MOT_DISABLED;
  }
}

static void seal_motion_packet(MotionMode mode, int32_t target)
{
  MotionUpload p = {MOTION_COMMIT, 0x42454E43U, 1U, (uint32_t)mode,
                    target, mode==MOT_CURRENT_PROBE ? 200U : 800U, 1U, 0U};
  p.check = MotionMailbox_Check(&p);
  mailbox_upload = p;
}

static void prepare_music_packets(void)
{
  static const uint32_t hz[4]={261626U,329628U,391995U,523251U};
  for(unsigned n=0;n<4U;n++)
  {
    MotionMusicUpload p={0};
    p.commit=MOTION_MUSIC_COMMIT;p.session=0x42454E43U;p.seq=n+1U;
    p.op=n?2U:1U;p.total=12U;p.end_tick=2000U;p.budget=508U;
    if(n) {
      p.first=(n-1U)*4U;p.count=4U;
      for(unsigned v=0;v<4U;v++)
        p.events[v]=(MotionMusicEventWord){(n-1U)*800U,400U,hz[v],127U};
    }
    p.check=MotionMusic_Check(&p);prepared_music[n]=p;
  }
  runtime.music_upload=&music_upload;
}

static void set_probe_feedback(void)
{
  if (active_case_id != MOTION_CPU_PROBE_SENSOR ||
      runtime.electrical.state != ENCODERLESS_PROBING ||
      (runtime.electrical.counter % 240U) >= 40U)
  {
    input_frame.adc[0] = input_frame.adc[1] = input_frame.adc[2] = 2048U;
    return;
  }
  /* Reproducible test-only six-stage current fixture. Each pair is opposite
   * and each phase is the dominant response once, so production matrix
   * classification reaches its qualified result after the 1440-tick sweep. */
  static const int8_t pattern[6][3] = {
    {11,-6,-6}, {-11,6,6}, {-6,11,-6}, {6,-11,6}, {-6,-6,11}, {6,6,-11}
  };
  const unsigned stage = runtime.electrical.counter / 240U;
  for (unsigned phase=0; phase<3U; ++phase)
    input_frame.adc[phase] = (uint16_t)(2048 + pattern[stage][phase]);
}

static void restore_dwt(void)
{
  DWT->CTRL = saved_dwt_ctrl;
  CoreDebug->DEMCR = saved_demcr;
  __DSB(); __ISB();
  dwt_active = false;
}

bool MotionCpuBench_Init(void)
{
  if (!external_guard && !hardware_inert())
  {
    emergency_inhibit();
    return false;
  }
  motion_cpu_bench_report = (MotionCpuBenchReport){
    .magic=MOTION_CPU_BENCH_MAGIC,
    .version=MOTION_CPU_BENCH_VERSION,
    .status=MOTION_CPU_BENCH_IDLE,
    .case_count=MOTION_CPU_BENCH_CASES
  };
  case_active = false;
  return true;
}

bool MotionCpuBench_BeginCase(MotionCpuBenchCase id)
{
  if ((uint32_t)id >= MOTION_CPU_BENCH_CASES || case_active ||
      motion_cpu_bench_report.status == MOTION_CPU_BENCH_FAULT || !hardware_inert())
  {
    emergency_inhibit();
    return false;
  }
  if(!dwt_active) {
    saved_demcr = CoreDebug->DEMCR;
    saved_dwt_ctrl = DWT->CTRL;
  }
  if (saved_dwt_ctrl & DWT_CTRL_NOCYCCNT_Msk)
  {
    motion_cpu_bench_report.status = MOTION_CPU_BENCH_FAULT;
    return false;
  }
  CoreDebug->DEMCR = saved_demcr | CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL = saved_dwt_ctrl | DWT_CTRL_CYCCNTENA_Msk;
  __DSB(); __ISB();
  const uint32_t probe_a = CPU_BENCH_CYCLES();
  __NOP(); __NOP(); __NOP(); __NOP();
  const uint32_t probe_b = CPU_BENCH_CYCLES();
  if (probe_a == probe_b)
  {
    restore_dwt();
    motion_cpu_bench_report.status = MOTION_CPU_BENCH_FAULT;
    return false;
  }
  dwt_active = true;
  overhead_cycles = probe_b - probe_a;
  active_case_id = id;
  RuntimeConfig cfg = make_config(id);
  if (MotionRuntime_Init(&runtime, &cfg) != RUN_OK)
  {
    restore_dwt();
    motion_cpu_bench_report.status = MOTION_CPU_BENCH_FAULT;
    return false;
  }
  if (id == MOTION_CPU_ALIGN_QUALIFIED_SYNTHETIC ||
      id == MOTION_CPU_ROTATE_QUALIFIED_SYNTHETIC)
  {
    /* Deliberate test fixture in private scratch; no board commission/report
     * structure is read or written. This is not a measured motor matrix. */
    runtime.electrical.qualified = true;
    runtime.electrical.state = ENCODERLESS_QUALIFIED;
    runtime.electrical.order[0] = 0U; runtime.electrical.order[1] = 1U;
    runtime.electrical.order[2] = 2U;
    runtime.electrical.polarity[0] = 1; runtime.electrical.polarity[1] = 1;
    runtime.electrical.polarity[2] = 1; runtime.electrical.common_sign = 1;
  }
  mailbox_upload = (MotionUpload){0};
  music_upload = (MotionMusicUpload){0};
  seal_motion_packet(case_mode(id), id==MOTION_CPU_PROBE_SENSOR?150:
    id==MOTION_CPU_ALIGN_QUALIFIED_SYNTHETIC?(100U<<16)|12000U:
    id==MOTION_CPU_ROTATE_QUALIFIED_SYNTHETIC?(100U<<16)|500U:
    id==MOTION_CPU_MUSIC_FOUR_VOICE_SYNTHETIC?60:50);
  prepared_motion=mailbox_upload;mailbox_upload=(MotionUpload){0};
  if (id == MOTION_CPU_MUSIC_FOUR_VOICE_SYNTHETIC) {
    prepare_music_packets();music_upload=prepared_music[0];
  }
  runtime.music_prepare_in_main=true;
  frame_index = 0U;
  sensor_next_frame=0U;sensor_next_index=0U;
  frame_limit = MOTION_CPU_BENCH_FRAMES;
  input_frame = (RuntimeInput){.fresh=true, .driver_ok=true,
    .calibration_valid=true, .ssi_idle_high=true,
    .adc={2048U,2048U,2048U,BENCH_BUS_COUNT}};
  make_sensor_frame(4000U, input_frame.ssi);
  make_sensor_frame(4000U, prepared_ssi[0]);
  make_sensor_frame(4001U, prepared_ssi[1]);
  volatile MotionCpuBenchRow *row = &motion_cpu_bench_report.rows[id];
  *row = (MotionCpuBenchRow){.case_id=(uint32_t)id,
                             .min_cycles=UINT32_MAX,
                             .peak_frame=0U};
  motion_cpu_bench_report.reserved[0]=overhead_cycles;
  motion_packet_published=false;
  music_packet_index=1U;
  case_active = true;
  motion_cpu_bench_report.status = MOTION_CPU_BENCH_RUNNING;
  return true;
}

bool MotionCpuBench_StepFrame(void)
{
  if (!case_active || !dwt_active) return false;
  if (!external_guard && !hardware_inert())
  {
    emergency_inhibit();
    return false;
  }
  const MotionCpuBenchCase id = active_case_id;
  volatile MotionCpuBenchRow *row = &motion_cpu_bench_report.rows[id];
  if(id==MOTION_CPU_PROBE_SENSOR)set_probe_feedback();
  /* Bounded one-count 1kHz jitter exercises nonzero speed-filter arithmetic. */
  if(frame_index==sensor_next_frame)
  {
    input_frame.ssi[0]=prepared_ssi[sensor_next_index][0];
    input_frame.ssi[1]=prepared_ssi[sensor_next_index][1];
    input_frame.ssi[2]=prepared_ssi[sensor_next_index][2];
    sensor_next_index^=1U;sensor_next_frame+=20U;
  }
  input_frame.seq = frame_index;
  input_frame.time_us = frame_index * 50U;
  const bool timed=!external_guard;
  const uint32_t before = timed ? CPU_BENCH_CYCLES() : 0U;
  RuntimeFault fault = MotionRuntime_Step(&runtime, &input_frame,
      &mailbox_upload, &discarded_output);
  const uint32_t elapsed = timed ? CPU_BENCH_CYCLES() - before : 0U;
  if(timed) {
  if (elapsed > row->max_cycles) {row->max_cycles = elapsed;row->peak_frame=frame_index;
#ifdef FOCD_CPU_PROFILE
    for(unsigned i=0;i<4;i++)motion_cpu_peak_sections[id][i]=motion_cpu_sections[i];
#endif
  }
  if (elapsed < row->min_cycles) row->min_cycles = elapsed;
  }
  if (!external_guard && !hardware_inert())
  {
    emergency_inhibit();
    return false;
  }
  /* Main retains the 100000-cycle kernel bound. The external ADC wrapper
   * enforces the tighter unchanged 3300-cycle whole-body bound. */
  if ((timed && elapsed > BENCH_MAX_STEP_CYCLES) || fault != RUN_OK)
  {
    row->fault = (fault == RUN_OK) ? 0x100U : (uint32_t)fault;
    emergency_inhibit();
    return false;
  }
  /* IRQ composite keeps fault/frame counters; kernel timing fields remain
   * zero/unmeasured. Main-context timing above remains fully populated. */
  if(!external_guard) {
    if (frame_index == 0U) row->first_cycles = elapsed;
    if ((frame_index % 20U) == 19U && elapsed > row->outer_frame_max)
      row->outer_frame_max = elapsed;
    if (frame_index < 80U && elapsed > row->startup_cycles) row->startup_cycles = elapsed;
    if (runtime.mailbox.accepted && frame_index == 19U) row->mailbox_cycles = elapsed;
    if (discarded_output.valid && elapsed > row->active_cycles) row->active_cycles = elapsed;
    if (runtime.music_started && elapsed > row->music_cycles) row->music_cycles = elapsed;
  }
  ++row->frames;
  ++frame_index;
  /* Keep each case bounded and yieldable; the probe is sampled while active,
   * and the other commands reach steady FOC/music paths within this window. */
  if (frame_index >= frame_limit)
  {
    /* End-to-end fixture acceptance, including the silent settling tail.
     * This checks scratch state only; no actuator callback is linked. */
    if(id==MOTION_CPU_MUSIC_FOUR_VOICE_SYNTHETIC &&
       (runtime.music.state!=MOTION_MUSIC_DONE || runtime.music.tail_ticks ||
        runtime.music.queue.consumed!=12U || runtime.motor.running ||
        runtime.foc_active || discarded_output.valid))
    {
      row->fault=0x101U;
      emergency_inhibit();
      return false;
    }
    case_active = false;
    ++motion_cpu_bench_report.completed_cases;
    motion_cpu_bench_report.status = motion_cpu_bench_report.completed_cases >=
      MOTION_CPU_BENCH_CASES ? MOTION_CPU_BENCH_DONE : MOTION_CPU_BENCH_IDLE;
    return false;
  }
  return true;
}

void MotionCpuBench_ServiceMain(void)
{
  if(case_active && !external_guard && !hardware_inert())
  {
    emergency_inhibit();
    return;
  }
  if(case_active)
  {
    const volatile MotionCpuBenchRow *row=&motion_cpu_bench_report.rows[active_case_id];
    const uint32_t completed_frames=row->frames; /* volatile reload after IRQ */
    const uint32_t command_frame=
      active_case_id==MOTION_CPU_MUSIC_FOUR_VOICE_SYNTHETIC?119U:19U;
    if(active_case_id!=MOTION_CPU_IDLE_SENSOR && !motion_packet_published &&
       completed_frames>=command_frame)
    {
      publish_words_commit_last(&mailbox_upload,&prepared_motion,8U);
      motion_packet_published=true;
    }
    if(active_case_id==MOTION_CPU_MUSIC_FOUR_VOICE_SYNTHETIC && music_packet_index<4U)
    {
      static const uint32_t publish_after[4]={0U,42U,82U,142U};
      if(completed_frames>=publish_after[music_packet_index])
      {
        publish_words_commit_last(&music_upload,&prepared_music[music_packet_index],26U);
        ++music_packet_index;
      }
    }
  }
  uint32_t before=CPU_BENCH_CYCLES();
  MotionRuntime_PrepareMusic(&runtime);
  uint32_t elapsed=CPU_BENCH_CYCLES()-before;
  if(elapsed>motion_cpu_bench_report.reserved[1])motion_cpu_bench_report.reserved[1]=elapsed;
}
bool MotionCpuBench_RunOneCase(MotionCpuBenchCase id)
{
  if (!MotionCpuBench_BeginCase(id)) return false;
  while (MotionCpuBench_StepFrame()) { MotionCpuBench_ServiceMain(); }
  return motion_cpu_bench_report.status != MOTION_CPU_BENCH_FAULT;
}

void MotionCpuBench_Finish(void)
{
  if (case_active)
  {
    case_active = false;
    if(motion_cpu_bench_report.status!=MOTION_CPU_BENCH_FAULT)
      motion_cpu_bench_report.status = MOTION_CPU_BENCH_IDLE;
  }
  if (dwt_active) restore_dwt();
}
