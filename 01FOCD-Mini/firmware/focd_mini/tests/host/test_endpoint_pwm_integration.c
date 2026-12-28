/* Production Endpoint/Runtime/PWM flow over RAM-backed peripheral registers.
 * This host-only fixture never links MotionBoard or maps a real peripheral. */
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "main.h"
#include "motion_endpoint.h"
#include "motion_pwm.h"
#include "motion_music.h"
#include "model_config.h"
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

static TIM_TypeDef mock_tim1, mock_tim3;
static GPIO_TypeDef mock_gpioa, mock_gpiob;
static AFIO_TypeDef mock_afio;
static uint32_t mock_primask;
static const MotionActuator *production_pwm;
static bool inject_late_apply, inject_nfault_apply;
static uint32_t next_seq;
static uint32_t command_seq;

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
#define __disable_irq() do { mock_primask=1U; } while (0)
#define __enable_irq() do { mock_primask=0U; } while (0)
#define MOTION_PWM_IRQ_SAVE() (__get_PRIMASK())
#define MOTION_PWM_IRQ_DISABLE() __disable_irq()
#define MOTION_PWM_IRQ_RESTORE(state) do { if ((state)==0U) __enable_irq(); } while (0)

#undef __HAL_RCC_GPIOA_IS_CLK_ENABLED
#undef __HAL_RCC_GPIOB_IS_CLK_ENABLED
#undef __HAL_RCC_AFIO_IS_CLK_ENABLED
#undef __HAL_RCC_TIM1_IS_CLK_ENABLED
#undef __HAL_RCC_TIM3_IS_CLK_ENABLED
#define __HAL_RCC_GPIOA_IS_CLK_ENABLED() 1
#define __HAL_RCC_GPIOB_IS_CLK_ENABLED() 1
#define __HAL_RCC_AFIO_IS_CLK_ENABLED() 1
#define __HAL_RCC_TIM1_IS_CLK_ENABLED() 1
#define __HAL_RCC_TIM3_IS_CLK_ENABLED() 1

/* Model only the register side effects used by production MotionPwm. */
#define MOTION_GPIO_SET(port, pins) do { \
  (port)->BSRR = (pins); (port)->ODR |= (pins); (port)->IDR |= (pins); \
} while (0)
#define MOTION_GPIO_CLEAR(port, pins) do { \
  (port)->BRR = (pins); (port)->ODR &= ~(pins); (port)->IDR &= ~(pins); \
} while (0)
#define MOTION_TIM1_CLEAR_UIF() (TIM1->SR &= ~TIM_SR_UIF)

#include "../../Core/Src/motion_pwm.c"

static bool apply_with_injection(const uint16_t compare[3])
{
  if (inject_late_apply)
  {
    inject_late_apply=false;
    TIM3->CNT=(uint16_t)(deadline_entry+deadline_budget+1U);
  }
  if (inject_nfault_apply)
  {
    inject_nfault_apply=false;
    GPIOA->IDR &= ~DRV_FAULT_Pin;
  }
  /* The production guard and compare stores remain authoritative. */
  return production_pwm->apply(compare);
}

static RuntimeConfig runtime_config(void)
{
  return (RuntimeConfig){
    .calibration_valid=true,
    .foc=model_config,
    .adc={3300U,300U,{2046U,2051U,2049U},1},
    .motion={100U,10000U,10000U,20000U,10000U,
             -100000,100000,1200U,3000U,4096U,512U,4U}
  };
}

static void prepare_highz(void)
{
  mock_tim1=(TIM_TypeDef){
    .CR1=TIM_CR1_CEN|TIM_CR1_CMS_0|TIM_CR1_ARPE|TIM_CR1_DIR,
    .CR2=TIM_TRGO_OC4REF,
    .CCMR1=TIM_OCMODE_PWM1|TIM_CCMR1_OC1PE|
           (TIM_OCMODE_PWM1<<8)|TIM_CCMR1_OC2PE,
    .CCMR2=TIM_OCMODE_PWM1|TIM_CCMR2_OC3PE|(TIM_OCMODE_PWM1<<8),
    .SR=TIM_SR_UIF,.ARR=MINI_FOC_ARR,.RCR=1U,.CCR4=MINI_FOC_CC4,
    .BDTR=TIM_BDTR_BKE,.CNT=1221U
  };
  mock_tim3=(TIM_TypeDef){0};
  mock_gpioa=(GPIO_TypeDef){
    .CRL=0x24200000U,.CRH=0xbbbU,.ODR=DRV_OFF_Pin,
    .IDR=DRV_OFF_Pin|DRV_FAULT_Pin
  };
  mock_gpiob=(GPIO_TypeDef){.CRL=0x22U};
  mock_afio=(AFIO_TypeDef){.MAPR=AFIO_MAPR_TIM1_REMAP_PARTIALREMAP};
}

static void boot_fixture_config(const RuntimeConfig *cfg,bool late_apply,bool nfault_apply)
{
  /* A fresh test fixture models a separate MCU reset. Product behavior has
   * no software path that clears MotionPwm's sticky protection latch. */
  commissioned=fault_latched=sample_permit=false;
  deadline_set=preload_committed=false;
  motion_pwm_callback_fault=motion_pwm_sample_fault=0U;
  inject_late_apply=late_apply;
  inject_nfault_apply=nfault_apply;
  mock_primask=0U;
  next_seq=0U;
  command_seq=0U;
  prepare_highz();
  production_pwm=MotionPwm_Bind(true);
  MotionActuator fixture=*production_pwm;
  if (late_apply || nfault_apply) fixture.apply=apply_with_injection;
  /* commissioned=true is local to this host-only shadow fixture. */
  assert(MotionEndpoint_Init(cfg,&fixture,true));
  assert(motion_endpoint_report.state==ENDPOINT_READY);
  assert(GPIOA->ODR&DRV_OFF_Pin);
  assert(!(TIM1->BDTR&TIM_BDTR_MOE) && TIM1->CCER==0U);
  /* start_stream() releases DRV_OFF after endpoint init's mandatory off().
   * Model the driven output level in both ODR and IDR before JEOC admission. */
  MOTION_GPIO_CLEAR(GPIOA,DRV_OFF_Pin);
  assert(!(GPIOA->ODR&DRV_OFF_Pin) && !(GPIOA->IDR&DRV_OFF_Pin));
}

static void boot_fixture(bool late_apply, bool nfault_apply)
{
  const RuntimeConfig cfg=runtime_config();
  boot_fixture_config(&cfg,late_apply,nfault_apply);
}

static RuntimeInput make_input(void)
{
  return (RuntimeInput){
    .seq=next_seq,.time_us=next_seq*50U,.adc={2046U,2051U,2049U,1145U},
    .ssi={0x48U,0xd0U,0x12U},.fresh=true,.driver_ok=true,
    .calibration_valid=true,.ssi_idle_high=true
  };
}

static void begin_sample(void)
{
  const uint16_t sample_count=1221U;
  const uint16_t entry=(uint16_t)TIM3->CNT;
  /* Real phase budget from the production admission equation, capped by its
   * 3100-cycle bound. The fake counter advances one 50 us period per frame. */
  uint32_t budget=(uint32_t)sample_count+MINI_FOC_ARR-100U;
  if(budget>MINI_FOC_PRELOAD_MAX_CYCLES)budget=MINI_FOC_PRELOAD_MAX_CYCLES;
  TIM1->CNT=sample_count;
  TIM1->CR1|=TIM_CR1_DIR|TIM_CR1_CEN;
  TIM1->SR|=TIM_SR_UIF;
  const bool admitted=MotionPwm_SampleBeginAt(entry,sample_count,true,true);
  if(!admitted)fprintf(stderr,"sample admission failed seq=%lu entry=%u pwm_fault=%08lx state=%lu ccer=%08lx bdtr=%08lx ccr=%u,%u,%u gpio=%08lx/%08lx flags=%08lx\n",
    (unsigned long)next_seq,entry,(unsigned long)motion_pwm_sample_fault,
    (unsigned long)motion_endpoint_report.state,(unsigned long)TIM1->CCER,
    (unsigned long)TIM1->BDTR,(unsigned)TIM1->CCR1,(unsigned)TIM1->CCR2,
    (unsigned)TIM1->CCR3,(unsigned long)GPIOA->ODR,(unsigned long)GPIOA->IDR,
    (unsigned long)TIM1->SR);
  assert(admitted);
  assert(MotionPwm_SetDeadline(entry,(uint16_t)budget));
}

static bool run_frame(bool sample)
{
  if(sample)begin_sample();
  MotionEndpoint_Publish(); /* Main-context work, including music upload. */
  RuntimeInput in=make_input();
  if(next_seq%20U==19U && motion_upload.commit==0U && motion_upload.session)
    ++motion_upload.heartbeat;
  MotionEndpoint_Step(&in);
  ++next_seq;
  TIM3->CNT=(uint16_t)(TIM3->CNT+3600U);
  return MotionPwm_FrameComplete();
}

static void send_motion(uint32_t session, MotionMode mode, int32_t target,
                        uint32_t duration_ms, uint32_t seq)
{
  MotionUpload p={
    .commit=MOTION_COMMIT,.session=session,.seq=seq,.mode=(uint32_t)mode,
    .target=target,.duration_ms=duration_ms,.heartbeat=1U
  };
  p.check=MotionMailbox_Check(&p);
  motion_upload=p;
}

static void normal_stop(void)
{
  motion_upload.commit=MOTION_STOP;
  assert(run_frame(true));
  assert(motion_upload.commit==0U);
  assert(motion_endpoint_report.state==ENDPOINT_READY);
  assert(!(GPIOA->ODR&DRV_OFF_Pin)); /* Normal STOP leaves driver powered. */
  assert(!(GPIOA->ODR&PWM_UL_Pin) && !(GPIOB->ODR&(PWM_VL_Pin|PWM_WL_Pin)));
  assert(!(TIM1->BDTR&TIM_BDTR_MOE) && TIM1->CCER==0U);
  assert(TIM1->CCR1==0U && TIM1->CCR2==0U && TIM1->CCR3==0U);
}

static void test_motion_modes_and_timeout(void)
{
  puts("test_motion_modes_and_timeout");
  boot_fixture(false,false);
  static const struct { MotionMode mode; int32_t target; } commands[]={
    {MOT_CURRENT,50},{MOT_VELOCITY,1000},{MOT_POSITION,4700},{MOT_RELATIVE,10}
  };
  uint32_t seq=1U;
  for(unsigned c=0;c<sizeof(commands)/sizeof(commands[0]);c++)
  {
    const uint32_t before=motion_endpoint_report.writes;
    send_motion(91U,commands[c].mode,commands[c].target,1000U,seq++);
    for(unsigned i=0;i<24U && motion_endpoint_report.writes==before;i++)
      (void)run_frame(true);
    assert(motion_endpoint_report.writes>before);
    assert(motion_endpoint_report.state==ENDPOINT_ACTIVE);
    assert(TIM1->CCER==0x111U && (TIM1->BDTR&TIM_BDTR_MOE));
    assert(TIM1->CCR1>=600U && TIM1->CCR1<=1200U);
    assert(TIM1->CCR2>=600U && TIM1->CCR2<=1200U);
    assert(TIM1->CCR3>=600U && TIM1->CCR3<=1200U);
    normal_stop();
  }

  /* A short command expires on the normal outer-loop boundary and quiesces. */
  const uint32_t before=motion_endpoint_report.writes;
  send_motion(91U,MOT_CURRENT,30,3U,seq++);
  for(unsigned i=0;i<24U && motion_endpoint_report.writes==before;i++)
    (void)run_frame(true);
  assert(motion_endpoint_report.writes>before);
  assert(motion_endpoint_report.state==ENDPOINT_ACTIVE);
  for(unsigned i=0;i<120U && motion_endpoint_report.state!=ENDPOINT_READY;i++)
  {
    (void)run_frame(true);
  }
  assert(motion_endpoint_report.state==ENDPOINT_READY);
  assert(!(GPIOA->ODR&DRV_OFF_Pin) && !TIM1->CCER && !(TIM1->BDTR&TIM_BDTR_MOE));
  assert(!TIM1->CCR1 && !TIM1->CCR2 && !TIM1->CCR3);
}

static MotionMusicUpload music_init(void)
{
  MotionMusicUpload p={0};
  p.session=92U;p.seq=1U;p.op=1U;p.total=4U;p.end_tick=16U;p.budget=508U;
  p.check=MotionMusic_Check(&p);p.commit=MOTION_MUSIC_COMMIT;
  return p;
}

static MotionMusicUpload music_append(void)
{
  MotionMusicUpload p={0};
  p.session=92U;p.seq=2U;p.op=2U;p.first=0U;p.count=4U;
  p.total=4U;p.end_tick=16U;p.budget=508U;
  p.events[0]=(MotionMusicEventWord){0U,16U,440000U,20U};
  p.events[1]=(MotionMusicEventWord){0U,16U,554365U,20U};
  p.events[2]=(MotionMusicEventWord){0U,16U,659255U,20U};
  p.events[3]=(MotionMusicEventWord){0U,16U,783991U,20U};
  p.check=MotionMusic_Check(&p);p.commit=MOTION_MUSIC_COMMIT;
  return p;
}

static void publish_snapshot(void)
{
  ++motion_snapshot.request;
  for(unsigned i=0;i<4U;i++)MotionEndpoint_Publish();
  assert(motion_snapshot.ack==motion_snapshot.request);
}

static void test_four_voice_music(void)
{
  puts("test_four_voice_music");
  boot_fixture(false,false);
  motion_music_upload=music_init();
  MotionEndpoint_Publish();
  assert(motion_music_upload.commit==0U);
  motion_music_upload=music_append();
  MotionEndpoint_Publish();
  assert(motion_music_upload.commit==0U);
  send_motion(92U,MOT_MUSIC,20,1000U,1U);
  for(unsigned i=0;i<24U && motion_endpoint_report.writes==0U;i++)
    (void)run_frame(true);
  assert(motion_endpoint_report.state==ENDPOINT_ACTIVE);
  assert(motion_endpoint_report.writes>0U);
  /* When music finishes its 200-tick tail, normal runtime stop quiesces PWM. */
  for(unsigned i=0;i<320U && motion_endpoint_report.state!=ENDPOINT_READY;i++)
    (void)run_frame(true);
  assert(motion_endpoint_report.state==ENDPOINT_READY);
  assert(!(GPIOA->ODR&DRV_OFF_Pin) && !TIM1->CCER && !(TIM1->BDTR&TIM_BDTR_MOE));
  assert(!TIM1->CCR1 && !TIM1->CCR2 && !TIM1->CCR3);
  publish_snapshot();
  assert(motion_music_report.state==MOTION_MUSIC_DONE);
  assert(motion_music_report.reserved==0U);
}

static void submit_current(void)
{
  send_motion(93U,MOT_CURRENT,50,1000U,1U);
}

static void assert_fault_shutdown(void)
{
  assert(motion_endpoint_report.state==ENDPOINT_FAULT);
  assert(!(TIM1->BDTR&TIM_BDTR_MOE) && TIM1->CCER==0U);
  assert(TIM1->CCR1==0U && TIM1->CCR2==0U && TIM1->CCR3==0U);
  assert(GPIOA->ODR&DRV_OFF_Pin);
}

static void test_late_apply_and_nfault(void)
{
  puts("test_late_apply_and_nfault");
  boot_fixture(true,false);
  submit_current();
  for(unsigned i=0;i<24U && motion_endpoint_report.state!=ENDPOINT_FAULT;i++)
    (void)run_frame(true);
  assert_fault_shutdown();
  assert(!inject_late_apply && motion_pwm_callback_fault!=0U);
  const uint32_t first_fault=motion_pwm_callback_fault;
  for(unsigned i=0;i<4U;i++)(void)run_frame(false);
  assert(motion_pwm_callback_fault==first_fault);
  assert(motion_endpoint_report.writes==0U);

  boot_fixture(false,true);
  submit_current();
  for(unsigned i=0;i<24U && motion_endpoint_report.state!=ENDPOINT_FAULT;i++)
    (void)run_frame(true);
  assert_fault_shutdown();
  assert(!inject_nfault_apply && !(GPIOA->IDR&DRV_FAULT_Pin));
  assert(motion_pwm_callback_fault!=0U && motion_endpoint_report.writes==0U);
}

static void test_missing_sample_permit_and_revocation(void)
{
  puts("test_missing_sample_permit_and_revocation");
  boot_fixture(false,false);
  /* Consume one slow-loop block without ever granting a sample permit. */
  for(unsigned i=0;i<20U;i++)assert(run_frame(false));
  submit_current();
  for(unsigned i=0;i<20U;i++)assert(run_frame(false)); /* command admission */
  assert(motion_endpoint_report.state==ENDPOINT_READY);
  assert(!run_frame(false)); /* neutral arm refuses without this frame's permit */
  assert_fault_shutdown();
  assert(motion_endpoint_report.writes==0U);
  const uint32_t writes=motion_endpoint_report.writes;
  for(unsigned i=0;i<8U;i++)(void)run_frame(false);
  assert_fault_shutdown();
  assert(motion_endpoint_report.writes==writes); /* Sticky stop cannot revive. */
}

static void test_probe_init_prime_and_neutral_rearm(void)
{
  puts("test_probe_init_prime_and_neutral_rearm");
  RuntimeConfig cfg=runtime_config();
  cfg.encoderless=true;
  boot_fixture_config(&cfg,false,false);
  send_motion(96U,MOT_CURRENT_PROBE,120,500U,1U);

  /* The twentieth input reaches packet admission. The following input owns
   * electrical init at Hi-Z; the next input primes neutral PWM. */
  for(unsigned i=0U;i<20U;i++)assert(run_frame(true));
  assert(motion_endpoint_report.state==ENDPOINT_READY);
  assert(TIM1->CCER==0U && !(TIM1->BDTR&TIM_BDTR_MOE));
  assert(motion_endpoint_report.writes==0U);
  assert(run_frame(true)); /* Separate electrical initialization slot. */
  assert(motion_endpoint_report.state==ENDPOINT_READY);
  assert(TIM1->CCER==0U && !(TIM1->BDTR&TIM_BDTR_MOE));
  assert(motion_endpoint_report.writes==0U);
  assert(run_frame(true)); /* Separate neutral prime/arm slot. */
  assert(motion_endpoint_report.state==ENDPOINT_ACTIVE);
  assert(motion_endpoint_report.writes==0U);
  assert(TIM1->CCR1==900U && TIM1->CCR2==900U && TIM1->CCR3==900U);
  assert(TIM1->CCER==0x111U && (TIM1->BDTR&TIM_BDTR_MOE));

  /* First probe vector applies normally, then its 40-frame window ends.
   * The remaining 200-frame probe gap leaves all phases Hi-Z. */
  assert(run_frame(true));
  assert(motion_endpoint_report.writes==1U);
  for(unsigned i=1U;i<40U;i++)assert(run_frame(true));
  assert(motion_endpoint_report.writes==40U);
  assert(run_frame(true));
  assert(motion_endpoint_report.state==ENDPOINT_READY);
  assert(TIM1->CCER==0U && !(TIM1->BDTR&TIM_BDTR_MOE));
  assert(TIM1->CCR1==0U && TIM1->CCR2==0U && TIM1->CCR3==0U);
  for(unsigned i=0U;i<199U;i++)assert(run_frame(true));
  assert(motion_endpoint_report.state==ENDPOINT_READY);
  assert(motion_endpoint_report.writes==40U);

  /* At vector two, Endpoint arms neutral for one frame and does not apply
   * that vector's computed compare values in the same callback. */
  assert(run_frame(true));
  assert(motion_endpoint_report.state==ENDPOINT_ACTIVE);
  assert(motion_endpoint_report.writes==40U);
  assert(TIM1->CCR1==900U && TIM1->CCR2==900U && TIM1->CCR3==900U);
  assert(TIM1->CCER==0x111U && (TIM1->BDTR&TIM_BDTR_MOE));
}

static void test_packet_sequence_and_ssi_faults(void)
{
  puts("test_packet_sequence_and_ssi_faults");
  boot_fixture(false,false);
  MotionUpload bad={.commit=MOTION_COMMIT,.session=94U,.seq=1U,
    .mode=MOT_CURRENT,.target=50,.duration_ms=1000U,.heartbeat=1U};
  bad.check=MotionMailbox_Check(&bad)^1U;motion_upload=bad;
  for(unsigned i=0;i<24U && motion_endpoint_report.state!=ENDPOINT_FAULT;i++)
    (void)run_frame(true);
  assert_fault_shutdown();
  assert(motion_endpoint_report.writes==0U);

  boot_fixture(false,false);
  send_motion(95U,MOT_CURRENT,50,1000U,1U);
  for(unsigned i=0;i<24U && motion_endpoint_report.writes==0U;i++)
    (void)run_frame(true);
  assert(motion_endpoint_report.writes>0U);
  MotionUpload bad_seq={.commit=MOTION_COMMIT,.session=95U,.seq=3U,
    .mode=MOT_CURRENT,.target=50,.duration_ms=1000U,.heartbeat=1U};
  bad_seq.check=MotionMailbox_Check(&bad_seq);motion_upload=bad_seq;
  for(unsigned i=0;i<24U && motion_endpoint_report.state!=ENDPOINT_FAULT;i++)
    (void)run_frame(true);
  assert_fault_shutdown();
  const uint32_t writes_at_bad_seq_fault=motion_endpoint_report.writes;
  for(unsigned i=0;i<4U;i++)(void)run_frame(false);
  assert(motion_endpoint_report.writes==writes_at_bad_seq_fault);

  boot_fixture(false,false);
  submit_current();
  for(unsigned i=0;i<24U && motion_endpoint_report.writes==0U;i++)
    (void)run_frame(true);
  assert(motion_endpoint_report.writes>0U);
  RuntimeInput bad_ssi=make_input();
  bad_ssi.ssi[2]^=1U;
  begin_sample();
  MotionEndpoint_Publish();
  MotionEndpoint_Step(&bad_ssi);
  assert_fault_shutdown();
  const uint32_t writes=motion_endpoint_report.writes;
  for(unsigned i=0;i<4U;i++)(void)run_frame(false);
  assert(motion_endpoint_report.writes==writes);
}

int main(void)
{
  test_motion_modes_and_timeout();
  test_four_voice_music();
  test_late_apply_and_nfault();
  test_missing_sample_permit_and_revocation();
  test_probe_init_prime_and_neutral_rearm();
  test_packet_sequence_and_ssi_faults();
  puts("PASS: Endpoint/Runtime with production PWM against RAM-backed registers");
  return 0;
}
