#include "motion_export.h"
#include "motion_board.h"
#include "bench_safety.h"
#include "current_sync.h"
#include "motion_cadence.h"
#include "motion_guard.h"
#include "motion_endpoint.h"
#include "motion_pwm.h"
#include <string.h>

extern ADC_HandleTypeDef hadc1;
MOTION_SWDEXPORT volatile MotionCommission motion_installation;
MOTION_SWDEXPORT volatile MotionBoardReport motion_board_report={.version=1};
_Static_assert(sizeof(MotionCommission)==120,"installation ABI");
_Static_assert(sizeof(MotionBoardReport)==64,"board telemetry ABI");

#ifndef MOTION_BOARD_GPIO_SET
#define MOTION_BOARD_GPIO_SET(port,pins) ((port)->BSRR=(pins))
#define MOTION_BOARD_GPIO_CLEAR(port,pins) ((port)->BRR=(pins))
#define MOTION_BOARD_SPIN() __NOP()
#define MOTION_BOARD_READ_ADC() (ADC1->DR & 4095U)
#define MOTION_BOARD_ADC_CLEAR(flags) (ADC1->SR=(uint32_t)~(flags))
#define MOTION_BOARD_TIM_CLEAR(timer,flags) ((timer)->SR=(uint32_t)~(flags))
#endif
#ifndef MOTION_BOARD_RESET_TIM1
#define MOTION_BOARD_RESET_TIM1() do { \
  __HAL_RCC_TIM1_FORCE_RESET(); __DSB(); \
  __HAL_RCC_TIM1_RELEASE_RESET(); __DSB(); \
} while(0)
#endif

enum { BUS_REFRESH_FRAMES=20, BUS_MAX_AGE_US=2000, RELEASE_US=500 };
static RuntimeConfig runtime_config;
static MotionCommission installation;
static MotionCadence cadence;
static MotionGuard guard;
static SyncSamples zero_samples;
static volatile uint32_t tim2_high;
static volatile uint32_t last_main_us;
static uint32_t zero_count,active_seq,last_bus_us,last_capture_us,startup_tick;
static bool owns_control,stream_open,stream_close_pending,runtime_ready,guard_initialized;
static bool bus_pending,bus_dma_claimed,guard_fatal;
static volatile uint32_t bus_dma_raw;

#ifndef MOTION_BOARD_BUS_DMA_RAW
#define MOTION_BOARD_BUS_DMA_RAW bus_dma_raw
#endif
#ifndef MOTION_BOARD_DMA_CLEAR
#define MOTION_BOARD_DMA_CLEAR(flags) (DMA1->IFCR=(flags))
#endif

enum { DMA_BUS_FLAGS=DMA_IFCR_CGIF1, DMA_BUS_ERROR=DMA_ISR_TEIF1,
       DMA_BUS_DONE=DMA_ISR_TCIF1 };
#define MOTION_BUS_DMA_CCR (DMA_CCR_MSIZE_1|DMA_CCR_PSIZE_1|DMA_CCR_PL_1)

static uint32_t timer_us(void)
{
  uint32_t a,b,low,pending;
  do {
    a=tim2_high;low=TIM2->CNT;pending=TIM2->SR&TIM_SR_UIF;b=tim2_high;
  } while(a!=b);
  if(pending && low<0x8000U)a+=0x10000U;
  return a+low;
}

static bool bridge_highz(void)
{
  return !((GPIOA->ODR|GPIOA->IDR)&PWM_UL_Pin) &&
         !((GPIOB->ODR|GPIOB->IDR)&(PWM_VL_Pin|PWM_WL_Pin)) &&
         !(TIM1->BDTR&TIM_BDTR_MOE) && TIM1->CCER==0U &&
         !(TIM1->CCR1|TIM1->CCR2|TIM1->CCR3);
}
static bool isolated(void)
{
  return __HAL_RCC_GPIOA_IS_CLK_ENABLED() && __HAL_RCC_GPIOB_IS_CLK_ENABLED() &&
         __HAL_RCC_TIM1_IS_CLK_ENABLED() && bridge_highz() &&
         (GPIOA->ODR&DRV_OFF_Pin) && (GPIOA->IDR&DRV_OFF_Pin) &&
         !(TIM1->CR1&TIM_CR1_CEN);
}
static bool running_highz(void)
{
  return bridge_highz() && !(GPIOA->ODR&DRV_OFF_Pin) &&
         !(GPIOA->IDR&DRV_OFF_Pin);
}
static bool dma_channel1_available(void)
{
  if(bus_dma_claimed)return true;
  __HAL_RCC_DMA1_CLK_ENABLE();
  return !DMA1_Channel1->CCR && !DMA1_Channel1->CNDTR &&
         !DMA1_Channel1->CPAR && !DMA1_Channel1->CMAR;
}
static bool watchdog_ok(const IWDG_HandleTypeDef *w)
{
  return w && w->Instance==IWDG && w->Init.Prescaler==IWDG_PRESCALER_64 &&
         w->Init.Reload==624U && IWDG->SR==0U && IWDG->PR==4U && IWDG->RLR==624U &&
         (RCC->CSR&RCC_CSR_LSIRDY) &&
         !(DBGMCU->CR&(DBGMCU_CR_DBG_IWDG_STOP|DBGMCU_CR_DBG_TIM2_STOP|DBGMCU_CR_DBG_TIM3_STOP|DBGMCU_CR_DBG_TIM1_STOP));
}
static void stop_sampling(void)
{
  CLEAR_BIT(ADC1->CR1,ADC_CR1_JEOCIE);
  CLEAR_BIT(ADC1->CR2,ADC_CR2_JEXTTRIG|ADC_CR2_DMA);
  if(bus_dma_claimed)
  {
    DMA1_Channel1->CCR=0U;
    DMA1_Channel1->CNDTR=0U;
    DMA1_Channel1->CPAR=0U;
    DMA1_Channel1->CMAR=0U;
    MOTION_BOARD_DMA_CLEAR(DMA_BUS_FLAGS);
    bus_dma_claimed=false;
  }
  bus_pending=false;
  if(__HAL_RCC_TIM2_IS_CLK_ENABLED())CLEAR_BIT(TIM2->DIER,TIM_DIER_CC1IE);
  /* Establish the off predicate before DRV_OFF creates an EXTI falling edge. */
  MOTION_BOARD_GPIO_CLEAR(GPIOA,PWM_UL_Pin);
  MOTION_BOARD_GPIO_CLEAR(GPIOB,PWM_VL_Pin|PWM_WL_Pin);
  CLEAR_BIT(TIM1->BDTR,TIM_BDTR_MOE);
  TIM1->CCER=0;CLEAR_BIT(TIM1->CR1,TIM_CR1_CEN);
  TIM1->CCR1=TIM1->CCR2=TIM1->CCR3=0;
  Drive_ForceOff();
}
static void set_fault(uint32_t code)
{
  const uint32_t mask=__get_PRIMASK();
  __disable_irq();
  if(motion_board_report.state==MOTION_BOARD_FAULT)
  {if(!mask)__enable_irq();return;}
  /* Publish the terminal state before DRV_OFF creates its expected nFAULT edge. */
  motion_board_report.fault=code;
  motion_board_report.state=MOTION_BOARD_FAULT;
  if(!mask)__enable_irq();
  stop_sampling();
  MotionEndpoint_Stop();
  MotionPwm_Fault();
  stream_close_pending=stream_open; /* HAL/SPI cleanup belongs to main, never ISR. */
}

static bool regular_average(unsigned channel,uint32_t *out)
{
  uint32_t sum=0;
  ADC1->SQR3=channel;
  for(unsigned i=0;i<17;i++)
  {
    MOTION_BOARD_ADC_CLEAR(ADC_SR_EOC);
    SET_BIT(ADC1->CR2,ADC_CR2_SWSTART);
    unsigned budget=6000;
    while(!(ADC1->SR&ADC_SR_EOC))
    {
      if(!--budget)return false;
      MOTION_BOARD_SPIN();
    }
    uint32_t raw=MOTION_BOARD_READ_ADC();
    if(i)sum+=raw;
  }
  *out=(sum+8U)/16U;
  return true;
}
static bool read_supply(void)
{
  if(HAL_ADCEx_Calibration_Start(&hadc1)!=HAL_OK)return false;
  ADC1->CR1=0;
  ADC1->SMPR1|=7U<<21;
  ADC1->SMPR2|=0xfffU;
  ADC1->CR2=ADC_CR2_EXTSEL|ADC_CR2_EXTTRIG|ADC_CR2_TSVREFE|ADC_CR2_ADON;
  HAL_Delay(1);
  uint32_t bus,ref;
  if(!regular_average(3,&bus)||!regular_average(17,&ref)||!ref)return false;
  motion_board_report.vbat_raw=bus;motion_board_report.vref_raw=ref;
  motion_board_report.vdda_mv=(1200U*4095U+ref/2U)/ref;
  motion_board_report.vbat_mv=(1200U*13U*bus+ref/2U)/ref;
  return motion_board_report.vdda_mv>=3000U && motion_board_report.vdda_mv<=3550U &&
         motion_board_report.vbat_mv>=installation.bus_min_mv &&
         motion_board_report.vbat_mv<=installation.bus_max_mv &&
         motion_board_report.vdda_mv>=installation.vdda_mv*95U/100U &&
         motion_board_report.vdda_mv<=installation.vdda_mv*105U/100U;
}
static bool copy_installation(void)
{
  MotionCommission a,b;
  const volatile unsigned char *src=(const volatile unsigned char *)&motion_installation;
  unsigned char *pa=(unsigned char *)&a,*pb=(unsigned char *)&b;
  for(unsigned i=0;i<sizeof a;i++)pa[i]=src[i];
  __DMB();
  for(unsigned i=0;i<sizeof b;i++)pb[i]=src[i];
  if(memcmp(&a,&b,sizeof a))return false;
  installation=a;
  return MotionCommission_Config(&installation,&runtime_config);
}
static void encoderless_defaults(void)
{
  /* Explicit experimental path: limits are design parameters, ADC offsets
   * are measured below. No sensor/electrical-zero commissioning bits are set. */
  installation=(MotionCommission){.vdda_mv=3300,.bus_min_mv=6900,.bus_max_mv=8400};
  runtime_config=(RuntimeConfig){.encoderless=true,
    .adc={3300,300,{2048,2048,2048},1},
    .foc={.pole_pairs=1,.direction=1,.max_delta_count=128,
          .min_bus_mv=6900,.max_bus_mv=8400,.max_current_ma=150,.max_residual_ma=30,
          .max_voltage_mv=400,.guard_ticks=90,.kp_q12=2458,.ki_step_q12=512},
    .motion={100,3000,10000,12000,10000,-100000,100000,100,3000,4096,512,4}};
}
static void configure_timers(void)
{
  HAL_NVIC_DisableIRQ(TIM2_IRQn);
  __HAL_RCC_TIM2_CLK_ENABLE();
  TIM2->CR1=0;TIM2->DIER=0;tim2_high=0;
  TIM2->PSC=71;TIM2->ARR=65535;TIM2->CNT=0;
  TIM2->EGR=TIM_EGR_UG;TIM2->SR=0;
  HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
  HAL_NVIC_SetPriority(TIM2_IRQn,0,0);
  TIM2->DIER=TIM_DIER_UIE;TIM2->CR1=TIM_CR1_CEN;
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
  __HAL_RCC_TIM3_CLK_ENABLE();
  TIM3->CR1=0;TIM3->PSC=0;TIM3->ARR=65535;TIM3->CNT=0;
  TIM3->EGR=TIM_EGR_UG;TIM3->SR=0;TIM3->DIER=0;TIM3->CR1=TIM_CR1_CEN;
}
static bool configure_sampling(void)
{
  if(!isolated())return false;
  /* ADC1 regular conversions own DMA1 channel 1 in this board configuration.
   * One 32-bit word transfer per bus sample carries freshness independently of
   * ADC_SR_EOC, which is shared by regular and injected conversions. */
  __HAL_RCC_DMA1_CLK_ENABLE();
  if(!bus_dma_claimed &&
     (DMA1_Channel1->CCR || DMA1_Channel1->CNDTR ||
      DMA1_Channel1->CPAR || DMA1_Channel1->CMAR))return false;
  DMA1_Channel1->CCR=0U;
  MOTION_BOARD_DMA_CLEAR(DMA_BUS_FLAGS);
  DMA1_Channel1->CPAR=(uint32_t)(uintptr_t)&ADC1->DR;
  DMA1_Channel1->CMAR=(uint32_t)(uintptr_t)&MOTION_BOARD_BUS_DMA_RAW;
  DMA1_Channel1->CNDTR=1U;
  DMA1_Channel1->CCR=MOTION_BUS_DMA_CCR;
  bus_dma_claimed=true;
  /* UM1850 TIM initialization note: DIR is read-only in center alignment.
   * Calibration stops while counting down. Reset only the inhibited TIM1
   * peripheral before rebuilding its configuration and repetition phase. */
  MOTION_BOARD_RESET_TIM1();
  if(TIM1->CR1&(TIM_CR1_CEN|TIM_CR1_CMS|TIM_CR1_DIR))return false;
  const uint32_t map=AFIO->MAPR;
  AFIO->MAPR=(map&~(AFIO_MAPR_SWJ_CFG|AFIO_MAPR_TIM1_REMAP)) |
              AFIO_MAPR_SWJ_CFG_JTAGDISABLE|AFIO_MAPR_TIM1_REMAP_PARTIALREMAP;
  MODIFY_REG(GPIOA->CRH,0xfffU,0xbbbU);
  TIM1->CR1=TIM_CR1_CMS_0|TIM_CR1_ARPE;TIM1->SMCR=0;
  TIM1->PSC=0;TIM1->ARR=MINI_FOC_ARR;TIM1->RCR=0;TIM1->CNT=0;
  TIM1->CCER=0;TIM1->CCR1=TIM1->CCR2=TIM1->CCR3=0;TIM1->CCR4=MINI_FOC_CC4;
  TIM1->CCMR1=TIM_OCMODE_PWM1|TIM_CCMR1_OC1PE|(TIM_OCMODE_PWM1<<8)|TIM_CCMR1_OC2PE;
  TIM1->CCMR2=TIM_OCMODE_PWM1|TIM_CCMR2_OC3PE|(TIM_OCMODE_PWM1<<8);
  TIM1->CR2=TIM_TRGO_OC4REF;TIM1->BDTR=TIM_BDTR_BKE;TIM1->DIER=0;
  TIM1->SR=0;TIM1->EGR=TIM_EGR_UG;
  unsigned wait=256;
  while(!(TIM1->SR&TIM_SR_UIF))
  {
    if(!--wait)return false;
    MOTION_BOARD_SPIN();
  }
  TIM1->RCR=1;TIM1->SR=0;
  ADC1->CR1=ADC_CR1_SCAN;
  const uint32_t sample=ADC_SAMPLETIME_7CYCLES_5;
  ADC1->SMPR2=(ADC1->SMPR2&~0xfffU)|sample|(sample<<3)|(sample<<6)|
                (ADC_SAMPLETIME_71CYCLES_5<<9);
  ADC1->JSQR=(2U<<ADC_JSQR_JL_Pos)|(1U<<ADC_JSQR_JSQ3_Pos)|(2U<<ADC_JSQR_JSQ4_Pos);
  ADC1->SQR1=0;ADC1->SQR2=0;ADC1->SQR3=3;
  ADC1->CR2=ADC_CR2_ADON|ADC_CR2_TSVREFE|ADC_CR2_EXTSEL|ADC_CR2_EXTTRIG |
              ADC_EXTERNALTRIGINJECCONV_T1_TRGO|ADC_CR2_JEXTTRIG|ADC_CR2_DMA;
  HAL_Delay(1);
  ADC1->SR=0;
  HAL_NVIC_ClearPendingIRQ(ADC1_2_IRQn);
  return isolated();
}
/* Both calibration and runtime enter from verified inhibited hardware. No
 * output pin can be enabled here; only the endpoint's commissioned arm can. */
static bool start_stream(MotionBoardState next)
{
  configure_timers();
  if(!configure_sampling())return false;
  if(!runtime_config.encoderless || runtime_config.sensor_tracking)
  {
    if(MiniSpi_StreamBegin()!=MINI_SPI_OK)return false;
    stream_open=true;
  }
  const uint32_t start=timer_us();
  MOTION_BOARD_GPIO_CLEAR(GPIOA,DRV_OFF_Pin);
  unsigned budget=100000;
  while(timer_us()-start<RELEASE_US)
  {
    if(!--budget || !running_highz() || motion_board_report.state==MOTION_BOARD_FAULT)return false;
    MOTION_BOARD_SPIN();
  }
  if(!(GPIOA->IDR&DRV_FAULT_Pin) || !running_highz())return false;
  /* BIF while DRV_OFF was high is expected. MOE is still zero. */
  TIM1->SR=0;ADC1->SR=0;
  memset(&cadence,0,sizeof cadence);
  last_bus_us=last_capture_us=timer_us();
  bus_pending=false;
  motion_board_report.last_frame_us=last_capture_us;
  last_main_us=last_capture_us;
  MotionGuard_Init(&guard,last_capture_us,HAL_GetTick(),motion_board_report.frames);
  guard_initialized=true;
  TIM2->CCR1=(uint16_t)(TIM2->CNT+200U);
  MOTION_BOARD_TIM_CLEAR(TIM2,TIM_SR_CC1IF);
  TIM2->DIER|=TIM_DIER_CC1IE;
  motion_board_report.state=next;
  ADC1->CR1|=ADC_CR1_JEOCIE;
  TIM1->CR1|=TIM_CR1_CEN;
  return motion_board_report.state==next && (GPIOA->IDR&DRV_FAULT_Pin);
}
static bool validate_calibration(void)
{
  SyncStats stats;
  SyncState result=CurrentStats_Analyze(&zero_samples,&stats);
  motion_board_report.calibration_state=result;
  if(result!=SYNC_PASS)return false;
  for(unsigned i=0;i<3;i++)
  {
    int d=(int)stats.zero[i]-runtime_config.adc.zero[i];
    if(d< -48 || d>48)return false;
    runtime_config.adc.zero[i]=(uint16_t)stats.zero[i];
  }
  /* VREFINT is a nominal estimate; the commissioned gain remains explicit. */
  runtime_config.adc.vdda_mv=(uint16_t)motion_board_report.vdda_mv;
  runtime_config.calibration_valid=true;
  return true;
}
static bool sampling_health(uint32_t state)
{
  if(!__HAL_RCC_TIM2_IS_CLK_ENABLED() || !__HAL_RCC_TIM3_IS_CLK_ENABLED() ||
     !(TIM1->CR1&TIM_CR1_CEN) || TIM1->ARR!=MINI_FOC_ARR || TIM1->PSC || TIM1->RCR!=1U ||
     TIM1->CCR4!=MINI_FOC_CC4 || TIM3->PSC || TIM3->ARR!=65535U ||
     !(TIM3->CR1&TIM_CR1_CEN) || TIM2->PSC!=71U || TIM2->ARR!=65535U ||
     !(TIM2->CR1&TIM_CR1_CEN) || !(TIM2->DIER&TIM_DIER_CC1IE) ||
     !(ADC1->CR1&ADC_CR1_JEOCIE) || !(ADC1->CR2&ADC_CR2_JEXTTRIG) ||
     !(ADC1->CR2&ADC_CR2_DMA) || !__HAL_RCC_DMA1_IS_CLK_ENABLED() ||
     (ADC1->CR2&ADC_CR2_JEXTSEL)!=ADC_EXTERNALTRIGINJECCONV_T1_TRGO ||
     ADC1->JSQR!=((2U<<ADC_JSQR_JL_Pos)|(1U<<ADC_JSQR_JSQ3_Pos)|(2U<<ADC_JSQR_JSQ4_Pos)) ||
     (GPIOA->ODR&DRV_OFF_Pin) || (GPIOA->IDR&DRV_OFF_Pin) ||
     !(GPIOA->IDR&DRV_FAULT_Pin))return false;
  if(state==MOTION_BOARD_ZERO_CAPTURE || motion_endpoint_report.state==ENDPOINT_READY)
    return bridge_highz();
  return motion_endpoint_report.state==ENDPOINT_ACTIVE &&
         (TIM1->BDTR&(TIM_BDTR_MOE|TIM_BDTR_BKE|TIM_BDTR_BKP|TIM_BDTR_AOE))==
           (TIM_BDTR_MOE|TIM_BDTR_BKE) && TIM1->CCER==0x111U &&
         (GPIOA->ODR&PWM_UL_Pin) && (GPIOA->IDR&PWM_UL_Pin) &&
         ((GPIOB->ODR&GPIOB->IDR)&(PWM_VL_Pin|PWM_WL_Pin))==(PWM_VL_Pin|PWM_WL_Pin);
}
void MotionBoard_Init(void)
{
  Drive_ForceOff();
  bus_pending=bus_dma_claimed=false;bus_dma_raw=0U;
  owns_control=stream_open=stream_close_pending=runtime_ready=guard_initialized=guard_fatal=false;
  motion_installation=(MotionCommission){0};
  motion_board_report=(MotionBoardReport){.version=1,.state=MOTION_BOARD_IDLE};
}
bool MotionBoard_OwnsControl(void){return owns_control;}
void MotionBoard_Poll(IWDG_HandleTypeDef *watchdog,uint32_t now_ms)
{
  MotionEndpoint_Publish(); /* One bounded telemetry group, never in ADC IRQ. */
  if(!owns_control)
  {
    uint32_t request=motion_board_report.request;
    if(request!=MOTION_BOARD_REQUEST && request!=MOTION_BOARD_ENCODERLESS_REQUEST &&
       request!=MOTION_BOARD_SENSOR_CAL_REQUEST)return;
    motion_board_report.request=0;
    owns_control=true;startup_tick=now_ms;
    motion_board_report.state=MOTION_BOARD_PRECHECK;
    if(!BenchSafety_DiagnosticsAllowed(now_ms) || !isolated() || SystemCoreClock!=72000000U ||
       HAL_RCC_GetPCLK1Freq()!=36000000U || HAL_RCC_GetPCLK2Freq()!=72000000U ||
       HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_ADC)!=12000000U ||
       __get_PRIMASK() || __get_BASEPRI() || __get_FAULTMASK())
    {set_fault(1);return;}
    if(!dma_channel1_available()){set_fault(22);return;}
    if(!watchdog_ok(watchdog)){set_fault(2);return;}
    if(request==MOTION_BOARD_ENCODERLESS_REQUEST || request==MOTION_BOARD_SENSOR_CAL_REQUEST)
      encoderless_defaults();
    else if(!copy_installation()){set_fault(3);return;}
    if(request==MOTION_BOARD_SENSOR_CAL_REQUEST)runtime_config.sensor_tracking=true;
    if(!read_supply()){set_fault(4);return;}
    uint32_t before[9],after[9];
    MiniSpiResult spi=MiniSpi_SyncDriver(before,after);
    motion_board_report.spi_result=spi;
    if(spi!=MINI_SPI_OK || motion_board_report.state==MOTION_BOARD_FAULT){set_fault(5);return;}
    zero_count=0;
    if(!start_stream(MOTION_BOARD_ZERO_CAPTURE)){set_fault(6);return;}
    return;
  }
  uint32_t state=motion_board_report.state;
  if((state==MOTION_BOARD_ZERO_CAPTURE || state==MOTION_BOARD_ZERO_ANALYZE) &&
      now_ms-startup_tick>=100U)
  {set_fault(20);return;}
  if(state==MOTION_BOARD_ZERO_ANALYZE)
  {
    if(stream_open)
    {
      MiniSpiResult rc=MiniSpi_StreamEnd();stream_open=false;
      motion_board_report.spi_result=rc;
      if(rc!=MINI_SPI_OK){set_fault(7);return;}
    }
    if(!validate_calibration()){set_fault(8);return;}
    const MotionActuator *actuator=MotionPwm_Bind(true);
    if(!MotionEndpoint_Init(&runtime_config,actuator,true)){set_fault(8);return;}
    runtime_ready=true;active_seq=0;
    if(!start_stream(MOTION_BOARD_ACTIVE)){set_fault(6);return;}
    return;
  }
  if(state==MOTION_BOARD_FAULT)
  {
    if(stream_close_pending)
    {
      motion_board_report.spi_result=MiniSpi_StreamEnd();
      stream_open=stream_close_pending=false;
    }
    if(runtime_ready){MotionEndpoint_Step(NULL);runtime_ready=false;}
    /* If startup failed before TIM2 existed, M1 continues inhibited supervision. */
    if(!guard_initialized)
    {
      if(isolated())BenchSafety_Poll(watchdog,now_ms);
      return;
    }
  }
  if(guard_fatal)return;
  const uint32_t frames=motion_board_report.frames,last=motion_board_report.last_frame_us;
  const uint32_t generation=motion_report.generation;
  const bool enabled=state==MOTION_BOARD_ACTIVE || state==MOTION_BOARD_ZERO_CAPTURE;
  const bool healthy=enabled ? sampling_health(state) : isolated();
  const uint32_t now=timer_us();
  if(frames!=motion_board_report.frames || state!=motion_board_report.state ||
     generation!=motion_report.generation || (generation&1U))return;
  MotionGuardDecision decision=MotionGuard_Poll(&guard,now,now_ms,frames,last,enabled,
                                               healthy,watchdog_ok(watchdog),!enabled && isolated());
  if(decision==MOTION_GUARD_TRIP)
  {
    guard_fatal=true;motion_board_report.guard_fault=guard.fault;
    set_fault(9);return;
  }
  last_main_us=now;
  if(decision==MOTION_GUARD_FEED && HAL_IWDG_Refresh(watchdog)!=HAL_OK)
  {guard_fatal=true;set_fault(9);}
}
static bool refresh_deadline(uint32_t now)
{
  if(TIM2->SR&TIM_SR_CC1IF){set_fault(15);return false;}
  motion_board_report.last_frame_us=now;
  TIM2->CCR1=(uint16_t)(TIM2->CNT+200U);
  return true;
}
static void service_bus_dma(uint32_t now)
{
  if(!bus_pending)return;
  const uint32_t flags=DMA1->ISR;
  if(flags&DMA_BUS_ERROR)
  {
    set_fault(22U);
    return;
  }
  if(flags&DMA_BUS_DONE)
  {
    if(DMA1_Channel1->CNDTR!=0U ||
       (DMA1_Channel1->CCR&~DMA_CCR_EN)!=MOTION_BUS_DMA_CCR ||
       DMA1_Channel1->CPAR!=(uint32_t)(uintptr_t)&ADC1->DR ||
       DMA1_Channel1->CMAR!=(uint32_t)(uintptr_t)&MOTION_BOARD_BUS_DMA_RAW)
    {
      set_fault(22U);
      return;
    }
    CLEAR_BIT(DMA1_Channel1->CCR,DMA_CCR_EN);
    const uint32_t value=MOTION_BOARD_BUS_DMA_RAW;
    if(value>4095U)
    {
      set_fault(22U);
      return;
    }
    motion_board_report.vbat_raw=value;
    last_bus_us=now;
    motion_board_report.vbat_mv=(value*runtime_config.adc.vdda_mv*13U+2047U)/4095U;
    bus_pending=false;
    MOTION_BOARD_DMA_CLEAR(DMA_BUS_FLAGS);
  }
}
static void start_bus_dma(void)
{
  /* Clearing EOC discards any earlier conversion status. DMA TC below is the
   * only event that publishes a new bus reading. */
  MOTION_BOARD_ADC_CLEAR(ADC_SR_EOC);
  MOTION_BOARD_DMA_CLEAR(DMA_BUS_FLAGS);
  ADC1->SQR3=3U;
  DMA1_Channel1->CNDTR=1U;
  DMA1_Channel1->CCR|=DMA_CCR_EN;
  bus_pending=true;
  SET_BIT(ADC1->CR2,ADC_CR2_SWSTART);
}
void MotionBoard_AdcIRQ(void)
{
  if(!(ADC1->SR&ADC_SR_JEOC))return;
  const uint16_t entry=(uint16_t)TIM3->CNT;
  const uint32_t now=timer_us(),phase=TIM1->CNT;
  const bool down=(TIM1->CR1&TIM_CR1_DIR)!=0,update=(TIM1->SR&TIM_SR_UIF)!=0;
  const uint16_t raw[3]={(uint16_t)ADC1->JDR1,(uint16_t)ADC1->JDR2,(uint16_t)ADC1->JDR3};
  const uint32_t state=motion_board_report.state;
  MOTION_BOARD_ADC_CLEAR(ADC_SR_JEOC);
  service_bus_dma(now);
  if(motion_board_report.state==MOTION_BOARD_FAULT)return;
  if(state!=MOTION_BOARD_ZERO_CAPTURE && state!=MOTION_BOARD_ACTIVE)return;
  /* Start immediately after clearing this injected completion. This leaves
   * the regular conversion most of the 50 us frame to finish before the next
   * injected sequence can share ADC_SR_EOC. */
  if(state==MOTION_BOARD_ACTIVE && !bus_pending && ((active_seq+1U)%BUS_REFRESH_FRAMES)==0U)
    start_bus_dma();
  const bool previous=cadence.seen;
  if(!MotionCadence_Begin(&cadence,entry,true,down,update,phase) ||
     (previous && (now-last_capture_us<48U || now-last_capture_us>52U)))
  {set_fault(11);return;}
  last_capture_us=now;
  if(state==MOTION_BOARD_ZERO_CAPTURE)
  {
    if(zero_count>=SYNC_COUNT || !running_highz() || !(GPIOA->IDR&DRV_FAULT_Pin))
    {set_fault(10);return;}
    for(unsigned i=0;i<3;i++)zero_samples.uvw[zero_count][i]=raw[i];
    zero_samples.time_us[zero_count]=(uint16_t)now;
    zero_samples.timer[zero_count]=(uint16_t)(phase|0x8000U);
    MOTION_BOARD_TIM_CLEAR(TIM1,TIM_SR_UIF);
    if(!MotionCadence_End(&cadence,(uint16_t)TIM3->CNT,
          (TIM1->SR&TIM_SR_UIF)!=0,(ADC1->SR&ADC_SR_JEOC)!=0)){set_fault(11);return;}
    motion_board_report.frames=++zero_count;
    if(!refresh_deadline(now))return;
    if(zero_count==SYNC_COUNT)
    {
      motion_board_report.state=MOTION_BOARD_ZERO_ANALYZE;
      stop_sampling(); /* Main owns SPI release, statistics, and second preparation. */
    }
    return;
  }
  if(now-last_bus_us>BUS_MAX_AGE_US ||
     motion_board_report.vbat_mv<runtime_config.foc.min_bus_mv ||
     motion_board_report.vbat_mv>runtime_config.foc.max_bus_mv)
  {set_fault(18);return;}
  if(!MotionPwm_SampleBeginAt(entry,(uint16_t)phase,down,update) ||
     !MotionPwm_SetDeadline(entry,(uint16_t)cadence.budget)){set_fault(11);return;}
  uint8_t ssi[3]={0};
  if(!runtime_config.encoderless || runtime_config.sensor_tracking)
  {
    MiniSpiResult spi=MiniSpi_StreamRead(ssi);
    if(spi!=MINI_SPI_OK){motion_board_report.spi_result=spi;set_fault(12);return;}
  }
  ++active_seq;
  RuntimeInput input={.seq=active_seq,.time_us=active_seq*50U,
    .adc={raw[0],raw[1],raw[2],(uint16_t)motion_board_report.vbat_raw},
    .ssi={ssi[0],ssi[1],ssi[2]},.fresh=true,.driver_ok=true,.calibration_valid=true,
    .ssi_idle_high=true}; /* MiniSpi_StreamRead verified the deselected bus. */
  MotionEndpoint_Step(&input);
  const bool frame_complete=MotionPwm_FrameComplete();
  const uint16_t finish=(uint16_t)TIM3->CNT;
  if(motion_endpoint_report.state==ENDPOINT_FAULT ||
     !MotionCadence_EndCommitted(&cadence,finish,
          (TIM1->SR&TIM_SR_UIF)!=0,(ADC1->SR&ADC_SR_JEOC)!=0,frame_complete))
  {motion_board_report.max_cycles=cadence.max_body;set_fault(13);return;}
  ++motion_board_report.frames;
  motion_board_report.max_cycles=cadence.max_body;
  motion_board_report.cadence_min=cadence.min_period;
  motion_board_report.cadence_max=cadence.max_period;
  refresh_deadline(now);
}
void MotionBoard_FaultIRQ(void)
{
  /* DRV_OFF asserts nFAULT on this board. Ignore only a verified inhibited
   * condition; all falling edges while sampling or armed remain fatal. */
  if(isolated() && (motion_board_report.state!=MOTION_BOARD_ACTIVE) &&
       motion_board_report.state!=MOTION_BOARD_ZERO_CAPTURE)return;
  if(owns_control)
    /* Any latched PWM protection path precedes its DRV_OFF-induced nFAULT
     * edge. The edge is secondary to that PWM/cadence failure (code 13). */
    set_fault(MotionPwm_FaultLatched() || motion_endpoint_report.state==ENDPOINT_FAULT ? 13U : 14U);
  else BenchSafety_DriverFault();
}
void MotionBoard_TimerIRQ(void)
{
  const uint32_t sr=TIM2->SR;
  if(sr&TIM_SR_UIF)
  {
    MOTION_BOARD_TIM_CLEAR(TIM2,TIM_SR_UIF);tim2_high+=0x10000U;
    if((motion_board_report.state==MOTION_BOARD_ACTIVE ||
        motion_board_report.state==MOTION_BOARD_ZERO_CAPTURE) &&
        timer_us()-last_main_us>=200000U)set_fault(21);
  }
  if((sr&TIM_SR_CC1IF) && (TIM2->DIER&TIM_DIER_CC1IE))
  {
    MOTION_BOARD_TIM_CLEAR(TIM2,TIM_SR_CC1IF);
    set_fault(15); /* Never re-arm an expired compare, including late ADC entry. */
  }
}
