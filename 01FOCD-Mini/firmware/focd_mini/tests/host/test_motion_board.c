/* Execute the production board scheduler, endpoint and PWM callbacks against
 * RAM-backed STM32 registers. This does not measure physical timing or pins. */
#undef NDEBUG
#include <assert.h>
#include <string.h>
#include "motion_board.h"
#include "bench_safety.h"
#include "motion_endpoint.h"

static GPIO_TypeDef gpio_a,gpio_b;
static TIM_TypeDef timer1,timer2,timer3;
static ADC_TypeDef adc1;
#if defined(FOCD_MOTION_RECITAL) || defined(FOCD_SERVO_PAIRED_ADC)
static ADC_TypeDef adc2;
#ifdef FOCD_SERVO_PAIRED_ADC
static unsigned injected_rank;
static int injected_offset;
#endif
#undef ADC2
#define ADC2 (&adc2)
#endif
static DMA_TypeDef dma1;
static DMA_Channel_TypeDef dma1_channel1;
static RCC_TypeDef rcc;
static AFIO_TypeDef afio;
static IWDG_TypeDef iwdg;
static DBGMCU_TypeDef debug_regs;
static uint32_t ticks,total_us,feeds,closes,timer_resets;
static bool irq_context,release_fault,encoder_fault,bus_stalled,bus_delay;
static uint16_t calibration_raw[3]={2048U,2048U,2048U};
static uint32_t mock_primask;
static volatile uint32_t dma_bus_raw;
static bool preempt_on_tim2_clock;
static bool bus_complete_in_ssi;
static uint8_t mock_field_flags;
static uint16_t supply_input_raw,dma_input_raw;
static void frame(uint32_t gap);
static bool mock_tim2_clock_enabled(void);
uint32_t SystemCoreClock=72000000;
ADC_HandleTypeDef hadc1;

#undef GPIOA
#undef GPIOB
#undef TIM1
#undef TIM2
#undef TIM3
#undef ADC1
#undef DMA1
#undef DMA1_Channel1
#undef RCC
#undef AFIO
#undef IWDG
#undef DBGMCU
#define GPIOA (&gpio_a)
#define GPIOB (&gpio_b)
#define TIM1 (&timer1)
#define TIM2 (&timer2)
#define TIM3 (&timer3)
#define ADC1 (&adc1)
#define DMA1 (&dma1)
#define DMA1_Channel1 (&dma1_channel1)
#define RCC (&rcc)
#define AFIO (&afio)
#define IWDG (&iwdg)
#define DBGMCU (&debug_regs)
#define __DMB() ((void)0)
#define __DSB() ((void)0)
#define __get_PRIMASK() 0
#define __get_BASEPRI() 0
#define __get_FAULTMASK() 0

static void pin_set(GPIO_TypeDef *port,uint32_t pins)
{
  port->ODR|=pins;port->IDR|=pins;
  if(port==GPIOA && (pins&DRV_OFF_Pin))
  {
    bool falling=(port->IDR&DRV_FAULT_Pin)!=0;
    port->IDR&=~DRV_FAULT_Pin;
    if(falling)MotionBoard_FaultIRQ();
  }
}
static void pin_clear(GPIO_TypeDef *port,uint32_t pins)
{
  port->ODR&=~pins;port->IDR&=~pins;
  if(port==GPIOA && (pins&DRV_OFF_Pin) && !release_fault)port->IDR|=DRV_FAULT_Pin;
}
static void advance(uint32_t us)
{
  total_us+=us;ticks=total_us/1000;
  if(TIM3->CR1&TIM_CR1_CEN)TIM3->CNT=(uint16_t)(TIM3->CNT+us*72U);
  if(TIM2->CR1&TIM_CR1_CEN)
  {
    uint16_t old=(uint16_t)TIM2->CNT;
    uint32_t sum=old+us;
    uint16_t gap=(uint16_t)(TIM2->CCR1-old);
    TIM2->CNT=(uint16_t)sum;
    if(sum>65535U)TIM2->SR|=TIM_SR_UIF;
    if((TIM2->DIER&TIM_DIER_CC1IE) && gap && us>=gap)TIM2->SR|=TIM_SR_CC1IF;
    if(TIM2->SR & TIM2->DIER & (TIM_SR_UIF|TIM_SR_CC1IF))
    {bool prior=irq_context;irq_context=true;MotionBoard_TimerIRQ();irq_context=prior;}
  }
}
static void complete_regular(void)
{
  if((ADC1->CR2&ADC_CR2_SWSTART) && !bus_stalled)
  {
    uint16_t value=ADC1->SQR3==17U?1489U:supply_input_raw;
    ADC1->DR=bus_delay?1512U:value;
    ADC1->SR|=ADC_SR_EOC;
    if((DMA1_Channel1->CCR&DMA_CCR_EN) && !bus_delay)
    {
      dma_bus_raw=dma_input_raw;
      DMA1->ISR|=DMA_ISR_TCIF1;
      DMA1_Channel1->CNDTR=0U;
      ADC1->CR2&=~ADC_CR2_SWSTART;
    }
  }
}
static void spin(void)
{
#if defined(FOCD_MOTION_RECITAL) || defined(FOCD_SERVO_PAIRED_ADC)
  ADC2->CR2&=~(ADC_CR2_RSTCAL|ADC_CR2_CAL);
#endif
  advance(1);
  if(TIM1->EGR&TIM_EGR_UG){TIM1->SR|=TIM_SR_UIF;TIM1->EGR=0;}
  complete_regular();
}
static uint32_t read_adc(void)
{
  uint32_t raw=ADC1->DR;
  ADC1->SR&=~ADC_SR_EOC;ADC1->CR2&=~ADC_CR2_SWSTART;
  return raw;
}
static void reset_tim1(void)
{
  /* The timer reset, unlike a CR1 write, clears a center-aligned DIR latch. */
  assert((GPIOA->ODR&DRV_OFF_Pin) && !(GPIOA->ODR&PWM_UL_Pin));
  assert(!(GPIOB->ODR&(PWM_VL_Pin|PWM_WL_Pin)));
  assert(!(TIM1->BDTR&TIM_BDTR_MOE) && !TIM1->CCER && !(TIM1->CR1&TIM_CR1_CEN));
  *TIM1=(TIM_TypeDef){.ARR=65535};++timer_resets;
}
#define MOTION_GPIO_SET(port,pins) pin_set(port,pins)
#define MOTION_GPIO_CLEAR(port,pins) pin_clear(port,pins)
#define MOTION_TIM1_CLEAR_UIF() (TIM1->SR&=~TIM_SR_UIF)
#define MOTION_BOARD_GPIO_SET(port,pins) pin_set(port,pins)
#define MOTION_BOARD_GPIO_CLEAR(port,pins) pin_clear(port,pins)
#define MOTION_BOARD_SPIN() spin()
#define MOTION_BOARD_READ_ADC() read_adc()
#define MOTION_BOARD_ADC_CLEAR(flags) (ADC1->SR&=~(flags))
#define MOTION_BOARD_TIM_CLEAR(timer,flags) ((timer)->SR&=~(flags))
#define MOTION_BOARD_DMA_CLEAR(flags) do { \
  DMA1->IFCR=(flags); \
  if((flags)&DMA_IFCR_CGIF1)DMA1->ISR&=~(DMA_ISR_GIF1|DMA_ISR_TCIF1|DMA_ISR_HTIF1|DMA_ISR_TEIF1); \
  else DMA1->ISR&=~(flags); \
} while(0)
#define MOTION_BOARD_BUS_DMA_RAW dma_bus_raw
#define MOTION_BOARD_RESET_TIM1() reset_tim1()
#undef __get_PRIMASK
#undef __disable_irq
#undef __enable_irq
#define __get_PRIMASK() mock_primask
#define __disable_irq() do { mock_primask=1U; } while (0)
#define __enable_irq() do { mock_primask=0U; } while (0)
#define MOTION_PWM_IRQ_SAVE() (__get_PRIMASK())
#define MOTION_PWM_IRQ_DISABLE() __disable_irq()
#define MOTION_PWM_IRQ_RESTORE(state) do { if ((state)==0U) __enable_irq(); } while (0)
#undef __HAL_RCC_TIM2_IS_CLK_ENABLED
#define __HAL_RCC_TIM2_IS_CLK_ENABLED() mock_tim2_clock_enabled()
#include "../../Core/Src/motion_pwm.c"
#include "../../Core/Src/motion_board.c"

void Drive_ForceOff(void)
{
  pin_set(GPIOA,DRV_OFF_Pin);
  pin_clear(GPIOA,PWM_UL_Pin);pin_clear(GPIOB,PWM_VL_Pin|PWM_WL_Pin);
  TIM1->BDTR&=~TIM_BDTR_MOE;TIM1->CCER=0;TIM1->CR1&=~TIM_CR1_CEN;
  TIM1->CCR1=TIM1->CCR2=TIM1->CCR3=0;
}
void BenchSafety_DriverFault(void){Drive_ForceOff();}
bool BenchSafety_DiagnosticsAllowed(uint32_t ms){(void)ms;return isolated();}
void BenchSafety_Poll(IWDG_HandleTypeDef *w,uint32_t ms){(void)w;(void)ms;assert(isolated());}
uint32_t HAL_GetTick(void){return ticks;}
void HAL_Delay(uint32_t ms){assert(!irq_context);advance(ms*1000U);}
uint32_t HAL_RCCEx_GetPeriphCLKFreq(uint32_t clock){(void)clock;return 12000000;}
uint32_t HAL_RCC_GetPCLK1Freq(void){return 36000000;}
uint32_t HAL_RCC_GetPCLK2Freq(void){return 72000000;}
void HAL_NVIC_DisableIRQ(IRQn_Type n){(void)n;}
void HAL_NVIC_EnableIRQ(IRQn_Type n){(void)n;}
void HAL_NVIC_ClearPendingIRQ(IRQn_Type n){(void)n;}
void HAL_NVIC_SetPriority(IRQn_Type n,uint32_t a,uint32_t b){(void)n;(void)a;(void)b;}
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *a)
{assert(a==&hadc1 && !irq_context);return HAL_OK;}
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *w)
{assert(w->Instance==IWDG && !irq_context);++feeds;return HAL_OK;}
MiniSpiResult MiniSpi_SyncDriver(uint32_t a[9],uint32_t b[9],uint16_t gain)
{
  assert(!irq_context && isolated() && gain==runtime_config.adc.gain_mv_per_a);
  assert(gain==150U || gain==300U || gain==600U || gain==1200U);
  memset(a,0,36);memset(b,0,36);return MINI_SPI_OK;
}
MiniSpiResult MiniSpi_StreamBegin(void){assert(!irq_context && isolated());return MINI_SPI_OK;}
#ifdef FOCD_MOTION_SERVO
MiniSpiResult MiniSpi_InhibitedRead(volatile uint32_t words[16],bool slow)
{
  assert(!irq_context && isolated());
  if(encoder_fault)return MINI_SPI_TIMEOUT;
  for(unsigned i=0;i<16;i++)words[i]=slow?i:(1234U<<10);
  return MINI_SPI_OK;
}
#endif
MiniSpiResult MiniSpi_StreamEnd(void){assert(!irq_context);++closes;return MINI_SPI_OK;}
MiniSpiResult MiniSpi_StreamRead(uint8_t out[3])
{
  if(bus_complete_in_ssi)complete_regular();
  uint32_t payload=(1234U<<4)|mock_field_flags,rem=payload<<6;
  for(int bit=23;bit>=6;bit--)if(rem&(1U<<bit))rem^=0x43U<<(bit-6);
  uint32_t raw=(payload<<6)|(rem&63U);
  out[0]=(uint8_t)(raw>>16);out[1]=(uint8_t)(raw>>8);out[2]=(uint8_t)raw;
  return encoder_fault?MINI_SPI_TIMEOUT:MINI_SPI_OK;
}
static IWDG_HandleTypeDef watchdog={.Instance=IWDG,.Init={.Prescaler=IWDG_PRESCALER_64,.Reload=624}};
static MotionCommission proof(void)
{
  return (MotionCommission){.version=1,.verified=127,.vdda_mv=3300,.gain_mv_a=300,
    .zero_u=2048,.zero_v=2048,.zero_w=2048,.pole_pairs=7,.electrical_zero=0,
    .encoder_direction=1,.current_direction=1,.bus_min_mv=6900,.bus_max_mv=8400,
    .phase_limit_ma=120,.residual_limit_ma=30,.voltage_limit_mv=300,.max_delta=16,
    .guard_ticks=90,.kp_q12=2458,.ki_q12=512,
    .outer={100,10000,10000,20000,10000,-100000,100000,100,3000,4096,512,4}};
}
static void fixture(void)
{
  gpio_a=(GPIO_TypeDef){.CRL=0x24200000,.CRH=0x222};
  gpio_b=(GPIO_TypeDef){.CRL=0x22};
  timer1=(TIM_TypeDef){0};timer2=(TIM_TypeDef){0};timer3=(TIM_TypeDef){0};
#ifdef FOCD_SERVO_PAIRED_ADC
  adc2=(ADC_TypeDef){0};injected_rank=0;injected_offset=0;
#endif
  adc1=(ADC_TypeDef){0};afio=(AFIO_TypeDef){0};debug_regs=(DBGMCU_TypeDef){0};
  rcc=(RCC_TypeDef){.APB2ENR=RCC_APB2ENR_IOPAEN|RCC_APB2ENR_IOPBEN|RCC_APB2ENR_AFIOEN|RCC_APB2ENR_TIM1EN,
                    .CSR=RCC_CSR_LSIRDY};
  iwdg=(IWDG_TypeDef){.PR=4,.RLR=624};
  ticks=total_us=feeds=closes=timer_resets=0;irq_context=release_fault=encoder_fault=bus_stalled=bus_delay=false;mock_primask=0U;preempt_on_tim2_clock=false;
  bus_complete_in_ssi=false;mock_field_flags=4U;
  supply_input_raw=726U;dma_input_raw=700U;
  calibration_raw[0]=calibration_raw[1]=calibration_raw[2]=2048U;
  dma1=(DMA_TypeDef){0};dma1_channel1=(DMA_Channel_TypeDef){0};dma_bus_raw=0;
  /* Simulate a new MCU reset between independent test cases. */
  commissioned=fault_latched=sample_permit=deadline_set=false;
  motion_pwm_callback_fault=0U;motion_pwm_sample_fault=0U;
  motion_report=(MotionReport){.magic=MOTION_REPORT_MAGIC,.abi=1};
  motion_snapshot=(MotionSnapshot){0};
  motion_endpoint_report=(MotionEndpointReport){0};
  MotionBoard_Init();
}
static void frame(uint32_t gap)
{
  ++motion_snapshot.request;
  advance(gap);
  complete_regular();
  TIM1->CR1|=TIM_CR1_DIR;TIM1->CNT=1221;TIM1->SR|=TIM_SR_UIF;
  if(bus_pending){ADC1->DR=1512U;ADC1->SR|=ADC_SR_EOC;}
#ifdef FOCD_SERVO_REVERSE_ADC
  assert((ADC1->JSQR>>20)==2U);
  assert(((ADC1->JSQR>>5)&31U)==2 && ((ADC1->JSQR>>10)&31U)==1 && ((ADC1->JSQR>>15)&31U)==0);
  ADC1->JDR1=calibration_raw[2];ADC1->JDR2=calibration_raw[1];ADC1->JDR3=calibration_raw[0];ADC1->SR|=ADC_SR_JEOC;
#else
  ADC1->JDR1=calibration_raw[0];ADC1->JDR2=calibration_raw[1];ADC1->JDR3=calibration_raw[2];ADC1->SR|=ADC_SR_JEOC;
#endif
#if defined(FOCD_MOTION_RECITAL) || defined(FOCD_SERVO_PAIRED_ADC)
  ADC1->JDR4=calibration_raw[0];ADC1->JDR1=calibration_raw[0]-4U;
  ADC2->JDR1=calibration_raw[2]+3U;ADC2->JDR2=calibration_raw[0]+2U;
  ADC2->JDR3=calibration_raw[1]-1U;ADC2->SR|=ADC_SR_JEOC;
#ifdef FOCD_SERVO_PAIRED_ADC
  volatile uint32_t *rank[]={NULL,&ADC1->JDR1,&ADC1->JDR2,&ADC1->JDR3,&ADC1->JDR4,
    &ADC2->JDR1,&ADC2->JDR2,&ADC2->JDR3};
  if(injected_rank==8)ADC2->SR=0;
  else if(injected_rank)*rank[injected_rank]+=injected_offset;
#endif
#endif
  irq_context=true;MotionBoard_AdcIRQ();irq_context=false;
  /* Simulate the main-context telemetry pump separately from supervision.
   * These copies do not refresh last_main_us or feed the watchdog. */
  for(unsigned group=0;group<4;group++)MotionEndpoint_Publish();
}
static bool mock_tim2_clock_enabled(void)
{
  if(preempt_on_tim2_clock)
  {
    preempt_on_tim2_clock=false; /* Clear before ISR so the mock cannot recurse. */
    frame(50U);
  }
  return (rcc.APB1ENR&RCC_APB1ENR_TIM2EN)!=0U;
}
static void prepare(void)
{
  motion_installation=proof();motion_board_report.request=MOTION_BOARD_REQUEST;
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_ZERO_CAPTURE && running_highz());
  for(unsigned i=0;i<SYNC_COUNT;i++)frame(50);
  assert(motion_board_report.state==MOTION_BOARD_ZERO_ANALYZE && isolated());
  assert(!bus_pending&&!(DMA1_Channel1->CCR&DMA_CCR_EN));
  assert(timer_resets==1 && (TIM1->CR1&TIM_CR1_DIR));
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_ACTIVE && running_highz());
  assert(timer_resets==2 && !(TIM1->CR1&TIM_CR1_DIR));
}
static void prepare_encoderless(void)
{
  encoder_fault=true; /* The physical sensor may be disconnected or weak. */
  motion_board_report.request=MOTION_BOARD_ENCODERLESS_REQUEST;
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_ZERO_CAPTURE && running_highz());
  for(unsigned i=0;i<SYNC_COUNT;i++)frame(50);
  assert(motion_board_report.state==MOTION_BOARD_ZERO_ANALYZE && isolated());
  MotionBoard_Poll(&watchdog,ticks);
  for(unsigned i=0;i<25;i++){frame(50);MotionBoard_Poll(&watchdog,ticks);}
  assert(motion_board_report.state==MOTION_BOARD_ACTIVE && running_highz());
  assert(motion_report.capabilities==MOTION_CAP_ENCODERLESS && !motion_report.runtime_fault);
}
static void enter_neutral_request(uint32_t request)
{
  motion_board_report.request=request;
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_ZERO_CAPTURE&&running_highz());
  for(unsigned i=0;i<SYNC_COUNT;i++)frame(50U);
  assert(motion_board_report.state==MOTION_BOARD_ZERO_ANALYZE&&isolated());
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_ZERO_CAPTURE&&running_highz());
}
static void enter_neutral(void){enter_neutral_request(MOTION_BOARD_NEUTRAL_DIAG_REQUEST);}
static void test_neutral_calibration_faults(void)
{
  fixture();enter_neutral();frame(50U);
  motion_upload.commit=MOTION_STOP;frame(50U);
  assert(motion_board_report.state==MOTION_BOARD_STOPPED&&isolated());
  assert(motion_zero_report.phase==4U&&motion_zero_report.result==MOTION_STOP);
  assert(motion_upload.commit==0U);

  fixture();enter_neutral();motion_upload.commit=MOTION_STOP;
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_STOPPED&&isolated());

  fixture();enter_neutral();bus_stalled=true;
  for(unsigned i=0;i<60U&&motion_board_report.state!=MOTION_BOARD_FAULT;i++)frame(50U);
  assert(motion_board_report.fault==18U&&isolated());

  fixture();enter_neutral();for(unsigned i=0;i<5U;i++)frame(50U);
  assert(bus_pending);DMA1->ISR|=DMA_ISR_TEIF1;frame(50U);
  assert(motion_board_report.fault==22U&&isolated());

  fixture();enter_neutral();calibration_raw[0]=2400U;frame(50U);
  assert(motion_board_report.state==MOTION_BOARD_FAULT&&motion_board_report.fault==17U&&isolated());
#ifndef FOCD_MOTION_SERVO
  assert(zero_samples.uvw[zero_count][0]==2400U&&zero_samples.time_us[zero_count]!=0U);
#endif
  MotionBoard_Poll(&watchdog,ticks);assert(motion_board_report.state==MOTION_BOARD_FAULT);

  fixture();enter_neutral();calibration_raw[0]=calibration_raw[1]=calibration_raw[2]=2068U;frame(50U);
  assert(motion_board_report.state==MOTION_BOARD_FAULT&&motion_board_report.fault==17U&&isolated());

  fixture();enter_neutral();frame(50U);gpio_a.IDR&=~DRV_FAULT_Pin;MotionBoard_FaultIRQ();
  assert(motion_board_report.state==MOTION_BOARD_FAULT&&motion_board_report.fault==14U&&isolated());

  fixture();enter_neutral();ticks+=100U;MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_FAULT&&motion_board_report.fault==20U&&isolated());

  fixture();enter_neutral();frame(50U);frame(50U);frame(100U);
  assert(motion_board_report.state==MOTION_BOARD_FAULT&&motion_board_report.fault==11U&&isolated());

  fixture();enter_neutral();
  for(unsigned i=0;i<SYNC_DISCARD+SYNC_CAL;i++)frame(50U);
  calibration_raw[0]=2057U;calibration_raw[1]=calibration_raw[2]=2044U;
  for(unsigned i=0;i<SYNC_CHECK;i++)frame(50U);
  assert(motion_board_report.state==MOTION_BOARD_ZERO_ANALYZE&&isolated());
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_FAULT&&motion_board_report.fault==8U&&isolated());
  const uint32_t frames=motion_board_report.frames;
  MotionBoard_Poll(&watchdog,ticks);assert(motion_board_report.frames==frames&&motion_board_report.state==MOTION_BOARD_FAULT);
}
static void test_operating_zero_is_candidate_only(void)
{
  fixture();enter_neutral();
  calibration_raw[0]=calibration_raw[1]=calibration_raw[2]=2051U;
  uint32_t frames=motion_board_report.frames;
  for(unsigned i=0;i<SYNC_COUNT;i++)
  {
    frame(50U);
    assert(motion_board_report.frames==frames+1U);frames=motion_board_report.frames;
    if(neutral_armed)assert(TIM1->CCR1==900U&&TIM1->CCR2==900U&&TIM1->CCR3==900U);
  }
  assert(motion_board_report.state==MOTION_BOARD_ZERO_ANALYZE&&isolated());
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_STOPPED&&isolated());
  assert(motion_zero_report.phase==3U&&motion_zero_report.result==SYNC_PASS);
  assert(motion_adc_trace.count==0U&&motion_adc_trace.active_frames==0U);
#ifdef FOCD_MOTION_SERVO
  assert(ServoZero_Check(&servo_zero,SYNC_CHECK-1U,0)==2051U);
#else
  assert(zero_samples.uvw[SYNC_COUNT-1U][0]==2051U);
#endif
  for(unsigned i=0;i<3;i++)assert(runtime_config.adc.zero[i]==2048U&&motion_zero_report.operating_zero[i]==2051U);
  assert(motion_endpoint_report.state==ENDPOINT_UNBOUND&&!runtime_ready);
}
static void test_operating_zero_publication(void)
{
  fixture();enter_neutral_request(MOTION_BOARD_OPERATING_ZERO_REQUEST);
  calibration_raw[0]=calibration_raw[1]=calibration_raw[2]=2051U;
  for(unsigned i=0;i<SYNC_COUNT;i++)frame(50U);
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_ACTIVE&&running_highz());
  assert(runtime_config.operating_zero_valid&&runtime_ready);
  for(unsigned i=0;i<3U;i++)
    assert(runtime_config.adc.zero[i]==2048U&&runtime_config.operating_zero[i]==2051U);

  /* Opposite-sign corrections may have zero sum but still exceed the
   * aggregate calibration budget: preserve the old set and stay off. */
  fixture();enter_neutral_request(MOTION_BOARD_OPERATING_ZERO_REQUEST);
  calibration_raw[0]=2080U;calibration_raw[1]=2016U;calibration_raw[2]=2048U;
  for(unsigned i=0;i<SYNC_COUNT;i++)frame(50U);
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.fault==8U&&isolated()&&!runtime_config.operating_zero_valid);

  /* Each rounded phase shift is 10 mA; the unrounded aggregate exceeds
   * 30 mA and must not be admitted as exactly 30 by premature rounding. */
  fixture();enter_neutral_request(MOTION_BOARD_OPERATING_ZERO_REQUEST);
  calibration_raw[0]=calibration_raw[1]=calibration_raw[2]=2063U;
  for(unsigned i=0;i<SYNC_COUNT;i++)frame(50U);
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.fault==8U&&isolated()&&!runtime_config.operating_zero_valid);

  /* An isolated check sample passes the frozen old 30 mA gate, but would
   * fail using the proposed offset. Independent validation rejects it. */
  fixture();enter_neutral_request(MOTION_BOARD_OPERATING_ZERO_REQUEST);
  calibration_raw[0]=calibration_raw[1]=calibration_raw[2]=2036U;
  for(unsigned i=0;i<SYNC_DISCARD+SYNC_CAL;i++)frame(50U);
  calibration_raw[0]=calibration_raw[1]=calibration_raw[2]=2052U;frame(50U);
  calibration_raw[0]=calibration_raw[1]=calibration_raw[2]=2036U;
  for(unsigned i=1;i<SYNC_CHECK;i++)frame(50U);
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.fault==8U&&isolated()&&!runtime_config.operating_zero_valid);
}
#ifdef FOCD_MOTION_ADC_TRACE
static void test_adc_trace_ring_and_freeze(void)
{
  fixture();enter_neutral_request(MOTION_BOARD_OPERATING_ZERO_REQUEST);
  calibration_raw[0]=calibration_raw[1]=calibration_raw[2]=2051U;
  for(unsigned i=0;i<SYNC_COUNT;i++)frame(50U);
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_ACTIVE&&motion_adc_trace.magic==0x31525441U);
  assert(motion_adc_trace.head==0U&&motion_adc_trace.count==0U&&!motion_adc_trace.frozen);
  for(unsigned i=0;i<405U;i++)
  {
    calibration_raw[0]=(uint16_t)(2048U+(i&1U));
    calibration_raw[1]=2048U;calibration_raw[2]=2048U;
    frame(50U);
  }
  assert(motion_adc_trace.head==5U&&motion_adc_trace.count==SYNC_COUNT);
  assert(motion_adc_trace.active_frames==405U&&motion_adc_trace.last_seq==405U);
  assert(motion_adc_trace.last_seq==active_seq);
  /* The retained chronological window is slots 5..399, then 0..4. */
  assert(zero_samples.uvw[5U][0]==2049U);
  assert(zero_samples.uvw[4U][0]==2048U);
  calibration_raw[0]=2400U;frame(50U);
  assert(motion_board_report.state==MOTION_BOARD_FAULT&&motion_board_report.fault==13U);
  assert(motion_adc_trace.frozen==1U&&motion_adc_trace.fault==13U);
  assert(motion_adc_trace.head==6U&&motion_adc_trace.count==SYNC_COUNT);
  assert(motion_adc_trace.active_frames==406U&&zero_samples.uvw[5U][0]==2400U);
  assert(motion_adc_trace.last_seq==active_seq);
  const MotionAdcTrace frozen=motion_adc_trace;
  const uint16_t kept=zero_samples.uvw[5U][0];
  frame(50U);
  assert(memcmp(&frozen,(const void *)&motion_adc_trace,sizeof frozen)==0);
  assert(zero_samples.uvw[5U][0]==kept);
}
#endif
static void test_bus_dma_freshness(void)
{
  fixture();
  const uint32_t other_dma_flags=DMA_ISR_GIF2|DMA_ISR_TCIF2|DMA_ISR_GIF3|DMA_ISR_TEIF3;
  DMA1->ISR=other_dma_flags;
  prepare();
  assert(__HAL_RCC_DMA1_IS_CLK_ENABLED());
  assert(ADC1->CR2&ADC_CR2_DMA);
  assert(DMA1_Channel1->CPAR==(uint32_t)(uintptr_t)&ADC1->DR);
  assert(!(DMA1_Channel1->CCR&DMA_CCR_EN)&&!bus_pending);
  assert((DMA1->ISR&other_dma_flags)==other_dma_flags);
  for(unsigned i=0;i<4;i++)frame(50);
  frame(50); /* Bus phase five stays separate from mailbox phase zero. */
  assert(bus_pending&&(DMA1_Channel1->CCR&DMA_CCR_EN));
  assert(active_seq==5U);
  uint32_t launch_seq=active_seq;
  uint32_t previous_raw=motion_board_report.vbat_raw;
  uint32_t previous_mv=motion_board_report.vbat_mv;
  bus_delay=true;
  frame(50); /* Shared EOC with stale DR=1512 has no DMA TC provenance. */
  assert(bus_pending&&motion_board_report.vbat_raw==previous_raw);
  assert(motion_board_report.vbat_mv==previous_mv);
  bus_delay=false;
  frame(50); /* A completed DMA transfer publishes its captured 700 sample. */
  assert(!bus_pending&&motion_board_report.vbat_raw==700U);
  assert(!(DMA1_Channel1->CCR&DMA_CCR_EN)&&DMA1_Channel1->CNDTR==0U);
  assert(motion_board_report.vbat_mv==(700U*runtime_config.adc.vdda_mv*13U+2047U)/4095U);
  assert((DMA1->ISR&other_dma_flags)==other_dma_flags);
  for(unsigned i=0;i<40&&!bus_pending;i++)frame(50);
  assert(bus_pending&&(DMA1_Channel1->CCR&DMA_CCR_EN)&&DMA1_Channel1->CNDTR==1U);
  assert(active_seq-launch_seq==20U);launch_seq=active_seq;
  frame(50);
  assert(!bus_pending&&DMA1_Channel1->CNDTR==0U&&!(DMA1_Channel1->CCR&DMA_CCR_EN));
  for(unsigned i=0;i<40&&!bus_pending;i++)frame(50);
  assert(bus_pending&&(DMA1_Channel1->CCR&DMA_CCR_EN)&&DMA1_Channel1->CNDTR==1U);
  assert(active_seq-launch_seq==20U);
  frame(50);
  assert(!bus_pending&&DMA1_Channel1->CNDTR==0U&&!(DMA1_Channel1->CCR&DMA_CCR_EN));
  assert((DMA1->ISR&other_dma_flags)==other_dma_flags);
}
static void test_dma_channel1_collision(void)
{
  fixture();
  __HAL_RCC_DMA1_CLK_ENABLE();
  DMA1_Channel1->CCR=DMA_CCR_EN|DMA_CCR_MINC|DMA_CCR_TCIE;
  DMA1_Channel1->CNDTR=3U;DMA1_Channel1->CPAR=0x4001244cU;DMA1_Channel1->CMAR=0x20000100U;
  const DMA_Channel_TypeDef prior=*DMA1_Channel1;
  const uint32_t other_dma_flags=DMA_ISR_GIF2|DMA_ISR_TCIF2|DMA_ISR_GIF3|DMA_ISR_TEIF3;
  DMA1->ISR=other_dma_flags;
  motion_installation=proof();motion_board_report.request=MOTION_BOARD_REQUEST;
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_FAULT&&motion_board_report.fault==22U&&isolated());
  assert(!memcmp(DMA1_Channel1,&prior,sizeof prior));
  assert((DMA1->ISR&other_dma_flags)==other_dma_flags);
}
static void test_main_guard_adc_preemption(void)
{
  fixture();prepare();
  const uint32_t feeds_before=feeds;
  for(unsigned i=0;i<550U;i++)
  {
    frame(50U);
    preempt_on_tim2_clock=true;
    MotionBoard_Poll(&watchdog,ticks);
  }
  assert(motion_board_report.state==MOTION_BOARD_ACTIVE);
  assert(motion_board_report.fault==0U && motion_board_report.guard_fault==0U);
  assert(feeds>feeds_before);
}
static void test_interleaved_bus_delivery(void)
{
  fixture();prepare();runtime_config.control_divider=2U;
  bus_complete_in_ssi=true;
  for(unsigned n=1;n<=6;n++){frame(50);assert(!bus_pending);}
  const uint32_t other=DMA_ISR_TCIF2;DMA1->ISR|=other;
  frame(50); /* Slot 7 launches; main owns its validated publication. */
  assert(bus_pending&&(DMA1->ISR&DMA_ISR_TCIF1));
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_ACTIVE&&!bus_pending);
  assert(motion_board_report.vbat_raw==700U&&DMA1_Channel1->CNDTR==0U);
  assert(!(DMA1_Channel1->CCR&DMA_CCR_EN)&&(DMA1->ISR&other)==other);
  assert(last_bus_us==last_capture_us); /* No second conversion at IRQ tail. */
}
static void test_interleaved_clock_overflow(void)
{
  fixture();prepare();runtime_config.control_divider=2U;
  TIM2->DIER&=~TIM_DIER_UIE;TIM2->CNT=65500U;tim2_high=0U;
  last_capture_us=last_bus_us=last_main_us=65500U;
  TIM2->CCR1=(uint16_t)(65500U+200U);
  frame(50U);
  assert(motion_board_report.state==MOTION_BOARD_ACTIVE);
  assert(last_capture_us==65550U&&tim2_high==65536U&&!(TIM2->SR&TIM_SR_UIF));
  assert(!(TIM2->DIER&TIM_DIER_UIE)&&(TIM2->DIER&TIM_DIER_CC1IE));
  advance(200U); /* No ADC progress: the independent compare still trips. */
  assert(motion_board_report.fault==15U&&isolated());
  assert((TIM2->DIER&TIM_DIER_UIE)&&!(TIM2->DIER&TIM_DIER_CC1IE));
  uint32_t stopped_at=timer_us();
  for(unsigned n=0;n<10;n++)advance(20000U);
  assert(timer_us()-stopped_at==200000U&&isolated());
}
static void test_supply_latch_and_no_battery(void)
{
  /* MOL3 uses the same sampling aperture for both calibration and drive.
   * 2S preserves the original three ranks. */
  for(unsigned pack=2;pack<=3;pack++)
  {
    fixture();
    supply_input_raw=dma_input_raw=pack==3?1160U:726U;
    enter_neutral_request(MOTION_BOARD_OPERATING_ZERO_REQUEST);
    const uint32_t first=pack==3?ADC_SAMPLETIME_13CYCLES_5:ADC_SAMPLETIME_7CYCLES_5;
#ifdef FOCD_MOTION_SERVO
    const uint32_t rest=first;
#else
    const uint32_t rest=ADC_SAMPLETIME_7CYCLES_5;
#endif
    const uint32_t ranks=first|(rest<<3)|(rest<<6);
    assert((ADC1->SMPR2&0x1ffU)==ranks);
    for(unsigned i=0;i<SYNC_COUNT;i++)frame(50U);
    MotionBoard_Poll(&watchdog,ticks);
    assert(motion_board_report.state==MOTION_BOARD_ACTIVE&&running_highz());
    assert(motion_supply_report.cells==pack&&(ADC1->SMPR2&0x1ffU)==ranks);
  }
  const uint16_t probe_raw[]={315U,726U,1202U};
  for(unsigned i=0;i<3;i++)
  {
    fixture();supply_input_raw=probe_raw[i];
    motion_board_report.request=MOTION_BOARD_SUPPLY_REQUEST;MotionBoard_Poll(&watchdog,ticks);
    assert(isolated()&&!MotionBoard_OwnsControl()&&!timer_resets);
    assert(!motion_driver_setup.gain_mv_a&&motion_board_report.frames==0U);
    assert(motion_supply_report.cells==(i==0?0U:i==1?2U:3U));
    assert(motion_board_report.fault==(i==0?4U:0U));
  }
  const uint16_t bad[]={0U,315U,900U,1235U};
  for(unsigned i=0;i<4;i++)
  {
    fixture();supply_input_raw=bad[i];motion_installation=proof();
    motion_board_report.request=MOTION_BOARD_REQUEST;MotionBoard_Poll(&watchdog,ticks);
    assert(motion_board_report.fault==4U&&isolated());
    assert(motion_supply_report.fault==1U&&motion_supply_report.cells==0U);
    assert(motion_board_report.frames==0U&&motion_driver_setup.gain_mv_a==0U);
  }
  for(unsigned scenario=0;scenario<2;scenario++)
  {
  fixture();supply_input_raw=dma_input_raw=scenario?726U:1202U;
  motion_installation=proof();motion_installation.bus_max_mv=13000U;
  motion_board_report.request=MOTION_BOARD_REQUEST;MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_ZERO_CAPTURE);
  for(unsigned i=0;i<SYNC_COUNT;i++)frame(50U);
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_ACTIVE);
  const uint32_t cells=scenario?2U:3U,minimum=scenario?6900U:10350U;
  assert(motion_supply_report.cells==cells&&runtime_config.foc.min_bus_mv==minimum&&runtime_config.foc.max_bus_mv==(scenario?8500U:12800U));
  motion_board_report.request=MOTION_BOARD_SUPPLY_REQUEST;MotionBoard_Poll(&watchdog,ticks);
  assert(motion_supply_report.cells==cells); /* power probe cannot relatch active control */
  dma_input_raw=scenario?1202U:760U; /* attempted pack-class change while active */
  for(unsigned n=0;n<60U && motion_board_report.state!=MOTION_BOARD_FAULT;n++)
  {frame(50U);MotionBoard_Poll(&watchdog,ticks);}
  assert(motion_board_report.fault==18U&&isolated());
  assert(motion_supply_report.cells==cells&&motion_supply_report.fault==2U);
  assert(motion_supply_report.min_mv==minimum); /* no runtime reclassification */
  }
}
int main(void)
{
  test_supply_latch_and_no_battery();
  fixture();prepare();
  GPIOA->CRH^=1U;
  MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.fault==23U&&isolated());
  assert(motion_board_first_fault.code==23U);
  test_bus_dma_freshness();
  test_dma_channel1_collision();
  test_neutral_calibration_faults();
  test_operating_zero_is_candidate_only();
  test_operating_zero_publication();
#ifdef FOCD_MOTION_ADC_TRACE
  test_adc_trace_ring_and_freeze();
#endif
  test_main_guard_adc_preemption();
  test_interleaved_bus_delivery();
  test_interleaved_clock_overflow();
  fixture();prepare();
  /* PWM reason is locked before DRV_OFF falls nFAULT and nests EXTI. */
  TIM3->CNT=1000U;deadline_entry=900U;
  reject_callback(5U);
  assert(motion_board_report.state==MOTION_BOARD_FAULT);
  assert(motion_board_report.fault==13U);
  MotionBoardFirstFault first=motion_board_first_fault;
  assert(first.magic==0x3146424dU && first.code==13U && first.stage==MOTION_BOARD_ACTIVE);
  MotionBoard_FaultIRQ();
  assert(memcmp(&first,(const void *)&motion_board_first_fault,sizeof first)==0);
  assert(motion_pwm_callback_fault==((5U<<16)|100U));
  assert(isolated());
  /* Higher-priority EXTI can also enter between detail publication and the
   * generic PWM latch; the published software cause still owns first. */
  fixture();prepare();
  motion_pwm_callback_fault=(5U<<16)|101U;
  assert(!fault_latched);
  MotionBoard_FaultIRQ();
  assert(motion_board_report.fault==13U && isolated());
  /* Sample admission faults latch PWM before their nested DRV_OFF edge too. */
  fixture();prepare();
  assert(!MotionPwm_SampleBeginAt(0U,900U,false,true));
  assert(motion_board_report.state==MOTION_BOARD_FAULT&&motion_board_report.fault==13U);
  assert(motion_pwm_sample_fault!=0U&&motion_pwm_callback_fault==0U&&isolated());
  /* Invalid installed deadline also keeps its PWM-first board attribution. */
  fixture();prepare();
  sample_permit=true;
  assert(!MotionPwm_SetDeadline(0U,100U));
  assert(motion_board_report.state==MOTION_BOARD_FAULT&&motion_board_report.fault==13U);
  assert(motion_pwm_sample_fault==0U&&motion_pwm_callback_fault==0U&&isolated());
  /* A physical nFAULT edge that arrives first remains the board first cause. */
  fixture();prepare();
  /* Runtime/config failure has no PWM callback cause, but endpoint publishes
   * its fatal state before off() generates the nested nFAULT edge. */
  frame(50U);frame(100U); /* Cadence claims its code before shutdown. */
  assert(motion_board_report.fault==11U);
  first=motion_board_first_fault;
  assert(first.magic==0x3146424dU && first.code==11U && first.stage==MOTION_BOARD_ACTIVE);
  assert(first.point==MOTION_BOARD_FAULT_POINT_CADENCE_BEGIN && first.delta_us==100U);
  assert((uint16_t)(first.entry_tim3-first.prior_entry_tim3)==7200U && first.phase==1221U);
  assert(first.entry_us-first.last_capture_us==100U && isolated());
  MotionBoard_FaultIRQ();
  assert(memcmp(&first,(const void *)&motion_board_first_fault,sizeof first)==0);
  fixture();prepare();
  assert(motion_board_first_fault.magic==0U);
  frame(50U);
  /* Independent 1 MHz timestamp failure while the 72 MHz period is valid. */
  last_capture_us-=3U;
  frame(50U);
  first=motion_board_first_fault;
  assert(first.code==11U && first.point==MOTION_BOARD_FAULT_POINT_CADENCE_DELTA);
  assert(first.delta_us==53U && (uint16_t)(first.entry_tim3-first.prior_entry_tim3)==3600U);
  assert(isolated());
  fixture();prepare();
  MotionEndpoint_Step(NULL);
  assert(motion_board_report.fault==13U && motion_endpoint_report.state==ENDPOINT_FAULT && isolated());
  fixture();prepare();
  gpio_a.IDR&=~DRV_FAULT_Pin;
  MotionBoard_FaultIRQ();
  assert(motion_board_report.state==MOTION_BOARD_FAULT&&motion_board_report.fault==14U);
  assert(motion_pwm_callback_fault==0U&&isolated());
  fixture();prepare_encoderless();
  MotionUpload denied={MOTION_COMMIT,91,1,MOT_OPENLOOP,(80<<16)|500,1000,1,0};
  denied.check=MotionMailbox_Check(&denied);motion_upload=denied;
  for(unsigned i=0;i<25 && motion_board_report.state!=MOTION_BOARD_FAULT;i++)frame(50);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && isolated());
  assert(!motion_endpoint_report.writes); /* No phase qualification, no power. */
  fixture();prepare_encoderless();
  denied=(MotionUpload){MOTION_COMMIT,92,1,MOT_VELOCITY,0,100,1,0};
  denied.check=MotionMailbox_Check(&denied);motion_upload=denied;
  for(unsigned i=0;i<25 && motion_board_report.state!=MOTION_BOARD_FAULT;i++)frame(50);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && isolated());
  assert(!motion_endpoint_report.writes); /* Mechanical modes stay unavailable. */
  fixture();MotionBoard_Poll(&watchdog,ticks);
  assert(!MotionBoard_OwnsControl() && isolated() && !feeds && !timer_resets);
  motion_board_report.request=MOTION_BOARD_REQUEST;MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && motion_board_report.fault==3 && isolated());
  fixture();release_fault=true;motion_installation=proof();
  motion_board_report.request=MOTION_BOARD_REQUEST;MotionBoard_Poll(&watchdog,ticks);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && isolated());
  fixture();prepare();
  for(unsigned i=0;i<1200;i++){frame(50);MotionBoard_Poll(&watchdog,ticks);}
  assert(motion_board_report.state==MOTION_BOARD_ACTIVE && feeds>=1 && motion_report.capabilities==MOTION_CAP_POWER);
  for(unsigned command=1;command<=2;command++)
  {
    MotionUpload u={MOTION_COMMIT,17,command,MOT_CURRENT,10,10,1,0};
    u.check=MotionMailbox_Check(&u);motion_upload=u;
    for(unsigned i=0;i<60;i++){frame(50);MotionBoard_Poll(&watchdog,ticks);}
    assert(motion_endpoint_report.state==ENDPOINT_ACTIVE && (TIM1->BDTR&TIM_BDTR_MOE));
    motion_upload.commit=MOTION_STOP;frame(50);MotionBoard_Poll(&watchdog,ticks);
    assert(motion_endpoint_report.state==ENDPOINT_READY && running_highz() && !motion_report.mode);
  }
  bus_stalled=true;
  for(unsigned i=0;i<65 && motion_board_report.state!=MOTION_BOARD_FAULT;i++)frame(50);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && motion_board_report.fault==18 && isolated());
  assert(!bus_pending&&!(DMA1_Channel1->CCR&DMA_CCR_EN)&&!(DMA1->ISR&DMA_ISR_GIF1));
  MotionBoard_Poll(&watchdog,ticks);assert(!motion_report.capabilities);
  fixture();prepare();
  for(unsigned i=0;i<4;i++)frame(50);
  frame(50);assert(bus_pending&&(DMA1_Channel1->CCR&DMA_CCR_EN));
  bus_stalled=true;DMA1->ISR|=DMA_ISR_TEIF1;frame(50);
  assert(motion_board_report.state==MOTION_BOARD_FAULT&&motion_board_report.fault==22U&&isolated());
  assert(!bus_pending&&!(DMA1_Channel1->CCR&DMA_CCR_EN)&&!(DMA1->ISR&DMA_ISR_GIF1));
  /* A newly completed out-of-range bus sample must inhibit in this IRQ,
   * although the controller consumed the preceding fresh sample. */
  fixture();prepare();
  for(unsigned i=0;i<5;i++)frame(50);
  assert(bus_pending);bus_delay=true;dma_bus_raw=900U;
  DMA1_Channel1->CNDTR=0U;DMA1->ISR|=DMA_ISR_TCIF1;
  frame(50);
  assert(motion_board_report.fault==18U && isolated());
  assert(motion_board_report.vbat_raw==900U && !bus_pending);
  fixture();prepare();frame(50);frame(100);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && isolated());
  fixture();prepare();advance(200);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && motion_board_report.fault==15 && isolated());
  fixture();prepare();encoder_fault=true;frame(50);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && motion_board_report.fault==12 && isolated());
  assert(closes==1); /* Active stream cleanup is deferred out of ISR. */
  MotionBoard_Poll(&watchdog,ticks);assert(closes==2);
  fixture();motion_installation=proof();motion_board_report.request=MOTION_BOARD_REQUEST;
  MotionBoard_Poll(&watchdog,ticks);advance(200);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && motion_board_report.fault==15 && isolated());
  fixture();prepare();
  for(unsigned i=0;i<5500 && motion_board_report.state!=MOTION_BOARD_FAULT;i++)frame(50);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && motion_board_report.fault==21 && isolated());
  /* Split control checks a stalled main in ADC, with independent TIM2 compare
   * still closing the bridge if ADC itself stops. */
  fixture();prepare();runtime_config.control_divider=2U;
  last_main_us=timer_us()-199999U;frame(50);
  assert(motion_board_report.fault==21U && isolated());
  fixture();prepare();runtime_config.control_divider=2U;advance(200);
  assert(motion_board_report.fault==15U && isolated());
  fixture();prepare();
  TIM2->DIER=TIM_DIER_UIE;TIM2->CNT=65500;tim2_high=0xffff0000U;
  assert(timer_us()==0xffffffdcU);advance(50);
  assert(timer_us()==14U);
  return 0;
}
