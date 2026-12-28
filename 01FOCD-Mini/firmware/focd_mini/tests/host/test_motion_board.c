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
static DMA_TypeDef dma1;
static DMA_Channel_TypeDef dma1_channel1;
static RCC_TypeDef rcc;
static AFIO_TypeDef afio;
static IWDG_TypeDef iwdg;
static DBGMCU_TypeDef debug_regs;
static uint32_t ticks,total_us,feeds,closes,timer_resets;
static bool irq_context,release_fault,encoder_fault,bus_stalled,bus_delay;
static uint32_t mock_primask;
static volatile uint32_t dma_bus_raw;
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
    uint16_t value=ADC1->SQR3==17U?1489U:726U;
    ADC1->DR=bus_delay?1512U:value;
    ADC1->SR|=ADC_SR_EOC;
    if((DMA1_Channel1->CCR&DMA_CCR_EN) && !bus_delay)
    {
      dma_bus_raw=700U;
      DMA1->ISR|=DMA_ISR_TCIF1;
      DMA1_Channel1->CNDTR=0U;
      ADC1->CR2&=~ADC_CR2_SWSTART;
    }
  }
}
static void spin(void)
{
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
MiniSpiResult MiniSpi_SyncDriver(uint32_t a[9],uint32_t b[9])
{assert(!irq_context && isolated());memset(a,0,36);memset(b,0,36);return MINI_SPI_OK;}
MiniSpiResult MiniSpi_StreamBegin(void){assert(!irq_context && isolated());return MINI_SPI_OK;}
MiniSpiResult MiniSpi_StreamEnd(void){assert(!irq_context);++closes;return MINI_SPI_OK;}
MiniSpiResult MiniSpi_StreamRead(uint8_t out[3])
{
  uint32_t payload=(1234U<<4)|4U,rem=payload<<6;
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
  adc1=(ADC_TypeDef){0};afio=(AFIO_TypeDef){0};debug_regs=(DBGMCU_TypeDef){0};
  rcc=(RCC_TypeDef){.APB2ENR=RCC_APB2ENR_IOPAEN|RCC_APB2ENR_IOPBEN|RCC_APB2ENR_AFIOEN|RCC_APB2ENR_TIM1EN,
                    .CSR=RCC_CSR_LSIRDY};
  iwdg=(IWDG_TypeDef){.PR=4,.RLR=624};
  ticks=total_us=feeds=closes=timer_resets=0;irq_context=release_fault=encoder_fault=bus_stalled=bus_delay=false;mock_primask=0U;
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
  ADC1->JDR1=ADC1->JDR2=ADC1->JDR3=2048;ADC1->SR|=ADC_SR_JEOC;
  irq_context=true;MotionBoard_AdcIRQ();irq_context=false;
  /* Simulate the main-context telemetry pump separately from supervision.
   * These copies do not refresh last_main_us or feed the watchdog. */
  for(unsigned group=0;group<4;group++)MotionEndpoint_Publish();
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
  for(unsigned i=0;i<19;i++)frame(50);
  frame(50); /* Start channel 1 immediately after injected completion 20. */
  assert(bus_pending&&(DMA1_Channel1->CCR&DMA_CCR_EN));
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
  frame(50);
  assert(!bus_pending&&DMA1_Channel1->CNDTR==0U&&!(DMA1_Channel1->CCR&DMA_CCR_EN));
  for(unsigned i=0;i<40&&!bus_pending;i++)frame(50);
  assert(bus_pending&&(DMA1_Channel1->CCR&DMA_CCR_EN)&&DMA1_Channel1->CNDTR==1U);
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
int main(void)
{
  test_bus_dma_freshness();
  test_dma_channel1_collision();
  fixture();prepare();
  /* PWM reason is locked before DRV_OFF falls nFAULT and nests EXTI. */
  TIM3->CNT=1000U;deadline_entry=900U;
  reject_callback(5U);
  assert(motion_board_report.state==MOTION_BOARD_FAULT);
  assert(motion_board_report.fault==13U);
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
  for(unsigned i=0;i<19;i++)frame(50);
  frame(50);assert(bus_pending&&(DMA1_Channel1->CCR&DMA_CCR_EN));
  bus_stalled=true;DMA1->ISR|=DMA_ISR_TEIF1;frame(50);
  assert(motion_board_report.state==MOTION_BOARD_FAULT&&motion_board_report.fault==22U&&isolated());
  assert(!bus_pending&&!(DMA1_Channel1->CCR&DMA_CCR_EN)&&!(DMA1->ISR&DMA_ISR_GIF1));
  fixture();prepare();frame(50);frame(100);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && isolated());
  fixture();prepare();advance(200);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && motion_board_report.fault==15 && isolated());
  fixture();prepare();encoder_fault=true;frame(50);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && motion_board_report.fault==12 && isolated());
  assert(closes==1); /* Second stream cleanup is deferred out of ISR. */
  MotionBoard_Poll(&watchdog,ticks);assert(closes==2);
  fixture();motion_installation=proof();motion_board_report.request=MOTION_BOARD_REQUEST;
  MotionBoard_Poll(&watchdog,ticks);advance(200);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && motion_board_report.fault==15 && isolated());
  fixture();prepare();
  for(unsigned i=0;i<5500 && motion_board_report.state!=MOTION_BOARD_FAULT;i++)frame(50);
  assert(motion_board_report.state==MOTION_BOARD_FAULT && motion_board_report.fault==21 && isolated());
  fixture();prepare();
  TIM2->DIER=TIM_DIER_UIE;TIM2->CNT=65500;tim2_high=0xffff0000U;
  assert(timer_us()==0xffffffdcU);advance(50);
  assert(timer_us()==14U);
  return 0;
}
