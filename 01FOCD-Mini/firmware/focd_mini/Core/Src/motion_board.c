#include "motion_export.h"
#include "motion_board.h"
#include "bench_safety.h"
#include "current_sync.h"
#include "motion_cadence.h"
#include "motion_guard.h"
#include "motion_endpoint.h"
#include "motion_pwm.h"
#include "motion_supply_config.h"
#include <string.h>

#if defined(FOCD_MOTION_RECITAL) || defined(FOCD_SERVO_PAIRED_ADC)
#define MOTION_PAIRED_SAMPLING
#endif
#ifndef FOCD_MOTION_CONTROL_DIVIDER
#define FOCD_MOTION_CONTROL_DIVIDER 1U
#endif
#ifndef FOCD_MOTION_PHASE_LIMIT_MA
#define FOCD_MOTION_PHASE_LIMIT_MA 150U
#endif
#ifndef FOCD_MOTION_ALLOW_WEAK_MAGNET
#define FOCD_MOTION_ALLOW_WEAK_MAGNET 0
#endif

extern ADC_HandleTypeDef hadc1;
MOTION_SWDEXPORT volatile MotionCommission motion_installation;
MOTION_SWDEXPORT volatile MotionBoardReport motion_board_report={.version=1};
MOTION_SWDEXPORT volatile MotionBoardFirstFault motion_board_first_fault;
MOTION_SWDEXPORT volatile MotionDriverSetup motion_driver_setup;
MOTION_SWDEXPORT volatile MotionZeroReport motion_zero_report;
MOTION_SWDEXPORT volatile MotionAdcTrace motion_adc_trace;
MOTION_SWDEXPORT volatile MotionSupplyReport motion_supply_report={.abi=1U};
_Static_assert(sizeof(MotionSupplyReport)==32U,"supply report ABI");
_Static_assert(sizeof(MotionCommission)==120,"installation ABI");
_Static_assert(sizeof(MotionBoardReport)==64,"board telemetry ABI");
_Static_assert(sizeof(MotionBoardFirstFault)==64,"board first fault ABI");
_Static_assert(sizeof(MotionDriverSetup)==80,"driver setup ABI");
_Static_assert(sizeof(MotionZeroReport)==32,"zero report ABI");
_Static_assert(sizeof(MotionAdcTrace)==32,"ADC trace ABI");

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

enum { BUS_REFRESH_FRAMES=20, BUS_REFRESH_PHASE=5, BUS_MAX_AGE_US=2000, RELEASE_US=500 };
static RuntimeConfig runtime_config;
static inline bool interleaved_control(void)
{
#if defined(__arm__) || defined(__thumb__)
  return FOCD_MOTION_CONTROL_DIVIDER==2;
#else
  return runtime_config.control_divider == 2U;
#endif
}
static MotionCadence cadence;
static MotionGuard guard;
#ifdef FOCD_MOTION_SERVO
#include "servo_zero.h"
#ifdef FOCD_SERVO_MONITOR
/* The validator owns this memory until both zero checks have passed. */
_Static_assert(sizeof(ResidualLog)<=sizeof(ServoZero),"no additional trace buffer");
MOTION_SWDEXPORT union { ServoZero zero; ResidualLog log; } servo_workspace;
ResidualLog *servo_residual_log;
#define servo_zero servo_workspace.zero
/* ADC16 is an MCU temperature proxy, not the magnet or sensor temperature. */
MOTION_SWDEXPORT volatile uint32_t servo_idle_env[3]; /* generation, TS, VREFINT */
MOTION_SWDEXPORT volatile int32_t servo_zero_peak[6]; /* residual, index, U,V,W, check peak */
#else
static ServoZero servo_zero;
#endif
/* Max body cycles per 50 us slot, sampled after the deadline check. */
MOTION_SWDEXPORT volatile uint32_t servo_slot_peak[20];
MOTION_SWDEXPORT volatile uint32_t servo_zero_trip[4];
/* Fault 17 detail, published only after physical shutdown. Bit mask:
 * conversion, U, V, W, residual, converted bus, published bus. */
MOTION_SWDEXPORT volatile int32_t servo_neutral_detail[9];
/* Generation is committed last. No diagnostic angle enters the controller. */
MOTION_SWDEXPORT volatile uint32_t servo_ssi_idle[17];
#define ZERO_ANALYZE(out) ServoZero_Finish(&servo_zero,(out))
#else
static SyncSamples zero_samples;
#define ZERO_ANALYZE(out) CurrentStats_Analyze(&zero_samples,(out))
#endif
static MiniAdcPrepared neutral_adc;
#ifdef MOTION_PAIRED_SAMPLING
/* Independent TIM1 triggers. ADC1 samples U,V,W,U while ADC2 samples W,U,V.
 * Avoid simultaneous sampling of the same pin. Keep regular VBAT on ADC1. */
#define SECOND_JSQR ((2U<<ADC_JSQR_JL_Pos)|(2U<<ADC_JSQR_JSQ2_Pos)|(1U<<ADC_JSQR_JSQ4_Pos))
#define FIRST_JSQR ((3U<<ADC_JSQR_JL_Pos)|(1U<<ADC_JSQR_JSQ2_Pos)|(2U<<ADC_JSQR_JSQ3_Pos))
static uint32_t second_sum[4];
static uint16_t first_low[3],second_low[4],guard_width;
static int16_t correction[4];
#ifdef FOCD_SERVO_PAIRED_ADC
/* After the discard, constrain the span before storing the low bytes.
 * The last 128 frames are independent of the fit on all seven ranks. */
static uint16_t other_min[4],other_max[4];
/* Reuse independent check storage after publication only. Capture all
 * seven ranks before any subsequent trigger can overwrite the registers. */
MOTION_SWDEXPORT union {
  uint8_t check[SYNC_CHECK][4];
  struct {
    int16_t delta[4];
    uint16_t ranks[17][8];
    /* Published only after a terminal trip, never concurrently with check[]. */
    struct {
      uint32_t magic,stage,index,flags;
      uint16_t raw[7],zero[7],bus,limit;
    } trip;
  } log;
} servo_pair;
#define other_check servo_pair.check
#define PAIR_TRIP_MAGIC 0x31544650U
enum { PAIR_MISSING=1U, PAIR_REFERENCED=2U, PAIR_LATE=4U };
_Static_assert(offsetof(__typeof__(servo_pair),log.trip)==280 &&
               sizeof(servo_pair.log.trip)==48,"paired fault ABI");
void MotionBoard_RecordPair(unsigned slot)
{
  uint16_t *v=servo_pair.log.ranks[slot];
  v[0]=ADC1->JDR1;v[1]=ADC1->JDR2;v[2]=ADC1->JDR3;v[3]=ADC1->JDR4;
  v[4]=ADC2->JDR1;v[5]=ADC2->JDR2;v[6]=ADC2->JDR3;
  v[7]=TIM1->CCER==0x111U;
}
_Static_assert(sizeof(servo_pair)==512U,"paired ADC scratch budget");
static void reset_extra_stats(void)
{
  for(unsigned k=0;k<4;k++){other_min[k]=4095;other_max[k]=0;}
}
#endif
static bool start_second_adc(void)
{
  __HAL_RCC_ADC2_CLK_ENABLE();
  ADC2->CR2=0;
  ADC2->CR1=ADC_CR1_SCAN;
  ADC2->CR2=ADC_CR2_ADON;
  HAL_Delay(1);
  ADC2->CR2|=ADC_CR2_RSTCAL;
  unsigned left=4096;
  while(ADC2->CR2&ADC_CR2_RSTCAL){if(!--left)return false;MOTION_BOARD_SPIN();}
  ADC2->CR2|=ADC_CR2_CAL;
  left=4096;
  while(ADC2->CR2&ADC_CR2_CAL){if(!--left)return false;MOTION_BOARD_SPIN();}
  ADC2->SMPR2=(8U+64U)*ADC_SAMPLETIME_7CYCLES_5|ADC_SAMPLETIME_1CYCLE_5;
  ADC2->JSQR=SECOND_JSQR;
  ADC2->SR=0;
  ADC2->CR2=ADC_CR2_ADON|ADC_EXTERNALTRIGINJECCONV_T1_TRGO|ADC_CR2_JEXTTRIG;
  return true;
}
static bool prepare_pair(const uint16_t zero[3])
{
  /* Match the rounded mA conversion, including equality at the limit. */
  if(!neutral_adc.valid)return false;
  uint32_t den=neutral_adc.current_den;
  uint32_t span=((runtime_config.foc.max_current_ma+1U)*den-den/2U-1U)/neutral_adc.current_mult;
  if(span>=1024U)return false;
  guard_width=2U*span;
  for(unsigned k=0;k<4;k++){
    uint32_t ref=zero[k==3?0:k];
    uint32_t z=(second_sum[k]+SYNC_CAL/2U)/SYNC_CAL;
    second_sum[k]=0;
#ifdef FOCD_SERVO_PAIRED_ADC
    if(z<1920U || z>2176U || other_max[k]-other_min[k]>SYNC_SPAN)return false;
    int32_t drift=0;
    for(unsigned i=0;i<SYNC_CHECK;i++){
      uint16_t x=other_min[k]+(uint8_t)(other_check[i][k]-other_min[k]);
      if(x>other_max[k])return false;
      drift+=(int32_t)x-(int32_t)z;
    }
    if(drift>SYNC_DRIFT*SYNC_CHECK || drift< -SYNC_DRIFT*SYNC_CHECK)return false;
#endif
    if(z<1024U || z>3072U || ref<1024U || ref>3072U ||
       z+48U<ref || z>ref+48U)return false;
    if(k<3)first_low[k]=ref-span;
    second_low[k]=z-span;
    correction[k]=(int32_t)ref-(int32_t)z;
  }
  return true;
}
/* Never select by residual. The median rejects a single U transient
 * within this PWM frame. Each raw sample retains its own current limit. */
static inline __attribute__((always_inline)) bool combine_u(uint16_t *a,uint16_t b,uint16_t c)
{
  if((uint32_t)(*a-first_low[0])>guard_width || (uint32_t)(b-second_low[0])>guard_width ||
     (uint32_t)(c-second_low[3])>guard_width)return false;
  int x=*a,y=b+correction[0],z=c+correction[3];
  int lo=x<y?x:y,hi=x>y?x:y;
  *a=z<lo?lo:z>hi?hi:z;
  return true;
}
static inline __attribute__((always_inline)) bool combine_phase(uint16_t *a,uint16_t b,unsigned k)
{
  if((uint32_t)(*a-first_low[k])>guard_width || (uint32_t)(b-second_low[k])>guard_width)return false;
  *a=(uint16_t)((*a+b+correction[k]+1)>>1);
  return true;
}
#elif defined(FOCD_SERVO_REVERSE_ADC)
/* Diagnostic changes only the acquisition order. Restore physical UVW at the IRQ boundary. */
#define FIRST_JSQR ((2U<<ADC_JSQR_JL_Pos)|(2U<<ADC_JSQR_JSQ2_Pos)|(1U<<ADC_JSQR_JSQ3_Pos))
#else
#define FIRST_JSQR ((2U<<ADC_JSQR_JL_Pos)|(1U<<ADC_JSQR_JSQ3_Pos)|(2U<<ADC_JSQR_JSQ4_Pos))
#endif
static volatile uint32_t tim2_high;
static volatile uint32_t last_main_us;
static uint32_t zero_count,active_seq,last_capture_us,startup_tick;
static volatile uint32_t last_bus_us,bus_started_us;
static volatile uint32_t bus_snapshot; /* One atomic raw[31:16]/mV[15:0] control sample. */
static uint32_t config_checked_ms;
static uint8_t cached_ssi[3];
static bool owns_control,stream_open,stream_close_pending,runtime_ready,guard_initialized;
static volatile bool bus_pending;
static bool bus_dma_claimed,guard_fatal;
static bool neutral_phase,neutral_armed;
static bool neutral_capture_requested,operating_prepare;
static bool adc_trace_armed;
static const MotionActuator *neutral_actuator;
static volatile uint32_t bus_dma_raw;
static void service_bus_dma(void);

#ifndef MOTION_BOARD_BUS_DMA_RAW
#define MOTION_BOARD_BUS_DMA_RAW bus_dma_raw
#endif
#ifndef MOTION_BOARD_DMA_CLEAR
#define MOTION_BOARD_DMA_CLEAR(flags) (DMA1->IFCR=(flags))
#endif

enum { DMA_BUS_FLAGS=DMA_IFCR_CGIF1, DMA_BUS_ERROR=DMA_ISR_TEIF1,
       DMA_BUS_DONE=DMA_ISR_TCIF1 };
#ifdef FOCD_MOTION_RECITAL
/* Only ADC1's low halfword carries VBAT. DMA zero-extends to the word
 * destination. Preserve the 12-bit range check and transfer-complete gate. */
#define MOTION_BUS_DMA_CCR (DMA_CCR_MSIZE_1|DMA_CCR_PSIZE_0|DMA_CCR_PL_1|DMA_CCR_TCIE|DMA_CCR_TEIE)
#elif defined(FOCD_SERVO_PAIRED_ADC)
/* ADC1 DR low halfword only. Keep main-loop completion for the servo. */
#define MOTION_BUS_DMA_CCR (DMA_CCR_MSIZE_1|DMA_CCR_PSIZE_0|DMA_CCR_PL_1)
#else
#define MOTION_BUS_DMA_CCR (DMA_CCR_MSIZE_1|DMA_CCR_PSIZE_1|DMA_CCR_PL_1)
#endif

#ifdef MOTION_PAIRED_SAMPLING
static MOTION_OUTLINE bool read_inhibited_pair(void)
{
  const uint16_t u=ADC2->JDR2,v=ADC2->JDR3,w=ADC2->JDR1,early=ADC1->JDR1;
  if(motion_board_report.state==MOTION_BOARD_ZERO_CAPTURE){
    const uint16_t b[4]={u,v,w,early};
    for(unsigned k=0;k<4;k++){
      if(!b[k] || b[k]>=4095U || (neutral_phase && (uint32_t)(b[k]-second_low[k])>guard_width))return false;
      if(zero_count>=SYNC_DISCARD && zero_count<SYNC_DISCARD+SYNC_CAL)second_sum[k]+=b[k];
#ifdef FOCD_SERVO_PAIRED_ADC
      if(zero_count>=SYNC_COUNT)return false;
      if(zero_count>=SYNC_DISCARD){
        if(b[k]<other_min[k])other_min[k]=b[k];
        if(b[k]>other_max[k])other_max[k]=b[k];
        if(zero_count>=SYNC_DISCARD+SYNC_CAL)
          other_check[zero_count-SYNC_DISCARD-SYNC_CAL][k]=(uint8_t)b[k];
      }
#endif
    }
    return true;
  }
  return u && v && w && early && u<4095 && v<4095 && w<4095 && early<4095;
}
#ifdef FOCD_SERVO_PAIRED_ADC
static inline __attribute__((always_inline)) bool read_pair(uint16_t raw[3])
#else
static MOTION_FASTCODE bool read_pair(uint16_t raw[3])
#endif
{
  if(!(ADC2->SR&ADC_SR_JEOC)){
#ifdef FOCD_SERVO_PAIRED_ADC
    /* Separate from the 128-frame scratch space, whose contents are arbitrary. */
    servo_neutral_detail[0]=256;
#endif
    return false;
  }
  ADC2->SR=0;
  if(motion_board_report.state!=MOTION_BOARD_ACTIVE || TIM1->CCER!=0x111U)
    return read_inhibited_pair();
  return combine_u(raw,ADC2->JDR2,ADC1->JDR1) &&
         combine_phase(raw+1,ADC2->JDR3,1) && combine_phase(raw+2,ADC2->JDR1,2);
}
#endif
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
#ifdef FOCD_SERVO_PAIRED_ADC
/* Do not delay shutdown to collect evidence. TIM1 and the bridge are off.
 * A missing ADC2 conversion must never borrow a prior rank. The first
 * 280 bytes are the running event ring and must survive a second fault. */
static MOTION_OUTLINE void freeze_pair_trip(void)
{
  const uint32_t code=motion_board_first_fault.code;
  const uint32_t stage=motion_board_first_fault.stage;
  if(motion_board_report.state!=MOTION_BOARD_FAULT ||
     (code!=17U && !(code==13U && motion_adc_trip.magic==0x4d415452U)) ||
     (stage!=MOTION_BOARD_ZERO_CAPTURE && stage!=MOTION_BOARD_ACTIVE))return;
  __typeof__(servo_pair.log.trip) *p=&servo_pair.log.trip;
  const bool active=stage==MOTION_BOARD_ACTIVE;
  const bool missing=code==17U && servo_neutral_detail[0]==256;
  p->magic=0U;
  p->stage=stage;
  p->index=active?(code==17U?active_seq+1U:motion_adc_trip.seq):zero_count+1U;
  p->flags=missing?PAIR_MISSING:0U;
  p->bus=(uint16_t)(code==13U?motion_adc_trip.raw[3]:motion_board_report.vbat_raw);
  p->limit=guard_width/2U;
  if(!active)motion_zero_report.result=17U;
  if(neutral_phase || active){
    p->flags|=PAIR_REFERENCED;
    p->zero[0]=second_low[3]+p->limit;p->zero[1]=first_low[1]+p->limit;
    p->zero[2]=first_low[2]+p->limit;p->zero[3]=first_low[0]+p->limit;
    p->zero[4]=second_low[2]+p->limit;p->zero[5]=second_low[0]+p->limit;
    p->zero[6]=second_low[1]+p->limit;
  }
  if(!missing){
    p->raw[0]=ADC1->JDR1;p->raw[1]=ADC1->JDR2;
    p->raw[2]=ADC1->JDR3;p->raw[3]=ADC1->JDR4;
    p->raw[4]=ADC2->JDR1;p->raw[5]=ADC2->JDR2;p->raw[6]=ADC2->JDR3;
    if((ADC1->SR|ADC2->SR)&ADC_SR_JEOC)p->flags|=PAIR_LATE;
  }
  __asm volatile("" ::: "memory");
  p->magic=PAIR_TRIP_MAGIC;
}
#endif
static void stop_sampling(void)
{
#ifdef MOTION_PAIRED_SAMPLING
  HAL_NVIC_DisableIRQ(DMA1_Channel1_IRQn);
#ifndef FOCD_SERVO_PAIRED_ADC
  if(__HAL_RCC_ADC2_IS_CLK_ENABLED())ADC2->CR2=0;
#endif
#endif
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
  if(__HAL_RCC_TIM2_IS_CLK_ENABLED())
  {
    CLEAR_BIT(TIM2->DIER,TIM_DIER_CC1IE);
    SET_BIT(TIM2->DIER,TIM_DIER_UIE); /* Keep the inhibited wall clock extended. */
  }
  /* Establish the off predicate before DRV_OFF creates an EXTI falling edge. */
  MOTION_BOARD_GPIO_CLEAR(GPIOA,PWM_UL_Pin);
  MOTION_BOARD_GPIO_CLEAR(GPIOB,PWM_VL_Pin|PWM_WL_Pin);
  CLEAR_BIT(TIM1->BDTR,TIM_BDTR_MOE);
  TIM1->CCER=0;CLEAR_BIT(TIM1->CR1,TIM_CR1_CEN);
  TIM1->CCR1=TIM1->CCR2=TIM1->CCR3=0;
  Drive_ForceOff();
#ifdef FOCD_SERVO_PAIRED_ADC
  if(__HAL_RCC_ADC2_IS_CLK_ENABLED()){
    freeze_pair_trip();
    ADC2->CR2=0;
  }
#endif
}
static MOTION_OUTLINE bool neutral_stop_requested(void)
{
  if(!neutral_capture_requested || motion_upload.commit!=MOTION_STOP)return false;
  motion_upload.commit=0U;
  motion_zero_report.phase=4U;motion_zero_report.result=MOTION_STOP;
  motion_board_report.state=MOTION_BOARD_STOPPED;
  neutral_armed=false;
  stop_sampling();
  return true;
}
static MOTION_OUTLINE void set_fault_at(uint32_t code,uint32_t point,uint32_t entry,uint32_t entry_us,
                         uint32_t previous_capture,uint32_t previous_entry,uint32_t phase)
{
  const uint32_t now=timer_us();
  const uint32_t mask=__get_PRIMASK();
  __disable_irq();
  if(motion_board_report.state==MOTION_BOARD_FAULT)
  {if(!mask)__enable_irq();return;}
  motion_board_first_fault=(MotionBoardFirstFault){
    .magic=0x3146424dU,.code=code,.stage=motion_board_report.state,.point=point,
    .entry_tim3=entry,.entry_us=entry_us,.now_us=now,.last_capture_us=previous_capture,
    .prior_entry_tim3=previous_entry,.delta_us=entry_us-previous_capture,.phase=phase,
    .tim1_cr1=TIM1->CR1,.tim1_sr=TIM1->SR,.adc_sr=ADC1->SR,
    .tim2_cnt=TIM2->CNT,.tim2_sr=TIM2->SR};
#if defined(FOCD_MOTION_ADC_TRACE)
  if(adc_trace_armed && motion_adc_trace.frozen==0U)
  {motion_adc_trace.fault=code;motion_adc_trace.frozen=1U;}
#endif
  /* Publish the terminal state before DRV_OFF creates its expected nFAULT edge. */
  motion_board_report.fault=code;
  motion_board_report.state=MOTION_BOARD_FAULT;
  if(!mask)__enable_irq();
  stop_sampling();
  MotionEndpoint_Stop();
  MotionPwm_Fault();
  stream_close_pending=stream_open; /* HAL/SPI cleanup belongs to main, never ISR. */
}
static void set_fault_point(uint32_t code,uint32_t point)
{set_fault_at(code,point,TIM3->CNT,timer_us(),last_capture_us,cadence.last_entry,TIM1->CNT);}
static MOTION_OUTLINE void set_fault(uint32_t code)
{set_fault_point(code,MOTION_BOARD_FAULT_POINT_GENERIC);}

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
  /* Classify only during inhibited preparation, before any driver setup.
   * All control modes share the measured bus; cell class only sets guards.
   * Runtime never calls Select, so a sagging 3S pack cannot become 2S. */
  MotionSupplySelection selected;
  const uint32_t mv=motion_board_report.vbat_mv;
  motion_supply_report.startup_mv=motion_supply_report.last_mv=mv;
  if(!MotionSupply_Select(mv,&selected))
  {motion_supply_report.fault=1U;return false;}
  if(runtime_config.foc.min_bus_mv>selected.min_mv)selected.min_mv=(uint16_t)runtime_config.foc.min_bus_mv;
  if(runtime_config.foc.max_bus_mv<selected.max_mv)selected.max_mv=(uint16_t)runtime_config.foc.max_bus_mv;
  if(!MotionSupply_Within(&selected,mv))
  {motion_supply_report.fault=1U;return false;}
  runtime_config.foc.min_bus_mv=selected.min_mv;
  runtime_config.foc.max_bus_mv=selected.max_mv;
  motion_supply_report.cells=selected.cells;
  motion_supply_report.min_mv=selected.min_mv;motion_supply_report.max_mv=selected.max_mv;
  return motion_board_report.vdda_mv>=3000U && motion_board_report.vdda_mv<=3550U &&
         motion_board_report.vbat_mv>=runtime_config.foc.min_bus_mv &&
         motion_board_report.vbat_mv<=runtime_config.foc.max_bus_mv &&
         motion_board_report.vdda_mv>=runtime_config.adc.vdda_mv*95U/100U &&
         motion_board_report.vdda_mv<=runtime_config.adc.vdda_mv*105U/100U;
}
/* Isolate the duplicate 120-byte commissioning snapshots from the
 * active upload/interrupt stack, including in the LTO release build. */
#if defined(FOCD_MOTION_RECITAL) || defined(FOCD_MOTION_SERVO)
MOTION_OUTLINE
#endif
static bool copy_installation(void)
{
  MotionCommission a,b;
  const volatile unsigned char *src=(const volatile unsigned char *)&motion_installation;
  unsigned char *pa=(unsigned char *)&a,*pb=(unsigned char *)&b;
  for(unsigned i=0;i<sizeof a;i++)pa[i]=src[i];
  __DMB();
  for(unsigned i=0;i<sizeof b;i++)pb[i]=src[i];
  if(memcmp(&a,&b,sizeof a))return false;
#ifdef FOCD_MOTION_SERVO
  if(a.phase_limit_ma>FOCD_MOTION_PHASE_LIMIT_MA || a.residual_limit_ma>30U ||
     a.outer.lease_ms>100U)return false;
#endif
  return MotionCommission_Config(&a,&runtime_config);
}
static void encoderless_defaults(void)
{
  /* Explicit experimental path: limits are design parameters, ADC offsets
   * are measured below. No sensor/electrical-zero commissioning bits are set. */
  runtime_config=(RuntimeConfig){.encoderless=true,
    .adc={3300,FOCD_MOTION_CURRENT_GAIN_MV_A,{2048,2048,2048},1},
    .foc={.pole_pairs=1,.direction=1,.max_delta_count=128,
          .min_bus_mv=MOTION_SUPPLY_2S_MIN_MV,.max_bus_mv=MOTION_SUPPLY_ABSOLUTE_MAX_MV,.max_current_ma=FOCD_MOTION_PHASE_LIMIT_MA,.max_residual_ma=30,
          .max_voltage_mv=400,.guard_ticks=90,.kp_q12=2458,.ki_step_q12=512},
    .motion={100,FOCD_MOTION_CONTROL_DIVIDER==2U?ENCODERLESS_MAX_DURATION_MS:3000U,FOCD_MOTION_CONTROL_DIVIDER==2U?40000U:10000U,12000,10000,-100000,100000,
             FOCD_MOTION_CONTROL_DIVIDER==2U?
               (FOCD_MOTION_PHASE_LIMIT_MA-20U<ENCODERLESS_MAX_ALIGN_MA?
                FOCD_MOTION_PHASE_LIMIT_MA-20U:ENCODERLESS_MAX_ALIGN_MA):100U,
             3000,4096,512,4}};
#ifdef FOCD_MOTION_RECITAL
  /* The dedicated recital can exceed 100000 counts over a whole score.
   * Retain the independent origin-relative tracking trip. */
  runtime_config.motion.max_position=RECITAL_POSITION_MAX;
#endif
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
  /* ADC extends overflow in interleaved mode. CC1 keeps its independent
   * high-priority 200 us deadline IRQ; overflow no longer preempts FOC. */
  TIM2->DIER=interleaved_control()?0U:TIM_DIER_UIE;TIM2->CR1=TIM_CR1_CEN;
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
#ifdef MOTION_PAIRED_SAMPLING
  if(!start_second_adc())return false;
#endif
  ADC1->CR1=ADC_CR1_SCAN;
#ifdef MOTION_PAIRED_SAMPLING
  /* ADC1 completes in 56 clocks, two clocks after ADC2. */
  _Static_assert(56U*6U+MINI_FOC_COMPARE_MAX+90U<=MINI_FOC_CC4,"paired ADC window");
  ADC1->SMPR2=(ADC1->SMPR2&~0xfffU)|73U*ADC_SAMPLETIME_1CYCLE_5|(ADC_SAMPLETIME_71CYCLES_5<<9);
#else
  /* Match standalone MOL2 to MOL3 for the servo 3S calibration.
   * The same aperture is used from Hi-Z through drive. */
  _Static_assert(3U*26U*6U+MINI_FOC_COMPARE_MAX+90U<=MINI_FOC_CC4,"3S ADC window");
  uint32_t sample=ADC_SAMPLETIME_7CYCLES_5;
  const uint32_t first=(operating_prepare
#ifdef FOCD_MOTION_SERVO
                        || neutral_capture_requested || !runtime_config.encoderless
#endif
                       ) && runtime_config.foc.min_bus_mv>=MOTION_SUPPLY_3S_MIN_MV?
    ADC_SAMPLETIME_13CYCLES_5:sample;
#ifdef FOCD_MOTION_SERVO
  if(neutral_capture_requested)sample=first;
#endif
  ADC1->SMPR2=(ADC1->SMPR2&~0xfffU)|first|(sample<<3)|(sample<<6)|
                (ADC_SAMPLETIME_71CYCLES_5<<9);
#endif
  ADC1->JSQR=FIRST_JSQR;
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
#ifdef FOCD_MOTION_SERVO
  if(next==MOTION_BOARD_ZERO_CAPTURE)ServoZero_Begin(&servo_zero);
#ifdef FOCD_SERVO_PAIRED_ADC
  if(next==MOTION_BOARD_ZERO_CAPTURE)reset_extra_stats();
#endif
#endif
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
  memset(cached_ssi,0,sizeof cached_ssi);
  last_bus_us=last_capture_us=timer_us();
  bus_snapshot=(motion_board_report.vbat_raw<<16)|motion_board_report.vbat_mv;
  bus_pending=false;
  motion_board_report.last_frame_us=last_capture_us;
  last_main_us=last_capture_us;
  MotionGuard_Init(&guard,last_capture_us,HAL_GetTick(),motion_board_report.frames);
  guard_initialized=true;
  TIM2->CCR1=(uint16_t)(TIM2->CNT+200U);
  MOTION_BOARD_TIM_CLEAR(TIM2,TIM_SR_CC1IF);
  TIM2->DIER|=TIM_DIER_CC1IE;
  motion_board_report.state=next;
#ifdef FOCD_MOTION_RECITAL
  /* During calibration the capture loop owns DMA. In active operation
   * complete it below the ADC priority and above the foreground mixer. */
  if(next==MOTION_BOARD_ACTIVE) {
    HAL_NVIC_ClearPendingIRQ(DMA1_Channel1_IRQn);
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn,2,0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  }
#endif
  ADC1->CR1|=ADC_CR1_JEOCIE;
  TIM1->CR1|=TIM_CR1_CEN;
  return motion_board_report.state==next && (GPIOA->IDR&DRV_FAULT_Pin);
}
static bool validate_calibration(void)
{
  SyncStats stats;
  SyncState result=ZERO_ANALYZE(&stats);
  motion_board_report.calibration_state=result;
  if(result!=SYNC_PASS)return false;
  for(unsigned i=0;i<3;i++)
  {
    int d=(int)stats.zero[i]-runtime_config.adc.zero[i];
    if(d< -48 || d>48)return false;
    runtime_config.adc.zero[i]=(uint16_t)stats.zero[i];
  }
  runtime_config.adc.vdda_mv=(uint16_t)motion_board_report.vdda_mv;
  runtime_config.calibration_valid=true;
  return true;
}
static MOTION_OUTLINE bool analyze_zero_round(SyncStats *stats)
{
  SyncState result=ZERO_ANALYZE(stats);
  motion_board_report.calibration_state=result;
  motion_zero_report.result=(uint32_t)result;
  return result==SYNC_PASS;
}
static MOTION_OUTLINE void save_zero_round(const uint32_t zero[3],volatile uint32_t out[3])
{for(unsigned i=0;i<3;i++)out[i]=zero[i];}
static MOTION_OUTLINE bool validate_operating_calibration(uint16_t candidate_zero[3])
{
  SyncStats stats;
  if(!analyze_zero_round(&stats))return false;
  save_zero_round(stats.zero,motion_zero_report.operating_zero);
  for(unsigned i=0;i<3;i++)
  {
    const int32_t d=(int32_t)stats.zero[i]-(int32_t)runtime_config.adc.zero[i];
    if(d< -48 || d>48){motion_zero_report.result=SYNC_BIAS;return false;}
    candidate_zero[i]=(uint16_t)stats.zero[i];
  }
  return true;
}
#ifdef FOCD_MOTION_SERVO
static MOTION_OUTLINE void diagnose_neutral_trip(const uint16_t raw[3])
{
#ifdef FOCD_SERVO_PAIRED_ADC
  uint16_t counts[4]={raw[0],raw[1],raw[2],(uint16_t)motion_board_report.vbat_raw};
  /* Use the frozen ranks, never a register read after ADC2 power-down. */
  const uint16_t *v=servo_pair.log.trip.raw;
  if(servo_pair.log.trip.magic!=PAIR_TRIP_MAGIC ||
     servo_pair.log.trip.flags!=PAIR_REFERENCED ||
     !combine_u(counts,v[5],v[0]) ||
     !combine_phase(counts+1,v[6],1) || !combine_phase(counts+2,v[4],2)){
    servo_neutral_detail[0]=128;servo_zero_trip[3]=zero_count+1U;
    return;
  }
#else
  const uint16_t counts[4]={raw[0],raw[1],raw[2],(uint16_t)motion_board_report.vbat_raw};
#endif
  const MiniFocConfig *limit=&runtime_config.foc;
  MiniAdcSample sample;
  MiniAdcResult status=MiniAdc_ConvertPrepared(&neutral_adc,counts,&sample);
  int32_t reason=0, residual=0;
  if(status!=MINI_ADC_OK)reason=1;
  else {
    for(unsigned i=0;i<3U;i++){
      residual+=sample.ma[i];
      if(sample.ma[i]>limit->max_current_ma || sample.ma[i]< -(int32_t)limit->max_current_ma)
        reason|=2<<i;
    }
    if(residual>limit->max_residual_ma || residual< -(int32_t)limit->max_residual_ma)reason|=16;
    if(sample.bus_mv<limit->min_bus_mv || sample.bus_mv>limit->max_bus_mv)reason|=32;
  }
  if(motion_board_report.vbat_mv<limit->min_bus_mv || motion_board_report.vbat_mv>limit->max_bus_mv)reason|=64;
  servo_neutral_detail[1]=status;
  for(unsigned i=0;i<3U;i++){
#ifdef FOCD_SERVO_PAIRED_ADC
    servo_zero_trip[i]=counts[i];
#else
    servo_zero_trip[i]=raw[i];
#endif
    servo_neutral_detail[2+i]=sample.ma[i];
  }
  servo_neutral_detail[5]=residual;
  servo_neutral_detail[6]=counts[3];
  servo_neutral_detail[7]=sample.bus_mv;
  servo_neutral_detail[8]=motion_board_report.vbat_mv;
  servo_zero_trip[3]=zero_count+1U;
  servo_neutral_detail[0]=reason;
}
#endif
static MOTION_OUTLINE bool neutral_sample_safe(const uint16_t raw[3])
{
  uint16_t counts[4]={raw[0],raw[1],raw[2],(uint16_t)motion_board_report.vbat_raw};
#ifdef MOTION_PAIRED_SAMPLING
  /* Use the same estimator as playback, with the independent high-Z
   * offsets. The operating-zero fit still receives unmodified ADC1 data. */
  if(!combine_u(counts,ADC2->JDR2,ADC1->JDR1) ||
     !combine_phase(counts+1,ADC2->JDR3,1) ||
     !combine_phase(counts+2,ADC2->JDR1,2))return false;
#endif
  MiniAdcSample sample;
  if(MiniAdc_ConvertPrepared(&neutral_adc,counts,&sample)!=MINI_ADC_OK)return false;
  const int32_t residual=sample.ma[0]+sample.ma[1]+sample.ma[2];
#ifdef FOCD_SERVO_MONITOR
  int32_t previous=servo_zero_peak[0];
  if((residual<0?-residual:residual)>(previous<0?-previous:previous)){
    servo_zero_peak[0]=residual;
    servo_zero_peak[1]=zero_count+1U;
    for(unsigned i=0;i<3;i++)servo_zero_peak[2+i]=raw[i];
  }
#endif
  for(unsigned i=0;i<3;i++)
  {
    int32_t ma=sample.ma[i];if(ma<0)ma=-ma;
    if((uint32_t)ma>runtime_config.foc.max_current_ma)return false;
  }
  return residual>=-(int32_t)runtime_config.foc.max_residual_ma &&
         residual<=(int32_t)runtime_config.foc.max_residual_ma &&
         sample.bus_mv>=runtime_config.foc.min_bus_mv &&
         sample.bus_mv<=runtime_config.foc.max_bus_mv &&
         motion_board_report.vbat_mv>=runtime_config.foc.min_bus_mv &&
         motion_board_report.vbat_mv<=runtime_config.foc.max_bus_mv;
}
static MOTION_OUTLINE bool approve_operating_zero(const uint16_t candidate_zero[3])
{
  MiniAdcConfig candidate=runtime_config.adc;
  uint16_t counts[4];
  for(unsigned k=0;k<3U;k++)counts[k]=candidate.zero[k]=candidate_zero[k];
  counts[3]=(uint16_t)motion_board_report.vbat_raw;
  MiniAdcPrepared prepared;
  if(MiniAdc_Prepare(&candidate,&prepared)!=MINI_ADC_OK)return false;
  uint32_t total_codes=0U;
  for(unsigned k=0;k<3U;k++)
  {
    int32_t delta=(int32_t)candidate.zero[k]-runtime_config.adc.zero[k];
    total_codes+=(uint32_t)(delta<0?-delta:delta);
  }
  /* A candidate may not absorb more total offset than the original residual
   * budget. This also rejects opposite-sign corrections that cancel in sum. */
  if((uint64_t)total_codes*candidate.vdda_mv*1000U>
     (uint64_t)runtime_config.foc.max_residual_ma*4095U*candidate.gain_mv_per_a)return false;
  for(unsigned n=SYNC_DISCARD+SYNC_CAL;n<SYNC_COUNT;n++)
  {
#ifdef FOCD_MOTION_SERVO
    for(unsigned k=0;k<3U;k++)counts[k]=ServoZero_Check(&servo_zero,n-SYNC_DISCARD-SYNC_CAL,k);
#else
    for(unsigned k=0;k<3U;k++)counts[k]=zero_samples.uvw[n][k];
#endif
#ifdef FOCD_SERVO_PAIRED_ADC
    uint16_t b[4];
    for(unsigned k=0;k<4;k++)
      b[k]=other_min[k]+(uint8_t)(other_check[n-SYNC_DISCARD-SYNC_CAL][k]-other_min[k]);
    if(!combine_u(counts,b[0],b[3]) || !combine_phase(counts+1,b[1],1) ||
       !combine_phase(counts+2,b[2],2))return false;
#endif
    MiniAdcSample check;
    if(MiniAdc_ConvertPrepared(&prepared,counts,&check)!=MINI_ADC_OK)return false;
    int32_t residual=0;
    for(unsigned k=0;k<3U;k++)
    {
      if(check.ma[k]>runtime_config.foc.max_current_ma ||
         check.ma[k]<-(int32_t)runtime_config.foc.max_current_ma)return false;
      residual+=check.ma[k];
    }
    if(residual>runtime_config.foc.max_residual_ma ||
       residual<-(int32_t)runtime_config.foc.max_residual_ma)return false;
#ifdef FOCD_SERVO_MONITOR
    if((residual<0?-residual:residual)>servo_zero_peak[5])
      servo_zero_peak[5]=residual<0?-residual:residual;
#endif
  }
#ifdef FOCD_MOTION_SERVO
  if(!operating_prepare)return true; /* MOL2 checks the same limits without publishing. */
#endif
  for(unsigned k=0;k<3U;k++)runtime_config.operating_zero[k]=candidate.zero[k];
  runtime_config.operating_zero_valid=true;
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
#ifdef MOTION_PAIRED_SAMPLING
     !__HAL_RCC_ADC2_IS_CLK_ENABLED() || ADC2->JSQR!=SECOND_JSQR ||
     (ADC2->CR2&(ADC_CR2_ADON|ADC_CR2_JEXTSEL|ADC_CR2_JEXTTRIG))!=
        (ADC_CR2_ADON|ADC_EXTERNALTRIGINJECCONV_T1_TRGO|ADC_CR2_JEXTTRIG) ||
#endif
     !(ADC1->CR1&ADC_CR1_JEOCIE) || !(ADC1->CR2&ADC_CR2_JEXTTRIG) ||
     !(ADC1->CR2&ADC_CR2_DMA) || !__HAL_RCC_DMA1_IS_CLK_ENABLED() ||
     (ADC1->CR2&ADC_CR2_JEXTSEL)!=ADC_EXTERNALTRIGINJECCONV_T1_TRGO ||
     ADC1->JSQR!=FIRST_JSQR ||
     (GPIOA->ODR&DRV_OFF_Pin) || (GPIOA->IDR&DRV_OFF_Pin) ||
     !(GPIOA->IDR&DRV_FAULT_Pin))return false;
  if(state==MOTION_BOARD_ZERO_CAPTURE && neutral_phase && neutral_armed)
    return (TIM1->BDTR&(TIM_BDTR_MOE|TIM_BDTR_BKE|TIM_BDTR_BKP|TIM_BDTR_AOE))==
             (TIM_BDTR_MOE|TIM_BDTR_BKE) && TIM1->CCER==0x111U &&
           TIM1->CCR1==900U && TIM1->CCR2==900U && TIM1->CCR3==900U &&
           (GPIOA->ODR&PWM_UL_Pin) && (GPIOA->IDR&PWM_UL_Pin) &&
           ((GPIOB->ODR&GPIOB->IDR)&(PWM_VL_Pin|PWM_WL_Pin))==(PWM_VL_Pin|PWM_WL_Pin);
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
  motion_supply_report=(MotionSupplyReport){.abi=1U};
  Drive_ForceOff();
  bus_pending=bus_dma_claimed=false;bus_dma_raw=0U;
  owns_control=stream_open=stream_close_pending=runtime_ready=guard_initialized=guard_fatal=false;
  motion_installation=(MotionCommission){0};
  motion_board_first_fault=(MotionBoardFirstFault){0};
  motion_driver_setup=(MotionDriverSetup){0};
  motion_zero_report=(MotionZeroReport){0};
#ifdef FOCD_MOTION_SERVO
#ifdef FOCD_SERVO_MONITOR
#ifdef FOCD_SERVO_PAIRED_ADC
  servo_pair.log.trip.magic=0U;
#endif
  servo_residual_log=NULL;
  servo_workspace.log.magic=0;
  for(unsigned i=0;i<3;i++)servo_idle_env[i]=0;
  for(unsigned i=0;i<6;i++)servo_zero_peak[i]=0;
#endif
  for(unsigned i=0;i<4;i++)servo_zero_trip[i]=0;
  for(unsigned i=0;i<9;i++)servo_neutral_detail[i]=0;
  for(unsigned i=0;i<20;i++)servo_slot_peak[i]=0;
#endif
  motion_adc_trace=(MotionAdcTrace){.magic=0x31525441U}; /* ATR1 */
  adc_trace_armed=false;
  neutral_phase=neutral_armed=neutral_capture_requested=operating_prepare=false;neutral_actuator=NULL;
  config_checked_ms=0U;
  motion_board_report=(MotionBoardReport){.version=1,.state=MOTION_BOARD_IDLE};
}
bool MotionBoard_OwnsControl(void){return owns_control;}
#ifdef FOCD_MOTION_RECITAL
/* Keep commissioning locals off the active score-upload stack. */
static MOTION_OUTLINE void supervise_board(IWDG_HandleTypeDef *watchdog,uint32_t now_ms);
MOTION_OUTLINE
#endif
void MotionBoard_Poll(IWDG_HandleTypeDef *watchdog,uint32_t now_ms)
{
  /* DMA ownership/provenance is low-rate work. ADC still rejects transfer
   * errors and bus age every 50 us; publication below is one atomic commit. */
#ifndef FOCD_MOTION_RECITAL
  if(interleaved_control() && motion_board_report.state==MOTION_BOARD_ACTIVE && bus_pending)
    service_bus_dma();
#endif
  MotionEndpoint_Publish(); /* One bounded telemetry group, never in ADC IRQ. */
#ifdef FOCD_MOTION_RECITAL
  if(motion_board_report.state==MOTION_BOARD_ACTIVE)MotionEndpoint_Refill();
  supervise_board(watchdog,now_ms);
}
static void supervise_board(IWDG_HandleTypeDef *watchdog,uint32_t now_ms)
{
#endif
  /* Main progress is a main-owned heartbeat, independent of whether a
   * multi-register supervision read was preempted by a healthy ADC frame. */
  if(guard_initialized && !guard_fatal)last_main_us=timer_us();
  if(!owns_control)
  {
    if(motion_board_report.state!=MOTION_BOARD_IDLE)return;
    uint32_t request=motion_board_report.request;
#ifdef FOCD_MOTION_SERVO
    if(request==MOTION_BOARD_SSI_FAST || request==MOTION_BOARD_SSI_SLOW){
      motion_board_report.request=0;
      if(!isolated() || !BenchSafety_DiagnosticsAllowed(now_ms)){set_fault(1);return;}
      motion_board_report.spi_result=MiniSpi_InhibitedRead(&servo_ssi_idle[1],request==MOTION_BOARD_SSI_SLOW);
      if(motion_board_report.spi_result || !isolated()){set_fault(5);return;}
      ++servo_ssi_idle[0];
      return;
    }
#endif
    if(request==MOTION_BOARD_SUPPLY_REQUEST)
    {
      motion_board_report.request=0U;
      /* Safe even if a battery is unexpectedly present: no SPI driver
       * setup, timer start, endpoint binding or DRV_OFF release occurs. */
      if(!isolated() || !BenchSafety_DiagnosticsAllowed(now_ms))
      {set_fault(1U);return;}
      motion_supply_report=(MotionSupplyReport){.abi=1U};
      encoderless_defaults();
      if(!read_supply()){set_fault(4U);return;}
#ifdef FOCD_SERVO_MONITOR
      /* Inhibited MVP1 only. 239.5 ADC clocks at 12 MHz, TSVREFE already
       * settled by read_supply(). Do not insert ranks in the PWM sequence. */
      uint32_t ts;
      ADC1->SMPR1|=7U<<18;
      if(!regular_average(16,&ts) || ts==0 || ts>=4095 || !isolated()){set_fault(4U);return;}
      servo_idle_env[1]=ts;
      servo_idle_env[2]=motion_board_report.vref_raw;
      ++servo_idle_env[0];
#endif
      return;
    }
    if(request!=MOTION_BOARD_REQUEST && request!=MOTION_BOARD_ENCODERLESS_REQUEST &&
       request!=MOTION_BOARD_SENSOR_CAL_REQUEST &&
       request!=MOTION_BOARD_NEUTRAL_DIAG_REQUEST && request!=MOTION_BOARD_OPERATING_ZERO_REQUEST)return;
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
    if(request==MOTION_BOARD_ENCODERLESS_REQUEST || request==MOTION_BOARD_SENSOR_CAL_REQUEST ||
       request==MOTION_BOARD_NEUTRAL_DIAG_REQUEST || request==MOTION_BOARD_OPERATING_ZERO_REQUEST)
      encoderless_defaults();
    else if(!copy_installation()){set_fault(3);return;}
    if(request==MOTION_BOARD_SENSOR_CAL_REQUEST)runtime_config.sensor_tracking=true;
#ifdef FOCD_SERVO_PAIRED_ADC
    if(request!=MOTION_BOARD_NEUTRAL_DIAG_REQUEST && request!=MOTION_BOARD_OPERATING_ZERO_REQUEST)
    {set_fault(1);return;}
#endif
    runtime_config.control_divider=FOCD_MOTION_CONTROL_DIVIDER;
    runtime_config.allow_weak_magnet=FOCD_MOTION_ALLOW_WEAK_MAGNET!=0;
    if(interleaved_control())
    {
      /* ADC/STOP stay at 20 kHz; current PI integrates at 10 kHz. */
      if(runtime_config.foc.ki_step_q12>2048U){set_fault(3);return;}
      runtime_config.foc.ki_step_q12*=2U;
      if(runtime_config.encoderless)runtime_config.sensor_tracking=true;
      else
      {
        /* This build consumes the independently measured PWM-active zeros
         * from its installation profile; the preparation refreshes Hi-Z. */
        for(unsigned k=0;k<3U;k++)runtime_config.operating_zero[k]=runtime_config.adc.zero[k];
        runtime_config.operating_zero_valid=true;
      }
    }
    operating_prepare=request==MOTION_BOARD_OPERATING_ZERO_REQUEST;
    neutral_capture_requested=operating_prepare || request==MOTION_BOARD_NEUTRAL_DIAG_REQUEST;
    motion_zero_report=(MotionZeroReport){0};
    if(neutral_capture_requested)motion_zero_report.phase=1U;
    if(!read_supply()){set_fault(4);return;}
#ifdef FOCD_SERVO_PAIRED_ADC
    if(runtime_config.foc.min_bus_mv!=MOTION_SUPPLY_3S_MIN_MV){set_fault(4);return;}
#endif
    uint32_t before[9]={0},after[9]={0};
    MiniSpiResult spi=MiniSpi_SyncDriver(before,after,runtime_config.adc.gain_mv_per_a);
    motion_driver_setup.gain_mv_a=runtime_config.adc.gain_mv_per_a;
    for(unsigned i=0;i<9U;i++)
    {motion_driver_setup.before[i]=before[i];motion_driver_setup.after[i]=after[i];}
    motion_driver_setup.spi_result=spi;
    motion_board_report.spi_result=spi;
    if(spi!=MINI_SPI_OK || motion_board_report.state==MOTION_BOARD_FAULT){set_fault(5);return;}
#ifdef MOTION_PAIRED_SAMPLING
    memset(second_sum,0,sizeof second_sum);
#endif
    zero_count=0;neutral_phase=neutral_armed=false;
    if(!start_stream(MOTION_BOARD_ZERO_CAPTURE))
    {set_fault_point(6U,MOTION_BOARD_FAULT_POINT_START_STREAM);return;}
    return;
  }
  uint32_t state=motion_board_report.state;
  if((state==MOTION_BOARD_ZERO_CAPTURE || state==MOTION_BOARD_ZERO_ANALYZE) &&
     neutral_stop_requested())return;
  /* This board owns the timer/mux configuration. Main checks its immutable
   * structure at 1 kHz; arm() revalidates it before any phase is enabled. */
  if(state==MOTION_BOARD_ACTIVE && now_ms-config_checked_ms>=1U)
  {
    config_checked_ms=now_ms;
    if(!MotionPwm_ConfigurationValid()){set_fault(23U);return;}
  }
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
    if(!neutral_phase)
    {
      if(!neutral_capture_requested)
      {
        if(!validate_calibration()){set_fault(8);return;}
        const MotionActuator *actuator=MotionPwm_Bind(true);
        if(!MotionEndpoint_Init(&runtime_config,actuator,true)){set_fault(8);return;}
        runtime_ready=true;active_seq=0;
        if(!start_stream(MOTION_BOARD_ACTIVE))
        {set_fault_point(6U,MOTION_BOARD_FAULT_POINT_START_STREAM);return;}
        return;
      }
      SyncStats stats;
      if(!analyze_zero_round(&stats)){set_fault(8);return;}
      save_zero_round(stats.zero,motion_zero_report.highz_zero);
      for(unsigned i=0;i<3;i++)
      {
        const int32_t d=(int32_t)stats.zero[i]-(int32_t)runtime_config.adc.zero[i];
        if(d< -48 || d>48){motion_zero_report.result=SYNC_BIAS;set_fault(8);return;}
      }
      motion_zero_report.phase=2U;motion_zero_report.result=0U;
      for(unsigned i=0;i<3;i++)runtime_config.adc.zero[i]=(uint16_t)stats.zero[i];
      runtime_config.adc.vdda_mv=(uint16_t)motion_board_report.vdda_mv;
      if(MiniAdc_Prepare(&runtime_config.adc,&neutral_adc)!=MINI_ADC_OK)
      {motion_zero_report.result=SYNC_BIAS;set_fault(8);return;}
#ifdef MOTION_PAIRED_SAMPLING
      if(!prepare_pair(runtime_config.adc.zero)){set_fault(8);return;}
#endif
      neutral_phase=true;neutral_armed=false;zero_count=0U;
      neutral_actuator=MotionPwm_Bind(true);
      if(!start_stream(MOTION_BOARD_ZERO_CAPTURE))
      {set_fault_point(6U,MOTION_BOARD_FAULT_POINT_START_STREAM);return;}
      return;
    }
    uint16_t candidate_zero[3]; /* Private publication source; SWD report is telemetry. */
    if(!neutral_capture_requested || !validate_operating_calibration(candidate_zero)){set_fault(8);return;}
#ifdef FOCD_MOTION_SERVO
#ifdef FOCD_SERVO_PAIRED_ADC
    if(!prepare_pair(candidate_zero)){motion_zero_report.result=SYNC_BIAS;set_fault(8);return;}
#endif
    if(!approve_operating_zero(candidate_zero))
#else
    if(operating_prepare && !approve_operating_zero(candidate_zero))
#endif
    {motion_zero_report.result=SYNC_BIAS;set_fault(8);return;}
#ifdef FOCD_MOTION_RECITAL
    if(operating_prepare && !prepare_pair(candidate_zero)){set_fault(8);return;}
#endif
    motion_zero_report.phase=3U;motion_zero_report.result=SYNC_PASS;
    if(operating_prepare)
    {
      const MotionActuator *actuator=MotionPwm_Bind(true);
      if(!MotionEndpoint_Init(&runtime_config,actuator,true)){set_fault(8);return;}
      runtime_ready=true;active_seq=0U;
#ifdef FOCD_SERVO_MONITOR
      servo_workspace.log=(ResidualLog){.magic=0x33434441U}; /* ADC3 log format */
#ifdef FOCD_SERVO_PAIRED_ADC
      servo_pair.log.trip.magic=0U;servo_pair.log.trip.flags=0U;
      for(unsigned k=0;k<4;k++)servo_pair.log.delta[k]=(int16_t)correction[k];
#endif
      servo_residual_log=&servo_workspace.log;
#endif
#if defined(FOCD_MOTION_ADC_TRACE)
      /* MOL3 has passed both zero rounds and its explicit publication checks.
       * Reuse the calibration buffer only after its final consumer is done. */
      adc_trace_armed=true;
#endif
      if(!start_stream(MOTION_BOARD_ACTIVE))
      {set_fault_point(6U,MOTION_BOARD_FAULT_POINT_START_STREAM);return;}
      return;
    }
    motion_board_report.state=MOTION_BOARD_STOPPED;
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
  const uint32_t endpoint_state=motion_endpoint_report.state;
  const bool enabled=state==MOTION_BOARD_ACTIVE || state==MOTION_BOARD_ZERO_CAPTURE;
  const bool healthy=enabled ? sampling_health(state) : isolated();
  const bool watchdog_valid=watchdog_ok(watchdog);
  /* The output predicate stays valid across ordinary PWM frames. Discard
   * only state transitions; a changing frame counter is expected progress. */
  if(state!=motion_board_report.state || endpoint_state!=motion_endpoint_report.state)return;
  uint32_t frames,last;
  do {frames=motion_board_report.frames;last=motion_board_report.last_frame_us;}
  while(frames!=motion_board_report.frames);
#ifdef FOCD_MOTION_RECITAL
  /* The caller's tick predates packet validation and mixing, possibly by
   * several IRQs. Sample both independent clocks at the guard itself. */
  now_ms=HAL_GetTick();
#endif
  const uint32_t now=timer_us();
  MotionGuardDecision decision=MotionGuard_Poll(&guard,now,now_ms,frames,last,enabled,
                                               healthy,watchdog_valid,!enabled && isolated());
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
static MOTION_OUTLINE void service_bus_dma(void)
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
    const uint32_t mv=(value*runtime_config.adc.vdda_mv*13U+2047U)/4095U;
    motion_supply_report.last_mv=mv;
    if(!bus_pending || motion_board_report.state==MOTION_BOARD_FAULT)return;
    if(mv<runtime_config.foc.min_bus_mv || mv>runtime_config.foc.max_bus_mv)
    {
      motion_supply_report.fault=2U;
      motion_board_report.vbat_raw=value;motion_board_report.vbat_mv=mv;
      set_fault(18U);return;
    }
    /* Publish the inseparable control pair first, freshness second. ADC
     * may see new data with the older conservative age, never the reverse.
     * No main-context IRQ mask can delay JEOC/preload admission here. */
    bus_snapshot=(value<<16)|mv;
    motion_board_report.vbat_raw=value;motion_board_report.vbat_mv=mv;
    last_bus_us=bus_started_us;
    MOTION_BOARD_DMA_CLEAR(DMA_BUS_FLAGS);
    bus_pending=false;
  }
}
#ifdef FOCD_MOTION_RECITAL
void DMA1_Channel1_IRQHandler(void)
{
  if(motion_board_report.state==MOTION_BOARD_ACTIVE && bus_pending)
    service_bus_dma();
  else MOTION_BOARD_DMA_CLEAR(DMA_BUS_FLAGS);
}
#endif
static MOTION_OUTLINE void start_bus_dma(uint32_t now)
{
  /* Clearing EOC discards any earlier conversion status. DMA TC below is the
   * only event that publishes a new bus reading. */
  MOTION_BOARD_ADC_CLEAR(ADC_SR_EOC);
  MOTION_BOARD_DMA_CLEAR(DMA_BUS_FLAGS);
  ADC1->SQR3=3U;
  DMA1_Channel1->CNDTR=1U;
  DMA1_Channel1->CCR|=DMA_CCR_EN;
  bus_started_us=now;bus_pending=true;
  SET_BIT(ADC1->CR2,ADC_CR2_SWSTART);
}
#if defined(FOCD_MOTION_ADC_TRACE)
#if defined(__GNUC__)
static inline __attribute__((always_inline)) void trace_adc_frame(const uint16_t raw[3],uint32_t now,
#else
static inline void trace_adc_frame(const uint16_t raw[3],uint32_t now,
#endif
                                   uint32_t phase,bool pwm_active)
{
  if(adc_trace_armed && motion_adc_trace.frozen==0U)
  {
    const uint32_t slot=motion_adc_trace.head;
    zero_samples.uvw[slot][0]=raw[0];zero_samples.uvw[slot][1]=raw[1];
    zero_samples.uvw[slot][2]=raw[2];
    zero_samples.time_us[slot]=(uint16_t)now;
    zero_samples.timer[slot]=(uint16_t)((phase&0x7fffU)|(pwm_active?0x8000U:0U));
    motion_adc_trace.active_frames++;
    motion_adc_trace.last_seq=motion_adc_trace.active_frames;
    motion_adc_trace.head=(slot+1U==SYNC_COUNT)?0U:slot+1U;
    if(motion_adc_trace.count<SYNC_COUNT)motion_adc_trace.count++;
  }
}
#endif
static MOTION_OUTLINE void capture_zero_frame(const uint16_t raw[3],uint16_t entry,
    uint32_t now,uint32_t phase,bool down,bool update,
    uint32_t previous_capture,uint32_t previous_entry)
{
    if(zero_count>=SYNC_COUNT || !(GPIOA->IDR&DRV_FAULT_Pin) ||
       (!neutral_phase && !running_highz()) ||
       (neutral_phase && !neutral_armed && !running_highz()))
    {set_fault(10);return;}
    if(neutral_phase)
    {
#ifndef FOCD_MOTION_SERVO
      for(unsigned i=0;i<3;i++)zero_samples.uvw[zero_count][i]=raw[i];
      zero_samples.time_us[zero_count]=(uint16_t)now;
      zero_samples.timer[zero_count]=(uint16_t)(phase|0x8000U);
#endif
      if(now-last_bus_us>BUS_MAX_AGE_US)
      {motion_zero_report.result=18U;set_fault(18U);return;}
      if(!neutral_sample_safe(raw)){
        motion_zero_report.result=17U;set_fault(17U);
#ifdef FOCD_MOTION_SERVO
        diagnose_neutral_trip(raw);
#endif
        return;
      }
    }
    if(neutral_phase)
    {
      if(!MotionPwm_SampleBeginAt(entry,(uint16_t)phase,down,update) ||
         !MotionPwm_SetDeadline(entry,(uint16_t)cadence.budget))
      {set_fault_at(11U,MOTION_BOARD_FAULT_POINT_PWM_ADMISSION,entry,now,
                    previous_capture,previous_entry,phase);return;}
      bool complete;
      if(!neutral_armed)
      {
        if(!neutral_actuator || !neutral_actuator->arm())
        {set_fault(13U);return;}
        neutral_armed=true;complete=true;
      }
      else complete=neutral_actuator && neutral_actuator->apply((const uint16_t[3]){900U,900U,900U});
      if(!complete || !MotionPwm_FrameComplete())
      {set_fault(13U);return;}
#ifdef FOCD_MOTION_SERVO
      /* Charge the work to this frame, but keep it off the preload path. */
      ServoZero_Push(&servo_zero,zero_count,raw,(uint16_t)now,(uint16_t)(phase|0x8000U));
#endif
      if(bus_pending)service_bus_dma();
      if(motion_board_report.state==MOTION_BOARD_FAULT)return;
      if(!bus_pending && ((zero_count+1U)%BUS_REFRESH_FRAMES)==BUS_REFRESH_PHASE)
        start_bus_dma(now);
      if(!MotionCadence_EndCommitted(&cadence,(uint16_t)TIM3->CNT,
            (TIM1->SR&TIM_SR_UIF)!=0,(ADC1->SR&ADC_SR_JEOC)!=0,true))
      {set_fault_at(13U,MOTION_BOARD_FAULT_POINT_FRAME_END,entry,now,
                    previous_capture,previous_entry,phase);return;}
      motion_board_report.max_cycles=cadence.max_body;
      motion_board_report.cadence_min=cadence.min_period;
      motion_board_report.cadence_max=cadence.max_period;
    }
    else
    {
      MOTION_BOARD_TIM_CLEAR(TIM1,TIM_SR_UIF);
#ifdef FOCD_MOTION_SERVO
      ServoZero_Push(&servo_zero,zero_count,raw,(uint16_t)now,(uint16_t)(phase|0x8000U));
#endif
      if(!MotionCadence_End(&cadence,(uint16_t)TIM3->CNT,
            (TIM1->SR&TIM_SR_UIF)!=0,(ADC1->SR&ADC_SR_JEOC)!=0))
      {set_fault_at(11U,MOTION_BOARD_FAULT_POINT_ZERO_END,entry,now,
                    previous_capture,previous_entry,phase);return;}
    }
#ifndef FOCD_MOTION_SERVO
    if(!neutral_phase)
    {
      for(unsigned i=0;i<3;i++)zero_samples.uvw[zero_count][i]=raw[i];
      zero_samples.time_us[zero_count]=(uint16_t)now;
      zero_samples.timer[zero_count]=(uint16_t)(phase|0x8000U);
    }
#endif
    ++zero_count;
    if(neutral_capture_requested)++motion_board_report.frames;
    else motion_board_report.frames=zero_count;
    if(!refresh_deadline(now))return;
    if(zero_count==SYNC_COUNT)
    {
      motion_board_report.state=MOTION_BOARD_ZERO_ANALYZE;
      neutral_armed=false;
      stop_sampling(); /* Main owns SPI release, statistics, and second preparation. */
    }
    return;
  }
MOTION_FASTCODE void MotionBoard_AdcIRQ(void)
{
  if(!(ADC1->SR&ADC_SR_JEOC))return;
  const uint16_t entry=(uint16_t)TIM3->CNT;
  /* Budget phase and reference timer describe the same IRQ boundary. The
   * extended wall-clock reader may be preempted at TIM2 overflow; placing it
   * before this phase read previously deducted that latency twice. */
  const uint32_t phase=TIM1->CNT;
  const bool down=(TIM1->CR1&TIM_CR1_DIR)!=0,update=(TIM1->SR&TIM_SR_UIF)!=0;
#ifdef MOTION_PAIRED_SAMPLING
  uint16_t raw[3]={(uint16_t)ADC1->JDR4,(uint16_t)ADC1->JDR2,(uint16_t)ADC1->JDR3};
#elif defined(FOCD_SERVO_REVERSE_ADC)
  const uint16_t raw[3]={(uint16_t)ADC1->JDR3,(uint16_t)ADC1->JDR2,(uint16_t)ADC1->JDR1};
#else
  const uint16_t raw[3]={(uint16_t)ADC1->JDR1,(uint16_t)ADC1->JDR2,(uint16_t)ADC1->JDR3};
#endif
  const uint32_t state=motion_board_report.state;
  if(interleaved_control() && (TIM2->SR&TIM_SR_UIF)
#if defined(FOCD_MOTION_RECITAL) || defined(FOCD_MOTION_SERVO)
     /* timer_us accounts for a pending wrap. Commit the carry in slot 12
      * within 1 ms (slot 18 on the paired bench), away from saturated FOC slots. */
#ifdef FOCD_SERVO_PAIRED_ADC
     && (state!=MOTION_BOARD_ACTIVE || active_seq%20U==18U)
#else
     && (state!=MOTION_BOARD_ACTIVE || active_seq%20U==12U)
#endif
#endif
    )
  {
    const uint32_t mask=__get_PRIMASK();__disable_irq();
    if(TIM2->SR&TIM_SR_UIF)
    {MOTION_BOARD_TIM_CLEAR(TIM2,TIM_SR_UIF);tim2_high+=0x10000U;}
    if(!mask)__enable_irq();
  }
  const uint32_t now=timer_us();
  MOTION_BOARD_ADC_CLEAR(ADC_SR_JEOC);
  /* DMA transfer errors dominate output immediately; a valid completed bus
   * sample is published after the preload, for use on the following frame. */
  if(bus_pending && (DMA1->ISR&DMA_BUS_ERROR)){set_fault(22U);return;}
  if(motion_board_report.state==MOTION_BOARD_FAULT)return;
  if(state!=MOTION_BOARD_ZERO_CAPTURE && state!=MOTION_BOARD_ACTIVE)return;
  /* In the interleaved build, ADC owns the main-progress check every 50 us.
   * The higher-priority TIM2 ISR still independently enforces its 200 us
   * frame compare, but overflow extension no longer interrupts FOC with it. */
  if(interleaved_control() && now-last_main_us>=200000U)
  {set_fault(21);return;}
#ifdef MOTION_PAIRED_SAMPLING
  if(!read_pair(raw)){set_fault(17U);return;}
#endif
  if(state==MOTION_BOARD_ZERO_CAPTURE && neutral_stop_requested())return;
  const bool previous=cadence.seen;
  const uint32_t previous_capture=last_capture_us,previous_entry=cadence.last_entry;
  if(!MotionCadence_Begin(&cadence,entry,true,down,update,phase))
  {
    set_fault_at(11U,MOTION_BOARD_FAULT_POINT_CADENCE_BEGIN,entry,now,
                 previous_capture,previous_entry,phase);return;
  }
  if(previous && (now-previous_capture<48U || now-previous_capture>52U))
  {
    set_fault_at(11U,MOTION_BOARD_FAULT_POINT_CADENCE_DELTA,entry,now,
                 previous_capture,previous_entry,phase);return;
  }
  last_capture_us=now;
  if(state==MOTION_BOARD_ZERO_CAPTURE)
  {
    capture_zero_frame(raw,entry,now,phase,down,update,previous_capture,previous_entry);
    return;
  }
  const uint32_t current_bus=bus_snapshot;
  if(now-last_bus_us>BUS_MAX_AGE_US ||
     (uint16_t)current_bus<runtime_config.foc.min_bus_mv ||
     (uint16_t)current_bus>runtime_config.foc.max_bus_mv)
  {set_fault(18);return;}
  if(!MotionPwm_SampleBeginAt(entry,(uint16_t)phase,down,update) ||
     !MotionPwm_SetDeadline(entry,(uint16_t)cadence.budget))
  {
    set_fault_at(11U,MOTION_BOARD_FAULT_POINT_PWM_ADMISSION,entry,now,
                 previous_capture,previous_entry,phase);return;
  }
  const bool sample_pwm_active=TIM1->CCER==0x111U;
#if defined(FOCD_MOTION_ADC_TRACE)
  trace_adc_frame(raw,now,phase,sample_pwm_active);
#endif
#ifndef FOCD_MOTION_SERVO
  uint8_t ssi[3]={0};
#endif
  const bool ssi_updated=!interleaved_control() || (active_seq&1U)==0U;
  /* Interleave all acquisition work on SSI frames. The 7 us regular bus
   * conversion completes during SSI/runtime, so its TC validation normally
   * stays off the next FOC frame. Injected data was captured above. */
  if(interleaved_control() && ssi_updated && !bus_pending &&
     /* SSI slot 7 avoids the speed estimator on slot 5. Both remain odd;
      * DMA completes here without sharing the following FOC slot. */
     ((active_seq+1U)%BUS_REFRESH_FRAMES)==7U)
    start_bus_dma(now);
  if(!runtime_config.encoderless || runtime_config.sensor_tracking)
  {
    if(ssi_updated)
    {
      MiniSpiResult spi=MiniSpi_StreamRead(cached_ssi);
      if(spi!=MINI_SPI_OK){motion_board_report.spi_result=spi;set_fault(12);return;}
    }
#ifndef FOCD_MOTION_SERVO
    for(unsigned k=0;k<3U;k++)ssi[k]=cached_ssi[k];
#endif
  }
  ++active_seq;
  RuntimeInput input={.seq=active_seq,.time_us=active_seq*50U,
    .adc={raw[0],raw[1],raw[2],(uint16_t)(current_bus>>16)},
#ifdef FOCD_MOTION_SERVO
    .ssi={cached_ssi[0],cached_ssi[1],cached_ssi[2]},
#else
    .ssi={ssi[0],ssi[1],ssi[2]},
#endif
    .fresh=true,.driver_ok=true,.calibration_valid=true,
    .ssi_idle_high=true,.pwm_active=sample_pwm_active,.ssi_updated=ssi_updated};
  MotionEndpoint_Step(&input);
  const bool frame_complete=MotionPwm_FrameComplete();
  if(bus_pending && !interleaved_control())service_bus_dma();
  if(motion_board_report.state==MOTION_BOARD_FAULT)return;
  /* Submit the low-rate regular conversion only after the PWM preload.
   * RM0008 11.3.9: injected conversions preempt/restart a regular channel;
   * a delayed VBAT result stays pending until DMA TC proves its provenance.
   * Cadence below still accounts for this work in the unchanged 3300 limit. */
  if(!interleaved_control() && frame_complete && motion_board_report.state==MOTION_BOARD_ACTIVE &&
     motion_endpoint_report.state!=ENDPOINT_FAULT && !bus_pending &&
     (active_seq%BUS_REFRESH_FRAMES)==BUS_REFRESH_PHASE)
    start_bus_dma(now);
  const uint16_t finish=(uint16_t)TIM3->CNT;
  if(motion_endpoint_report.state==ENDPOINT_FAULT ||
     !MotionCadence_EndCommitted(&cadence,finish,
          (TIM1->SR&TIM_SR_UIF)!=0,(ADC1->SR&ADC_SR_JEOC)!=0,frame_complete))
  {
    motion_board_report.max_cycles=cadence.max_body;
    set_fault_at(13U,MOTION_BOARD_FAULT_POINT_FRAME_END,entry,now,
                 previous_capture,previous_entry,phase);return;
  }
  ++motion_board_report.frames;
#ifdef FOCD_MOTION_SERVO
  unsigned slot=(active_seq-1U)%20U;
  if(cadence.last_body>servo_slot_peak[slot])servo_slot_peak[slot]=cadence.last_body;
#endif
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
    if(!interleaved_control() &&
       (motion_board_report.state==MOTION_BOARD_ACTIVE ||
        motion_board_report.state==MOTION_BOARD_ZERO_CAPTURE) &&
        /* This IRQ just owns/extended the overflow. Avoid the general
         * cross-context retry reader in the higher-priority fast path. */
        (tim2_high+(uint16_t)TIM2->CNT)-last_main_us>=200000U)set_fault(21);
  }
  if((sr&TIM_SR_CC1IF) && (TIM2->DIER&TIM_DIER_CC1IE))
  {
    MOTION_BOARD_TIM_CLEAR(TIM2,TIM_SR_CC1IF);
    set_fault(15); /* Never re-arm an expired compare, including late ADC entry. */
  }
}
