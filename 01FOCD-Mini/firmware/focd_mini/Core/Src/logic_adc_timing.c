#include "main.h"
#include "bench_safety.h"
#include "logic_adc_timing.h"
#ifdef FOCD_CPU_BENCH_SSI
#include "logic_ssi_timing.h"
#endif
#include "motion_cpu_bench.h"
#include "motion_export.h"
#ifdef FOCD_CPU_BENCH_SSI_DMA
#include "logic_ssi_dma.h"
#endif

extern ADC_HandleTypeDef hadc1;

enum { FRAME_COUNT = MOTION_CPU_BENCH_FRAMES, DMA_EVERY_FRAMES = 20U, STAGE_TIMEOUT_MS = 150U,
       MAX_IRQ_BODY_CYCLES = 3300U };
#define GATE_A (PWM_UL_Pin | PWM_UH_Pin | PWM_VH_Pin | PWM_WH_Pin)
#define GATE_B (PWM_VL_Pin | PWM_WL_Pin)
#define DWT_CTRL_CYCCNTENA (1UL << 0)
#define DEMCR_TRCENA (1UL << 24)
#ifndef LOGIC_ADC_FIRST_FAULT_HOOK
#define LOGIC_ADC_FIRST_FAULT_HOOK() ((void)0)
#endif

typedef struct {
  uint32_t cr1, cr2, smpr1, smpr2, sqr1, sqr2, sqr3, jsqr;
} AdcSaved;
typedef struct {
  uint32_t cr1, cr2, smcr, dier, sr, cnt, psc, arr;
  uint32_t ccr1, ccr2, ccr3, ccr4, ccmr1, ccmr2, ccer;
} TimSaved;
typedef struct { uint32_t ccr, cndtr, cpar, cmar; } DmaSaved;

static volatile LogicAdcTimingReport report;
static void (*hook)(void);
static uint32_t start_ms, last_entry;
static volatile uint32_t dma_raw;
static uint32_t saved_demcr, saved_dwt_ctrl;
static uint32_t saved_adc_irq_enabled, saved_dma_clock, saved_tim2_clock;
static uint32_t saved_adc_irq_priority;
#ifdef FOCD_CPU_BENCH_SSI_DMA
static uint32_t saved_tim2_irq_enabled, saved_tim2_irq_priority;
static volatile bool trigger_running;
#endif
static AdcSaved adc_saved;
static TimSaved tim_saved;
static DmaSaved dma_saved;
static uint8_t snapshot_valid;
static volatile uint8_t cleanup_pending;
#ifdef FOCD_ADC_PROFILE
typedef struct {
  uint32_t magic,version,stage,frame,body,preempting_launches;
  uint32_t capture,pre_guard,adc_dma,collect,compute,post_guard;
} LogicAdcProfile;
MOTION_SWDEXPORT volatile LogicAdcProfile logic_adc_profile={.magic=0x3150414cU,.version=1U};
#endif

static void force_outputs_off(void)
{
  Drive_ForceOff();
  GPIOA->BSRR = DRV_OFF_Pin | (GATE_A << 16U);
  GPIOB->BSRR = GATE_B << 16U;
  TIM1->CCER = 0U;
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = 0U;
}

static uint8_t inhibited(void)
{
  return ((GPIOA->IDR & DRV_OFF_Pin) != 0U) &&
         ((GPIOA->IDR & GATE_A) == 0U) && ((GPIOB->IDR & GATE_B) == 0U) &&
         ((GPIOA->ODR & GATE_A) == 0U) && ((GPIOB->ODR & GATE_B) == 0U) &&
         ((GPIOA->CRL & (0xFUL << 28U)) == (0x2UL << 28U)) &&
         ((GPIOA->CRH & 0xFFFU) == 0x222U) && ((GPIOB->CRL & 0xFFU) == 0x22U) &&
         ((TIM1->CR1 & TIM_CR1_CEN) == 0U) &&
         ((TIM1->BDTR & TIM_BDTR_MOE) == 0U) && (TIM1->CCER == 0U) &&
         (TIM1->CCR1 == 0U) && (TIM1->CCR2 == 0U) && (TIM1->CCR3 == 0U);
}

static void capture_registers(void)
{
  adc_saved.cr1 = ADC1->CR1; adc_saved.cr2 = ADC1->CR2;
  adc_saved.smpr1 = ADC1->SMPR1; adc_saved.smpr2 = ADC1->SMPR2;
  adc_saved.sqr1 = ADC1->SQR1; adc_saved.sqr2 = ADC1->SQR2;
  adc_saved.sqr3 = ADC1->SQR3; adc_saved.jsqr = ADC1->JSQR;
  tim_saved.cr1 = TIM2->CR1; tim_saved.cr2 = TIM2->CR2;
  tim_saved.smcr = TIM2->SMCR; tim_saved.dier = TIM2->DIER;
  tim_saved.sr = TIM2->SR; tim_saved.cnt = TIM2->CNT;
  tim_saved.psc = TIM2->PSC; tim_saved.arr = TIM2->ARR;
  tim_saved.ccr1 = TIM2->CCR1; tim_saved.ccr2 = TIM2->CCR2;
  tim_saved.ccr3 = TIM2->CCR3; tim_saved.ccr4 = TIM2->CCR4;
  tim_saved.ccmr1 = TIM2->CCMR1; tim_saved.ccmr2 = TIM2->CCMR2;
  tim_saved.ccer = TIM2->CCER;
  dma_saved.ccr = DMA1_Channel1->CCR; dma_saved.cndtr = DMA1_Channel1->CNDTR;
  dma_saved.cpar = DMA1_Channel1->CPAR; dma_saved.cmar = DMA1_Channel1->CMAR;
  snapshot_valid = 1U;
}

static void restore_registers(void)
{
  if (!snapshot_valid) return;
#ifdef FOCD_CPU_BENCH_SSI_DMA
  trigger_running=false;
#endif
  CLEAR_BIT(TIM2->CR1, TIM_CR1_CEN);
#ifdef FOCD_CPU_BENCH_SSI_DMA
  CLEAR_BIT(TIM2->DIER,TIM_DIER_CC1IE);
#endif
  CLEAR_BIT(ADC1->CR2, ADC_CR2_JEXTTRIG | ADC_CR2_EXTTRIG | ADC_CR2_DMA);
  CLEAR_BIT(DMA1_Channel1->CCR, DMA_CCR_EN);
  DMA1->IFCR = DMA_IFCR_CGIF1; /* Entry requires these flags clear. */
  ADC1->SR = 0U;
  DMA1_Channel1->CCR = 0U;
  DMA1_Channel1->CNDTR = dma_saved.cndtr;
  DMA1_Channel1->CPAR = dma_saved.cpar;
  DMA1_Channel1->CMAR = dma_saved.cmar;
  DMA1_Channel1->CCR = dma_saved.ccr & ~DMA_CCR_EN;
  ADC1->CR1 = adc_saved.cr1;
  ADC1->SMPR1 = adc_saved.smpr1; ADC1->SMPR2 = adc_saved.smpr2;
  ADC1->SQR1 = adc_saved.sqr1; ADC1->SQR2 = adc_saved.sqr2;
  ADC1->SQR3 = adc_saved.sqr3; ADC1->JSQR = adc_saved.jsqr;
  ADC1->CR2 = adc_saved.cr2;
  TIM2->CR2 = tim_saved.cr2; TIM2->SMCR = tim_saved.smcr;
  TIM2->DIER = tim_saved.dier; TIM2->PSC = tim_saved.psc;
  TIM2->ARR = tim_saved.arr; TIM2->CCR1 = tim_saved.ccr1;
  TIM2->CCR2 = tim_saved.ccr2; TIM2->CCR3 = tim_saved.ccr3;
  TIM2->CCR4 = tim_saved.ccr4; TIM2->CCMR1 = tim_saved.ccmr1;
  TIM2->CCMR2 = tim_saved.ccmr2; TIM2->CCER = tim_saved.ccer; TIM2->CNT = tim_saved.cnt;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->CNT = tim_saved.cnt;
  TIM2->SR = 0U; /* W0C flags were required clear at entry. */
  TIM2->CR1 = tim_saved.cr1;
  if (!saved_adc_irq_enabled) HAL_NVIC_DisableIRQ(ADC1_2_IRQn);
  NVIC_SetPriority(ADC1_2_IRQn, saved_adc_irq_priority);
#ifdef FOCD_CPU_BENCH_SSI_DMA
  HAL_NVIC_ClearPendingIRQ(TIM2_IRQn); /* Entry required no pending event. */
  NVIC_SetPriority(TIM2_IRQn,saved_tim2_irq_priority);
  if(!saved_tim2_irq_enabled)HAL_NVIC_DisableIRQ(TIM2_IRQn);
#endif
  if (!saved_tim2_clock) __HAL_RCC_TIM2_CLK_DISABLE();
  if (!saved_dma_clock) __HAL_RCC_DMA1_CLK_DISABLE();
  CoreDebug->DEMCR = saved_demcr;
  DWT->CTRL = saved_dwt_ctrl;
  snapshot_valid = 0U;
  cleanup_pending = 0U;
}

static void fail(LogicAdcTimingFault fault)
{
  /* Publish first cause before a higher-priority trigger or nFAULT handler
   * can observe shutdown. Preserve the incoming interrupt mask. */
  const uint32_t primask=__get_PRIMASK();
  __disable_irq();
  LOGIC_ADC_FIRST_FAULT_HOOK();
  if(!report.fault)report.fault = (uint32_t)fault;
  /* Publish terminal FAULT only after main has restored the peripherals. */
  cleanup_pending = 1U;
#ifdef FOCD_CPU_BENCH_SSI_DMA
  trigger_running=false;
  CLEAR_BIT(TIM2->DIER,TIM_DIER_CC1IE);
#endif
  CLEAR_BIT(TIM2->CR1, TIM_CR1_CEN);
  __DMB();
  __set_PRIMASK(primask);
  force_outputs_off();
#ifdef FOCD_CPU_BENCH_SSI_DMA
  LogicSsiTiming_Abort();
#endif
  CLEAR_BIT(ADC1->CR2, ADC_CR2_JEXTTRIG | ADC_CR2_DMA);
  CLEAR_BIT(ADC1->CR1, ADC_CR1_JEOCIE);
}

const volatile LogicAdcTimingReport *LogicAdcTiming_GetReport(void)
{
  return &report;
}

void LogicAdcTiming_Start(void (*frame_hook)(void))
{
  uint32_t dma_flags;
  if (report.state == LOGIC_ADC_TIMING_RUNNING || cleanup_pending) return;
  if (report.state == LOGIC_ADC_TIMING_FAULT) return;
  report=(LogicAdcTimingReport){.period_min_cycles=UINT32_MAX,.vref_min=UINT32_MAX};
  if (!inhibited()) { force_outputs_off(); report.fault = LOGIC_ADC_TIMING_FAULT_INHIBIT;
    report.state = LOGIC_ADC_TIMING_FAULT; return; }
  if ((ADC1->CR2 & (ADC_CR2_JEXTTRIG|ADC_CR2_DMA|ADC_CR2_CONT)) || (TIM2->CR1 & TIM_CR1_CEN) ||
      (DMA1_Channel1->CCR & DMA_CCR_EN) || DMA1_Channel1->CNDTR ||
      DMA1_Channel1->CPAR || DMA1_Channel1->CMAR ||
      (ADC1->SR & (ADC_SR_EOC | ADC_SR_JEOC | ADC_SR_STRT | ADC_SR_JSTRT)) ||
      TIM2->SR || (DMA1->ISR & DMA_ISR_GIF1) || NVIC_GetPendingIRQ(ADC1_2_IRQn)) {
    report.fault = LOGIC_ADC_TIMING_FAULT_RESOURCE;
    report.state = LOGIC_ADC_TIMING_FAULT;
    force_outputs_off(); return;
  }
  saved_demcr = CoreDebug->DEMCR; saved_dwt_ctrl = DWT->CTRL;
  saved_adc_irq_enabled = (NVIC->ISER[(((uint32_t)ADC1_2_IRQn) >> 5U)] &
                           (1UL << (((uint32_t)ADC1_2_IRQn) & 0x1FU))) != 0U;
  saved_adc_irq_priority = NVIC_GetPriority(ADC1_2_IRQn);
#ifdef FOCD_CPU_BENCH_SSI_DMA
  if(NVIC_GetPendingIRQ(TIM2_IRQn) || TIM2->DIER)
  {
    report.fault=LOGIC_ADC_TIMING_FAULT_RESOURCE;
    report.state=LOGIC_ADC_TIMING_FAULT;
    force_outputs_off();return;
  }
  saved_tim2_irq_enabled=(NVIC->ISER[((uint32_t)TIM2_IRQn)>>5U]&
                         (1UL<<(((uint32_t)TIM2_IRQn)&31U)))!=0U;
  saved_tim2_irq_priority=NVIC_GetPriority(TIM2_IRQn);
#endif
  saved_dma_clock = (RCC->AHBENR & RCC_AHBENR_DMA1EN) != 0U;
  saved_tim2_clock = (RCC->APB1ENR & RCC_APB1ENR_TIM2EN) != 0U;
  if (!saved_dma_clock) __HAL_RCC_DMA1_CLK_ENABLE();
  if (!saved_tim2_clock) __HAL_RCC_TIM2_CLK_ENABLE();
  dma_flags = DMA1->ISR & (DMA_ISR_GIF1 | DMA_ISR_TCIF1 | DMA_ISR_HTIF1 | DMA_ISR_TEIF1);
  if (dma_flags || TIM2->SR) {
    if (!saved_tim2_clock) __HAL_RCC_TIM2_CLK_DISABLE();
    if (!saved_dma_clock) __HAL_RCC_DMA1_CLK_DISABLE();
    report.fault = LOGIC_ADC_TIMING_FAULT_RESOURCE;
    report.state = LOGIC_ADC_TIMING_FAULT; force_outputs_off(); return;
  }
  capture_registers();
  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK) {
    report.fault = LOGIC_ADC_TIMING_FAULT_CALIBRATION;
    report.state = LOGIC_ADC_TIMING_FAULT;
    force_outputs_off(); restore_registers(); return;
  }

  /* Keep the existing ADC clock/ADON ownership. Injected ranks are real PA0..2
   * measurements; VREFINT is diagnostic raw data and is never current-scaled. */
  ADC1->CR1 &= ~(ADC_CR1_SCAN | ADC_CR1_JEOCIE);
  ADC1->CR1 |= ADC_CR1_SCAN | ADC_CR1_JEOCIE;
  ADC1->SMPR1 = (ADC1->SMPR1 & ~(7UL << (3U * (17U - 10U)))) |
                (7UL << (3U * (17U - 10U)));
  ADC1->SMPR2 = (ADC1->SMPR2 & ~0x1ffU) | 0x49U; /* 7.5 cycles on PA0/1/2. */
  ADC1->JSQR = (2UL << 20U) | (1UL << 10U) | (2UL << 15U);
  ADC1->CR2 &= ~(ADC_CR2_JEXTSEL | ADC_CR2_JEXTTRIG | ADC_CR2_EXTSEL |
                 ADC_CR2_EXTTRIG | ADC_CR2_DMA | ADC_CR2_CONT);
  /* STM32F1 JEXTSEL=010 selects TIM2 TRGO. Keep the edge gate off until UG. */
  ADC1->CR2 = (ADC1->CR2 & ~ADC_CR2_JEXTSEL) | ADC_CR2_JEXTSEL_1;
  ADC1->CR2 |= ADC_CR2_TSVREFE | ADC_CR2_EXTSEL | ADC_CR2_EXTTRIG;
  ADC1->SR = 0U;

  DMA1_Channel1->CCR = 0U;
  DMA1_Channel1->CPAR = (uint32_t)(uintptr_t)&ADC1->DR;
  DMA1_Channel1->CMAR = (uint32_t)(uintptr_t)&dma_raw;
  DMA1_Channel1->CNDTR = 1U;
  /* Same word-width peripheral access as the production bus DMA. */
  DMA1_Channel1->CCR = DMA_CCR_PSIZE_1 | DMA_CCR_MSIZE_1 | DMA_CCR_PL_1;
  ADC1->SQR1 = 0U; ADC1->SQR2 = 0U; ADC1->SQR3 = 17U;
  ADC1->CR2 |= ADC_CR2_DMA;
  TIM2->CR1 = 0U; TIM2->CR2 = TIM_CR2_MMS_1;
  TIM2->SMCR = 0U; TIM2->DIER = 0U; TIM2->PSC = 0U;
  TIM2->ARR = 3599U; TIM2->CNT = 0U; TIM2->SR = 0U;
  TIM2->CCER = 0U; TIM2->CCMR1 = 0U; TIM2->CCMR2 = 0U;
#ifdef FOCD_CPU_BENCH_SSI_DMA
  /* SPI compare is early; ADC TRGO remains the unshifted update event. */
  TIM2->CCR1=LOGIC_SSI_DMA_TIMER_COMPARE;
#endif
  TIM2->EGR = TIM_EGR_UG; TIM2->SR = 0U;
#ifdef FOCD_CPU_BENCH_SSI_DMA
  if(TIM2->PSC!=0U || TIM2->ARR!=3599U || TIM2->CR2!=TIM_CR2_MMS_1 ||
     TIM2->CCER || TIM2->CCMR1 || TIM2->CCMR2 ||
     TIM2->CCR1!=LOGIC_SSI_DMA_TIMER_COMPARE)
  {
    report.fault=LOGIC_ADC_TIMING_FAULT_REGISTER;
    force_outputs_off();restore_registers();
    report.state=LOGIC_ADC_TIMING_FAULT;return;
  }
#endif
  ADC1->CR2 |= ADC_CR2_JEXTTRIG;

  report.frames = 0U; report.period_min_cycles = UINT32_MAX;
  report.period_max_cycles = 0U; report.body_max_cycles = 0U;
  report.dma_completions = 0U; report.last_u = report.last_v = report.last_w = 0U;
  report.vref_min = UINT32_MAX; report.vref_max = 0U;
  report.inhibit_checks = 0U; report.stale_updates = 0U;
  report.fault = LOGIC_ADC_TIMING_FAULT_NONE;
  hook = frame_hook; start_ms = HAL_GetTick(); last_entry = 0U;
  CoreDebug->DEMCR |= DEMCR_TRCENA;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA;
  if (!saved_adc_irq_enabled) HAL_NVIC_ClearPendingIRQ(ADC1_2_IRQn);
#ifdef FOCD_CPU_BENCH_SSI_DMA
  /* Trigger launch preempts ADC work; nFAULT retains higher priority 0. */
  HAL_NVIC_SetPriority(ADC1_2_IRQn,2U,0U);
  HAL_NVIC_SetPriority(TIM2_IRQn,1U,0U);
  HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
  TIM2->DIER=TIM_DIER_CC1IE;
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
#else
  HAL_NVIC_SetPriority(ADC1_2_IRQn,1U,0U);
#endif
  HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
  report.state = LOGIC_ADC_TIMING_RUNNING;
#ifdef FOCD_CPU_BENCH_SSI_DMA
  trigger_running=true;
#endif
  TIM2->CR1 = TIM_CR1_CEN;
}

void LogicAdcTiming_AdcIRQ(void)
{
  uint32_t entry, body;
  if (report.state != LOGIC_ADC_TIMING_RUNNING || cleanup_pending) return;
  entry = DWT->CYCCNT;
#ifdef FOCD_ADC_PROFILE
  uint32_t stamps[5];
  const uint32_t launches_before=logic_ssi_dma_report.starts;
#endif
#ifdef FOCD_CPU_BENCH_SSI_DMA
  const bool dma_ready_at_entry=LogicSsiTiming_CaptureEntry();
#endif
#ifdef FOCD_ADC_PROFILE
  stamps[0]=DWT->CYCCNT;
#endif
  if (report.frames) {
    uint32_t period = entry - last_entry;
    if (period < report.period_min_cycles) report.period_min_cycles = period;
    if (period > report.period_max_cycles) report.period_max_cycles = period;
  }
  last_entry = entry;
  if (!inhibited()) { fail(LOGIC_ADC_TIMING_FAULT_INHIBIT); return; }
#ifdef FOCD_CPU_BENCH_SSI_DMA
  if(!dma_ready_at_entry){fail(LOGIC_ADC_TIMING_FAULT_SSI);return;}
#endif
#ifdef FOCD_ADC_PROFILE
  stamps[1]=DWT->CYCCNT;
#endif
  report.inhibit_checks++;
  if (DMA1->ISR & DMA_ISR_TEIF1) { fail(LOGIC_ADC_TIMING_FAULT_DMA); return; }
  if (!(ADC1->SR & ADC_SR_JEOC)) { report.stale_updates++; fail(LOGIC_ADC_TIMING_FAULT_ADC); return; }
  report.last_u = ADC1->JDR1 & 0xFFFFU;
  report.last_v = ADC1->JDR2 & 0xFFFFU;
  report.last_w = ADC1->JDR3 & 0xFFFFU;
  ADC1->SR = (uint32_t)~ADC_SR_JEOC;

  if ((report.frames % DMA_EVERY_FRAMES) == 0U) {
    uint32_t flags = DMA1->ISR & (DMA_ISR_TCIF1 | DMA_ISR_TEIF1);
    if (report.frames && !(flags & DMA_ISR_TCIF1)) { fail(LOGIC_ADC_TIMING_FAULT_DMA); return; }
    if (flags & DMA_ISR_TEIF1) { fail(LOGIC_ADC_TIMING_FAULT_DMA); return; }
    if (report.frames) {
      CLEAR_BIT(DMA1_Channel1->CCR, DMA_CCR_EN);
      DMA1->IFCR = DMA_IFCR_CGIF1;
      report.dma_completions++;
      if (dma_raw < report.vref_min) report.vref_min = dma_raw;
      if (dma_raw > report.vref_max) report.vref_max = dma_raw;
    }
    DMA1_Channel1->CNDTR = 1U;
    DMA1_Channel1->CCR |= DMA_CCR_EN;
    ADC1->SQR1 = 0U; ADC1->SQR3 = 17U;
    ADC1->CR2 |= ADC_CR2_SWSTART;
  }
#ifdef FOCD_CPU_BENCH_SSI
#ifdef FOCD_ADC_PROFILE
  stamps[2]=DWT->CYCCNT;
#endif
  if (!LogicSsiTiming_Frame()) { fail(LOGIC_ADC_TIMING_FAULT_SSI); return; }
#endif
#ifdef FOCD_ADC_PROFILE
  stamps[3]=DWT->CYCCNT;
#endif
  if(cleanup_pending)return; /* A trigger fault may have preempted collection. */
  if (hook) hook();
#ifdef FOCD_ADC_PROFILE
  stamps[4]=DWT->CYCCNT;
#endif
  if(cleanup_pending)return;
  if (!inhibited()) { fail(LOGIC_ADC_TIMING_FAULT_INHIBIT); return; }
  report.frames++;
  body = DWT->CYCCNT - entry;
  if (body > report.body_max_cycles) report.body_max_cycles = body;
#ifdef FOCD_ADC_PROFILE
  const bool over_budget=body>MAX_IRQ_BODY_CYCLES;
  if(over_budget)fail(LOGIC_ADC_TIMING_FAULT_BUDGET); /* Claim before profile stores. */
  if(body>logic_adc_profile.body)
  {
    logic_adc_profile.stage=logic_ssi_timing_report.stage;
    logic_adc_profile.frame=report.frames-1U;logic_adc_profile.body=body;
    logic_adc_profile.preempting_launches=logic_ssi_dma_report.starts-launches_before;
    logic_adc_profile.capture=stamps[0]-entry;
    logic_adc_profile.pre_guard=stamps[1]-stamps[0];
    logic_adc_profile.adc_dma=stamps[2]-stamps[1];
    logic_adc_profile.collect=stamps[3]-stamps[2];
    logic_adc_profile.compute=stamps[4]-stamps[3];
    logic_adc_profile.post_guard=body-(stamps[4]-entry);
  }
  if(over_budget)return;
#else
  if (body > MAX_IRQ_BODY_CYCLES) { fail(LOGIC_ADC_TIMING_FAULT_BUDGET); return; }
#endif
  if (report.frames >= FRAME_COUNT) {
#ifdef FOCD_CPU_BENCH_SSI_DMA
    trigger_running=false;
#endif
    cleanup_pending = 1U;
    CLEAR_BIT(TIM2->CR1, TIM_CR1_CEN);
#ifdef FOCD_CPU_BENCH_SSI_DMA
    CLEAR_BIT(TIM2->DIER,TIM_DIER_CC1IE);
    LogicSsiTiming_Abort();
#endif
    CLEAR_BIT(ADC1->CR2, ADC_CR2_JEXTTRIG | ADC_CR2_DMA);
    CLEAR_BIT(ADC1->CR1, ADC_CR1_JEOCIE);
  }
}

#ifdef FOCD_CPU_BENCH_SSI_DMA
MOTION_FASTCODE void LogicAdcTiming_TimerIRQ(void)
{
  if(!trigger_running)
  {
    CLEAR_BIT(TIM2->DIER,TIM_DIER_CC1IE);
    TIM2->SR=(uint32_t)~TIM_SR_CC1IF;
    return;
  }
  const uint32_t status=TIM2->SR;
  TIM2->SR=(uint32_t)~TIM_SR_CC1IF;
  /* Disabled CC channels can still latch compare flags at CNT=CCR=0. */
  if(!(status&TIM_SR_CC1IF))
  {fail(LOGIC_ADC_TIMING_FAULT_RESOURCE);return;}
  /* DRV_OFF is an independent physical inhibit. Launch touches only encoder
   * CS/SPI DMA; the complete timer check overlaps the transfer below. */
  if(!(GPIOA->IDR&DRV_OFF_Pin))
  {fail(LOGIC_ADC_TIMING_FAULT_INHIBIT);return;}
  if(!LogicSsiTiming_Launch()) {fail(LOGIC_ADC_TIMING_FAULT_SSI);return;}
  if(TIM2->DIER!=TIM_DIER_CC1IE || (TIM1->CR1&TIM_CR1_CEN) ||
     (TIM1->BDTR&TIM_BDTR_MOE) || TIM1->CCER)
    fail(LOGIC_ADC_TIMING_FAULT_INHIBIT);
}
#endif

void LogicAdcTiming_Poll(uint32_t now_ms)
{
  if (!cleanup_pending && report.state == LOGIC_ADC_TIMING_RUNNING && (int32_t)(now_ms - start_ms) >= STAGE_TIMEOUT_MS)
    fail(LOGIC_ADC_TIMING_FAULT_TIMEOUT);
  if (cleanup_pending) {
    force_outputs_off();
    restore_registers();
    report.state = report.fault ? LOGIC_ADC_TIMING_FAULT : LOGIC_ADC_TIMING_DONE;
  }
}

