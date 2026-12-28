#include "main.h"
#include "logic_ssi_dma.h"
#include "motion_export.h"
#ifdef FOCD_DMA_FRONTEND_FLASH
#define DMA_RECEIVE_CODE MOTION_OUTLINE
#else
#define DMA_RECEIVE_CODE MOTION_FASTCODE
#endif

#ifndef LOGIC_SSI_DMA_CYCLES
#define LOGIC_SSI_DMA_CYCLES() (DWT->CYCCNT)
#endif
#ifndef LOGIC_SSI_DMA_TIMER_COUNT
#define LOGIC_SSI_DMA_TIMER_COUNT() (TIM2->CNT)
#endif
#ifndef LOGIC_SSI_DMA_SELECT_ENCODER
#define LOGIC_SSI_DMA_SELECT_ENCODER() (GPIOA->BRR = ENC_CS_Pin)
#endif
#ifndef LOGIC_SSI_DMA_DESELECT_ENCODER
#define LOGIC_SSI_DMA_DESELECT_ENCODER() (GPIOA->BSRR = ENC_CS_Pin)
#endif
#ifndef LOGIC_SSI_DMA_CLEAR_FLAGS
#define LOGIC_SSI_DMA_CLEAR_FLAGS(mask) (DMA1->IFCR = (mask))
#endif
#ifndef LOGIC_SSI_DMA_DSB
#define LOGIC_SSI_DMA_DSB() __DSB()
#endif
#ifndef LOGIC_SSI_DMA_RESTORE_REG
#define LOGIC_SSI_DMA_RESTORE_REG(reg, value) ((reg) = (value))
#endif
#ifndef LOGIC_SSI_DMA_IRQ_SAVE
#define LOGIC_SSI_DMA_IRQ_SAVE() __get_PRIMASK()
#define LOGIC_SSI_DMA_IRQ_DISABLE() __disable_irq()
#define LOGIC_SSI_DMA_IRQ_RESTORE(state) do { if ((state) == 0U) __enable_irq(); } while (0)
#endif
#ifndef LOGIC_SSI_DMA_FIRST_FAULT_HOOK
#define LOGIC_SSI_DMA_FIRST_FAULT_HOOK() ((void)0)
#endif
#ifndef LOGIC_SSI_DMA_COLLECT_PRECRITICAL_HOOK
#define LOGIC_SSI_DMA_COLLECT_PRECRITICAL_HOOK() ((void)0)
#endif
#ifndef LOGIC_SSI_DMA_COLLECT_CRITICAL_HOOK
#define LOGIC_SSI_DMA_COLLECT_CRITICAL_HOOK() ((void)0)
#endif
#ifndef LOGIC_SSI_DMA_PREPARED_CONFIG_HOOK
#define LOGIC_SSI_DMA_PREPARED_CONFIG_HOOK() ((void)0)
#endif
#ifndef LOGIC_SSI_DMA_REARM_READBACK_HOOK
#define LOGIC_SSI_DMA_REARM_READBACK_HOOK() ((void)0)
#endif
#ifndef LOGIC_SSI_DMA_DRAIN_READ_DR
#define LOGIC_SSI_DMA_DRAIN_READ_DR() (SPI1->DR)
#endif
#ifndef LOGIC_SSI_DMA_DRAIN_READ_SR
#define LOGIC_SSI_DMA_DRAIN_READ_SR() (SPI1->SR)
#endif

enum {
  DMA2_FLAGS = DMA_ISR_GIF2 | DMA_ISR_TCIF2 | DMA_ISR_HTIF2 | DMA_ISR_TEIF2,
  DMA3_FLAGS = DMA_ISR_GIF3 | DMA_ISR_TCIF3 | DMA_ISR_HTIF3 | DMA_ISR_TEIF3,
  DMA_FLAGS = DMA2_FLAGS | DMA3_FLAGS,
  SPI_DMA_REQUESTS = SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN,
  SPI_ERRORS = SPI_SR_OVR | SPI_SR_MODF | SPI_SR_CRCERR,
  SPI_STREAM_MASK = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_SPE |
                    SPI_CR1_BR | SPI_CR1_CPOL | SPI_CR1_CPHA | SPI_CR1_DFF |
                    SPI_CR1_LSBFIRST,
  SPI_STREAM_EXPECTED = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_SPE |
                        SPI_BAUDRATEPRESCALER_8 | SPI_CR1_CPHA,
  DMA_RX_CONFIG = DMA_CCR_MINC | DMA_CCR_PL_1,
  DMA_TX_CONFIG = DMA_CCR_DIR | DMA_CCR_PL_1,
  TIM_DMA_REQUESTS = TIM_DIER_UDE | TIM_DIER_CC1DE | TIM_DIER_CC2DE |
                     TIM_DIER_CC3DE | TIM_DIER_CC4DE | TIM_DIER_COMDE | TIM_DIER_TDE,
};
_Static_assert(LOGIC_SSI_DMA_TIMER_PERIOD_HCLK-LOGIC_SSI_DMA_TIMER_COMPARE==
               LOGIC_SSI_DMA_TRIGGER_ADVANCE_HCLK,"TIM2 CC1 advance constant mismatch");

typedef struct { uint32_t ccr, cndtr, cpar, cmar; } DmaChannelSaved;

MOTION_SWDEXPORT volatile LogicSsiDmaReport logic_ssi_dma_report = {
  .magic=LOGIC_SSI_DMA_MAGIC,
  .version=LOGIC_SSI_DMA_VERSION,
  .state=LOGIC_SSI_DMA_IDLE
};

static DmaChannelSaved saved_ch2, saved_ch3;
static uint32_t saved_spi_cr2, prepared_spi_cr2, launch_spi_cr2, saved_dma_clock;
static volatile uint8_t dma_rx[3];
static uint8_t captured_rx[3];
static uint8_t dma_tx_dummy = 0xffU;
static volatile uint32_t active_epoch;
static volatile uint32_t captured_epoch;
static volatile uint32_t launch_token;
static volatile bool session_active, captured_ready;

static bool irq_enabled(IRQn_Type irq)
{
  const uint32_t word = ((uint32_t)irq) >> 5U;
  const uint32_t bit = 1UL << (((uint32_t)irq) & 0x1fU);
  return (NVIC->ISER[word] & bit) != 0U;
}

static bool both_cs_high(void)
{
  const uint32_t cs = DRV_CS_Pin | ENC_CS_Pin;
  return (GPIOA->ODR & cs) == cs && (GPIOA->IDR & cs) == cs;
}

static bool both_cs_inputs_high(void)
{
  const uint32_t cs=DRV_CS_Pin|ENC_CS_Pin;
  return (GPIOA->IDR&cs)==cs;
}

static bool encoder_selected(void)
{
  const uint32_t cs = DRV_CS_Pin | ENC_CS_Pin;
  return (GPIOA->ODR & cs) == DRV_CS_Pin &&
         (GPIOA->IDR & cs) == DRV_CS_Pin;
}

static bool encoder_selected_inputs(void)
{
  const uint32_t cs=DRV_CS_Pin|ENC_CS_Pin;
  return (GPIOA->IDR&cs)==DRV_CS_Pin;
}

static bool stream_mode_ok(void)
{
  return (SPI1->CR1 & SPI_STREAM_MASK) == SPI_STREAM_EXPECTED;
}

static bool stream_config_ok(void)
{
  return stream_mode_ok() && (SPI1->CR2 & SPI_DMA_REQUESTS) == 0U;
}

static bool spi_idle_ok(void)
{
  const uint32_t sr = SPI1->SR;
  return (sr & SPI_SR_TXE) != 0U &&
         (sr & (SPI_SR_BSY | SPI_SR_RXNE | SPI_ERRORS)) == 0U;
}

static bool timer_dma_requests_clear(void)
{
  if ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) && (TIM1->DIER & TIM_DMA_REQUESTS)) return false;
  if ((RCC->APB1ENR & RCC_APB1ENR_TIM2EN) && (TIM2->DIER & TIM_DMA_REQUESTS)) return false;
  if ((RCC->APB1ENR & RCC_APB1ENR_TIM3EN) && (TIM3->DIER & TIM_DMA_REQUESTS)) return false;
  if ((RCC->APB1ENR & RCC_APB1ENR_TIM4EN) && (TIM4->DIER & TIM_DMA_REQUESTS)) return false;
  return true;
}

static bool shared_requests_clear(void)
{
  if ((RCC->APB1ENR & RCC_APB1ENR_USART3EN) &&
      (USART3->CR3 & (USART_CR3_DMAR | USART_CR3_DMAT))) return false;
  if ((RCC->APB1ENR & RCC_APB1ENR_I2C1EN) && (I2C1->CR2 & I2C_CR2_DMAEN)) return false;
  return timer_dma_requests_clear();
}

static bool timer_config_ok(void)
{
  return TIM2->PSC==0U && TIM2->ARR==LOGIC_SSI_DMA_TIMER_PERIOD_HCLK-1U &&
         TIM2->CR2==TIM_CR2_MMS_1 && TIM2->DIER==TIM_DIER_CC1IE &&
         TIM2->CCR1==LOGIC_SSI_DMA_TIMER_COMPARE &&
         (TIM2->CCER&TIM_CCER_CC1E)==0U;
}

static bool timer_offset(uint32_t raw,uint32_t *offset)
{
  if(raw>=LOGIC_SSI_DMA_TIMER_PERIOD_HCLK)return false;
  if(raw>=LOGIC_SSI_DMA_TIMER_COMPARE)
  {
    *offset=raw-LOGIC_SSI_DMA_TIMER_PERIOD_HCLK;
    return true;
  }
  if(raw<=LOGIC_SSI_DMA_START_LIMIT_HCLK)
  {
    *offset=raw;
    return true;
  }
  return false;
}

static void record_launch_offset(uint32_t offset)
{
  const int32_t signed_offset=(int32_t)offset;
  if(signed_offset<(int32_t)logic_ssi_dma_report.launch_offset_min)
    logic_ssi_dma_report.launch_offset_min=offset;
  if(signed_offset>(int32_t)logic_ssi_dma_report.launch_offset_max)
    logic_ssi_dma_report.launch_offset_max=offset;
  if(signed_offset>0 && (uint32_t)signed_offset>logic_ssi_dma_report.start_latency_max)
    logic_ssi_dma_report.start_latency_max=(uint32_t)signed_offset;
}

static void save_channel(DmaChannelSaved *saved, DMA_Channel_TypeDef *channel)
{
  saved->ccr = channel->CCR;
  saved->cndtr = channel->CNDTR;
  saved->cpar = channel->CPAR;
  saved->cmar = channel->CMAR;
}

static void record_after(void)
{
  logic_ssi_dma_report.spi_cr1_after = SPI1->CR1;
  logic_ssi_dma_report.spi_cr2_after = SPI1->CR2;
  logic_ssi_dma_report.dma_ccr2_after = DMA1_Channel2->CCR;
  logic_ssi_dma_report.dma_cndtr2_after = DMA1_Channel2->CNDTR;
  logic_ssi_dma_report.dma_cpar2_after = DMA1_Channel2->CPAR;
  logic_ssi_dma_report.dma_cmar2_after = DMA1_Channel2->CMAR;
  logic_ssi_dma_report.dma_ccr3_after = DMA1_Channel3->CCR;
  logic_ssi_dma_report.dma_cndtr3_after = DMA1_Channel3->CNDTR;
  logic_ssi_dma_report.dma_cpar3_after = DMA1_Channel3->CPAR;
  logic_ssi_dma_report.dma_cmar3_after = DMA1_Channel3->CMAR;
  logic_ssi_dma_report.dma_clock_after = RCC->AHBENR & RCC_AHBENR_DMA1EN;
}

static void set_fault_locked(LogicSsiDmaFault fault)
{
  LOGIC_SSI_DMA_FIRST_FAULT_HOOK();
  launch_token = 0U;
  __DMB();
  logic_ssi_dma_report.prepared_permit = 0U;
  captured_ready=false;
  captured_epoch=0U;
  if (logic_ssi_dma_report.fault == LOGIC_SSI_DMA_FAULT_NONE)
    logic_ssi_dma_report.fault = (uint32_t)fault;
  logic_ssi_dma_report.state = LOGIC_SSI_DMA_FAULT;
}

static void set_fault(LogicSsiDmaFault fault)
{
  const uint32_t mask=LOGIC_SSI_DMA_IRQ_SAVE();
  LOGIC_SSI_DMA_IRQ_DISABLE();
  set_fault_locked(fault);
  LOGIC_SSI_DMA_IRQ_RESTORE(mask);
}

static void abort_locked(void)
{
  if (!session_active) return;
  CLEAR_BIT(SPI1->CR2, SPI_DMA_REQUESTS);
  CLEAR_BIT(DMA1_Channel2->CCR, DMA_CCR_EN);
  CLEAR_BIT(DMA1_Channel3->CCR, DMA_CCR_EN);
  LOGIC_SSI_DMA_DESELECT_ENCODER();
  LOGIC_SSI_DMA_DSB();
  captured_ready = false;
  captured_epoch = 0U;
  launch_token = 0U;
  __DMB();
  logic_ssi_dma_report.prepared_permit = 0U;
  if (logic_ssi_dma_report.fault == LOGIC_SSI_DMA_FAULT_NONE)
    logic_ssi_dma_report.state = LOGIC_SSI_DMA_ABORTED;
  else logic_ssi_dma_report.state = LOGIC_SSI_DMA_FAULT;
}

void LogicSsiDma_Abort(void)
{
  const uint32_t mask=LOGIC_SSI_DMA_IRQ_SAVE();
  LOGIC_SSI_DMA_IRQ_DISABLE();
  abort_locked();
  LOGIC_SSI_DMA_IRQ_RESTORE(mask);
  record_after();
}

static bool reject(LogicSsiDmaFault fault, bool overrun)
{
  if (overrun) logic_ssi_dma_report.overrun_errors++;
  set_fault(fault);
  LogicSsiDma_Abort();
  return false;
}

static bool channel_registers_match(void)
{
  return (DMA1_Channel2->CCR & ~DMA_CCR_EN) == DMA_RX_CONFIG &&
         (DMA1_Channel3->CCR & ~DMA_CCR_EN) == DMA_TX_CONFIG &&
         DMA1_Channel2->CPAR == (uint32_t)(uintptr_t)&SPI1->DR &&
         DMA1_Channel2->CMAR == (uint32_t)(uintptr_t)&dma_rx[0] &&
         DMA1_Channel3->CPAR == (uint32_t)(uintptr_t)&SPI1->DR &&
         DMA1_Channel3->CMAR == (uint32_t)(uintptr_t)&dma_tx_dummy;
}

static bool dma_vectors_idle(void)
{
  return !irq_enabled(DMA1_Channel2_IRQn) && !irq_enabled(DMA1_Channel3_IRQn) &&
         !NVIC_GetPendingIRQ(DMA1_Channel2_IRQn) &&
         !NVIC_GetPendingIRQ(DMA1_Channel3_IRQn);
}

static bool prepared_config_ok(bool require_timer)
{
  return stream_mode_ok() && SPI1->CR2 == prepared_spi_cr2 && spi_idle_ok() &&
         both_cs_high() && (GPIOB->IDR & GPIO_PIN_4) != 0U &&
         channel_registers_match() && DMA1_Channel2->CNDTR == 3U &&
         DMA1_Channel3->CNDTR == 3U &&
         (DMA1_Channel2->CCR & DMA_CCR_EN) != 0U &&
         (DMA1_Channel3->CCR & DMA_CCR_EN) != 0U &&
         (DMA1->ISR & DMA_FLAGS) == 0U && dma_vectors_idle() &&
         shared_requests_clear() && (!require_timer || timer_config_ok());
}

static void arm_next_rx(void)
{
  DMA1_Channel2->CCR = 0U;
  DMA1_Channel3->CCR = 0U;
  DMA1_Channel2->CPAR = (uint32_t)(uintptr_t)&SPI1->DR;
  DMA1_Channel2->CMAR = (uint32_t)(uintptr_t)&dma_rx[0];
  DMA1_Channel2->CNDTR = 3U;
  DMA1_Channel2->CCR = DMA_RX_CONFIG | DMA_CCR_EN;
  DMA1_Channel3->CPAR = (uint32_t)(uintptr_t)&SPI1->DR;
  DMA1_Channel3->CMAR = (uint32_t)(uintptr_t)&dma_tx_dummy;
  DMA1_Channel3->CNDTR = 3U;
  DMA1_Channel3->CCR = DMA_TX_CONFIG | DMA_CCR_EN;
}

static void rearm_dma_channels(void)
{
  CLEAR_BIT(DMA1_Channel2->CCR,DMA_CCR_EN);
  CLEAR_BIT(DMA1_Channel3->CCR,DMA_CCR_EN);
  DMA1_Channel2->CNDTR=3U;
  DMA1_Channel3->CNDTR=3U;
  SET_BIT(DMA1_Channel2->CCR,DMA_CCR_EN);
  SET_BIT(DMA1_Channel3->CCR,DMA_CCR_EN);
}

static bool rearm_readback_ok(void)
{
  return SPI1->CR2==prepared_spi_cr2 &&
         (DMA1_Channel2->CCR&~DMA_CCR_EN)==DMA_RX_CONFIG &&
         (DMA1_Channel3->CCR&~DMA_CCR_EN)==DMA_TX_CONFIG &&
         (DMA1_Channel2->CCR&DMA_CCR_EN)!=0U &&
         (DMA1_Channel3->CCR&DMA_CCR_EN)!=0U &&
         DMA1_Channel2->CNDTR==3U && DMA1_Channel3->CNDTR==3U &&
         (DMA1->ISR&DMA_FLAGS)==0U;
}

static bool drain_fault_residue(void)
{
  const uint32_t sr=SPI1->SR;
  logic_ssi_dma_report.spi_sr_before_drain=sr;
  logic_ssi_dma_report.spi_sr_after_drain=sr;
  if (logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_NONE ||
      (sr&(SPI_SR_RXNE|SPI_SR_OVR))==0U)
  {
    logic_ssi_dma_report.drain_result=LOGIC_SSI_DMA_DRAIN_NOT_RUN;
    return true;
  }
  if ((sr&SPI_SR_TXE)==0U || (sr&SPI_SR_BSY)!=0U || (sr&SPI_SR_MODF)!=0U)
  {
    logic_ssi_dma_report.drain_result=LOGIC_SSI_DMA_DRAIN_UNSAFE;
    return false;
  }
  logic_ssi_dma_report.spi_dr_discarded=LOGIC_SSI_DMA_DRAIN_READ_DR();
  logic_ssi_dma_report.drain_count++;
  logic_ssi_dma_report.spi_sr_after_drain=LOGIC_SSI_DMA_DRAIN_READ_SR();
  logic_ssi_dma_report.spi_sr_verify_after_drain=LOGIC_SSI_DMA_DRAIN_READ_SR();
  if ((logic_ssi_dma_report.spi_sr_verify_after_drain&
       (SPI_SR_RXNE|SPI_SR_OVR|SPI_SR_MODF))!=0U)
  {
    logic_ssi_dma_report.drain_result=LOGIC_SSI_DMA_DRAIN_PENDING;
    return false;
  }
  logic_ssi_dma_report.drain_result=LOGIC_SSI_DMA_DRAIN_DONE;
  return true;
}

bool LogicSsiDma_Begin(void)
{
  if (session_active || logic_ssi_dma_report.state == LOGIC_SSI_DMA_ACTIVE ||
      logic_ssi_dma_report.state == LOGIC_SSI_DMA_ARMED ||
      logic_ssi_dma_report.fault != LOGIC_SSI_DMA_FAULT_NONE ||
      logic_ssi_dma_report.state == LOGIC_SSI_DMA_FAULT)
    return false;

  logic_ssi_dma_report = (LogicSsiDmaReport){
    .magic=LOGIC_SSI_DMA_MAGIC,.version=LOGIC_SSI_DMA_VERSION,
    .state=LOGIC_SSI_DMA_IDLE,.launch_offset_min=(uint32_t)INT32_MAX,
    .launch_offset_max=(uint32_t)INT32_MIN,
    .restore_result=LOGIC_SSI_DMA_RESTORE_NOT_RUN
  };
  captured_ready = false;
  captured_epoch=0U;
  launch_token = 0U;
  active_epoch = 0U;
  saved_dma_clock = RCC->AHBENR & RCC_AHBENR_DMA1EN;
  logic_ssi_dma_report.dma_clock_before = saved_dma_clock;
  if (!saved_dma_clock) __HAL_RCC_DMA1_CLK_ENABLE();

  save_channel(&saved_ch2, DMA1_Channel2);
  save_channel(&saved_ch3, DMA1_Channel3);
  logic_ssi_dma_report.spi_cr1_before = SPI1->CR1;
  logic_ssi_dma_report.spi_cr2_before = SPI1->CR2;
  logic_ssi_dma_report.dma_ccr2_before = saved_ch2.ccr;
  logic_ssi_dma_report.dma_cndtr2_before = saved_ch2.cndtr;
  logic_ssi_dma_report.dma_cpar2_before = saved_ch2.cpar;
  logic_ssi_dma_report.dma_cmar2_before = saved_ch2.cmar;
  logic_ssi_dma_report.dma_ccr3_before = saved_ch3.ccr;
  logic_ssi_dma_report.dma_cndtr3_before = saved_ch3.cndtr;
  logic_ssi_dma_report.dma_cpar3_before = saved_ch3.cpar;
  logic_ssi_dma_report.dma_cmar3_before = saved_ch3.cmar;

  const uint32_t flags = DMA1->ISR & DMA_FLAGS;
  const bool channel_busy = ((saved_ch2.ccr | saved_ch3.ccr) & DMA_CCR_EN) != 0U ||
                            saved_ch2.cndtr != 0U || saved_ch3.cndtr != 0U;
  const bool irq_busy = irq_enabled(DMA1_Channel2_IRQn) || irq_enabled(DMA1_Channel3_IRQn) ||
                        NVIC_GetPendingIRQ(DMA1_Channel2_IRQn) ||
                        NVIC_GetPendingIRQ(DMA1_Channel3_IRQn);
  if (channel_busy || flags || irq_busy || (TIM2->CR1 & TIM_CR1_CEN) ||
      (SPI1->CR2 & SPI_DMA_REQUESTS) != 0U || !shared_requests_clear())
  {
    set_fault(LOGIC_SSI_DMA_FAULT_BEGIN_RESOURCE);
    record_after();
    if (!saved_dma_clock) __HAL_RCC_DMA1_CLK_DISABLE();
    logic_ssi_dma_report.dma_clock_after = RCC->AHBENR & RCC_AHBENR_DMA1EN;
    logic_ssi_dma_report.restore_result = LOGIC_SSI_DMA_RESTORE_OK;
    return false;
  }
  if (!stream_config_ok() || !spi_idle_ok() || !both_cs_high() ||
      (GPIOB->IDR & GPIO_PIN_4) == 0U)
  {
    set_fault(LOGIC_SSI_DMA_FAULT_BEGIN_SPI);
    record_after();
    if (!saved_dma_clock) __HAL_RCC_DMA1_CLK_DISABLE();
    logic_ssi_dma_report.dma_clock_after = RCC->AHBENR & RCC_AHBENR_DMA1EN;
    logic_ssi_dma_report.restore_result = LOGIC_SSI_DMA_RESTORE_OK;
    return false;
  }

  saved_spi_cr2 = SPI1->CR2;
  prepared_spi_cr2 = saved_spi_cr2 | SPI_CR2_RXDMAEN;
  launch_spi_cr2 = prepared_spi_cr2 | SPI_CR2_TXDMAEN;
  session_active = true;
  arm_next_rx();
  SPI1->CR2 = prepared_spi_cr2; /* RX armed; no clocks until the cached TX request. */
  LOGIC_SSI_DMA_DSB();
  LOGIC_SSI_DMA_PREPARED_CONFIG_HOOK();
  /* ADC owner configures and reads back TIM2 after this Main-context claim. */
  if (!prepared_config_ok(false))
  {
    set_fault(LOGIC_SSI_DMA_FAULT_BEGIN_RESOURCE);
    (void)LogicSsiDma_End();
    return false;
  }
  logic_ssi_dma_report.state = LOGIC_SSI_DMA_ARMED;
  logic_ssi_dma_report.prepared_epoch = 1U;
  logic_ssi_dma_report.prepared_permit = 1U;
  const uint32_t mask=LOGIC_SSI_DMA_IRQ_SAVE();
  LOGIC_SSI_DMA_IRQ_DISABLE();
  __DMB();
  launch_token = 1U;
  LOGIC_SSI_DMA_IRQ_RESTORE(mask);
  record_after();
  return true;
}

MOTION_FASTCODE bool LogicSsiDma_Launch(void)
{
  const uint32_t timer_at_entry = LOGIC_SSI_DMA_TIMER_COUNT();
  const uint32_t before = LOGIC_SSI_DMA_CYCLES();
  uint32_t entry_offset;
  bool ok = false;
  if (!timer_offset(timer_at_entry,&entry_offset))
  {
    logic_ssi_dma_report.launch_timer_snapshot = timer_at_entry;
    logic_ssi_dma_report.late_entries++;
    (void)reject(LOGIC_SSI_DMA_FAULT_LAUNCH_LATE, true);
    goto done;
  }
  const uint32_t token=launch_token;
  if (!token)
  {
    (void)reject(LOGIC_SSI_DMA_FAULT_LAUNCH_STATE, false);
    goto done;
  }
  if (!spi_idle_ok() || (GPIOB->IDR & GPIO_PIN_4) == 0U)
  {
    (void)reject(LOGIC_SSI_DMA_FAULT_LAUNCH_SPI, true);
    goto done;
  }
  if (!both_cs_inputs_high())
  {
    (void)reject(LOGIC_SSI_DMA_FAULT_LAUNCH_SELECT, true);
    goto done;
  }
  launch_token=0U;
  __DMB();
  LOGIC_SSI_DMA_SELECT_ENCODER();
  LOGIC_SSI_DMA_DSB();
  if (!encoder_selected_inputs())
  {
    (void)reject(LOGIC_SSI_DMA_FAULT_LAUNCH_SELECT, true);
    goto done;
  }
  SPI1->CR2 = launch_spi_cr2;
  LOGIC_SSI_DMA_DSB();
  const uint32_t launch_timer = LOGIC_SSI_DMA_TIMER_COUNT();
  uint32_t launch_offset;
  captured_ready = false;
  logic_ssi_dma_report.prepared_permit = 0U;
  logic_ssi_dma_report.starts++;
  logic_ssi_dma_report.state = LOGIC_SSI_DMA_ACTIVE;
  logic_ssi_dma_report.launch_timer_snapshot = launch_timer;
  logic_ssi_dma_report.expected_sequence = token;
  active_epoch = token;
  logic_ssi_dma_report.launch_epoch = token;
  if (!timer_offset(launch_timer,&launch_offset))
  {
    logic_ssi_dma_report.late_entries++;
    (void)reject(LOGIC_SSI_DMA_FAULT_LAUNCH_LATE, true);
    goto done;
  }
  record_launch_offset(launch_offset);
  ok = true;
done:
  {
    const uint32_t elapsed = LOGIC_SSI_DMA_CYCLES() - before;
    if (elapsed > logic_ssi_dma_report.launch_body_max)
      logic_ssi_dma_report.launch_body_max = elapsed;
  }
  return ok;
}

DMA_RECEIVE_CODE void LogicSsiDma_CaptureEntry(void)
{
  const bool duplicate_capture = captured_ready;
  logic_ssi_dma_report.dma_isr_snapshot = DMA1->ISR;
  logic_ssi_dma_report.dma_cndtr_tx_snapshot = DMA1_Channel3->CNDTR;
  logic_ssi_dma_report.dma_cndtr_rx_snapshot = DMA1_Channel2->CNDTR;
  logic_ssi_dma_report.spi_sr_snapshot = SPI1->SR;
  logic_ssi_dma_report.entry_timer_snapshot = LOGIC_SSI_DMA_TIMER_COUNT();
  logic_ssi_dma_report.entry_epoch = active_epoch;

  if (duplicate_capture || !session_active || logic_ssi_dma_report.state != LOGIC_SSI_DMA_ACTIVE ||
      active_epoch == 0U || active_epoch != logic_ssi_dma_report.expected_sequence ||
      launch_token != 0U || logic_ssi_dma_report.prepared_permit != 0U ||
      logic_ssi_dma_report.prepared_epoch != active_epoch)
  {
    (void)reject(LOGIC_SSI_DMA_FAULT_ENTRY_NOT_READY, true);
    return;
  }
  if (!stream_mode_ok() || SPI1->CR2 != launch_spi_cr2)
  {
    (void)reject(LOGIC_SSI_DMA_FAULT_ENTRY_SPI, true);
    return;
  }
  if (!timer_config_ok() || !channel_registers_match())
  {
    (void)reject(LOGIC_SSI_DMA_FAULT_ENTRY_DMA, true);
    return;
  }
  const uint32_t flags = logic_ssi_dma_report.dma_isr_snapshot & DMA_FLAGS;
  if (flags & (DMA_ISR_TEIF2 | DMA_ISR_TEIF3))
  {
    (void)reject(LOGIC_SSI_DMA_FAULT_ENTRY_DMA, true);
    return;
  }
  if (logic_ssi_dma_report.spi_sr_snapshot & SPI_ERRORS)
  {
    (void)reject(LOGIC_SSI_DMA_FAULT_ENTRY_SPI, true);
    return;
  }
  if ((flags & (DMA_ISR_TCIF2 | DMA_ISR_TCIF3)) !=
        (DMA_ISR_TCIF2 | DMA_ISR_TCIF3) ||
      logic_ssi_dma_report.dma_cndtr_tx_snapshot != 0U ||
      logic_ssi_dma_report.dma_cndtr_rx_snapshot != 0U ||
      (logic_ssi_dma_report.spi_sr_snapshot & SPI_SR_TXE) == 0U ||
      (logic_ssi_dma_report.spi_sr_snapshot & (SPI_SR_BSY | SPI_SR_RXNE)) != 0U)
  {
    logic_ssi_dma_report.late_entries++;
    (void)reject(LOGIC_SSI_DMA_FAULT_ENTRY_NOT_READY, true);
    return;
  }
  if (!encoder_selected())
  {
    (void)reject(LOGIC_SSI_DMA_FAULT_ENTRY_SELECT, true);
    return;
  }
  if (logic_ssi_dma_report.entry_timer_snapshot >= LOGIC_SSI_DMA_TIMER_COMPARE)
  {
    logic_ssi_dma_report.late_entries++;
    (void)reject(LOGIC_SSI_DMA_FAULT_ENTRY_NOT_READY, true);
    return;
  }
  uint32_t observed;
  if (logic_ssi_dma_report.launch_timer_snapshot >= LOGIC_SSI_DMA_TIMER_COMPARE)
    observed=logic_ssi_dma_report.entry_timer_snapshot+
             LOGIC_SSI_DMA_TIMER_PERIOD_HCLK-logic_ssi_dma_report.launch_timer_snapshot;
  else if(logic_ssi_dma_report.entry_timer_snapshot>=logic_ssi_dma_report.launch_timer_snapshot)
    observed=logic_ssi_dma_report.entry_timer_snapshot-logic_ssi_dma_report.launch_timer_snapshot;
  else
  {
    logic_ssi_dma_report.late_entries++;
    (void)reject(LOGIC_SSI_DMA_FAULT_ENTRY_NOT_READY,true);
    return;
  }

  __DMB(); /* DMA TC is the transfer proof; order SRAM reads after that status. */
  const uint8_t completed[3]={dma_rx[0],dma_rx[1],dma_rx[2]};
  const uint32_t mask=LOGIC_SSI_DMA_IRQ_SAVE();
  LOGIC_SSI_DMA_IRQ_DISABLE();
  if (logic_ssi_dma_report.fault!=LOGIC_SSI_DMA_FAULT_NONE ||
      logic_ssi_dma_report.state!=LOGIC_SSI_DMA_ACTIVE || !session_active ||
      captured_ready || launch_token!=0U || active_epoch!=logic_ssi_dma_report.entry_epoch)
  {
    if (logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_NONE)
      set_fault_locked(LOGIC_SSI_DMA_FAULT_ENTRY_NOT_READY);
    abort_locked();
    LOGIC_SSI_DMA_IRQ_RESTORE(mask);
    return;
  }
  for(unsigned i=0;i<3U;i++)captured_rx[i]=completed[i];
  captured_epoch=active_epoch;
  if (observed > logic_ssi_dma_report.transfer_observed_upper_max)
    logic_ssi_dma_report.transfer_observed_upper_max = observed;
  logic_ssi_dma_report.ready_at_entry++;
  __DMB();
  captured_ready=true;
  LOGIC_SSI_DMA_IRQ_RESTORE(mask);
}

DMA_RECEIVE_CODE bool LogicSsiDma_Collect(uint8_t rx[3])
{
  const uint32_t before = LOGIC_SSI_DMA_CYCLES();
  bool ok = false;
  if (!rx || !session_active || logic_ssi_dma_report.state != LOGIC_SSI_DMA_ACTIVE ||
      !captured_ready || logic_ssi_dma_report.entry_epoch != active_epoch ||
      active_epoch != logic_ssi_dma_report.collected + 1U || launch_token != 0U ||
      logic_ssi_dma_report.prepared_permit != 0U ||
      logic_ssi_dma_report.prepared_epoch != active_epoch || captured_epoch != active_epoch)
  {
    (void)reject(LOGIC_SSI_DMA_FAULT_COLLECT_SEQUENCE, false);
    goto done;
  }

  LOGIC_SSI_DMA_COLLECT_PRECRITICAL_HOOK();
  const uint32_t mask=LOGIC_SSI_DMA_IRQ_SAVE();
  LOGIC_SSI_DMA_IRQ_DISABLE();
  if (!session_active || logic_ssi_dma_report.fault != LOGIC_SSI_DMA_FAULT_NONE ||
      logic_ssi_dma_report.state != LOGIC_SSI_DMA_ACTIVE || !captured_ready ||
      logic_ssi_dma_report.entry_epoch != active_epoch ||
      active_epoch != logic_ssi_dma_report.collected + 1U || launch_token != 0U ||
      logic_ssi_dma_report.prepared_permit != 0U ||
      logic_ssi_dma_report.prepared_epoch != active_epoch || captured_epoch != active_epoch)
  {
    if (logic_ssi_dma_report.fault == LOGIC_SSI_DMA_FAULT_NONE)
      set_fault_locked(LOGIC_SSI_DMA_FAULT_COLLECT_SEQUENCE);
    abort_locked();
    LOGIC_SSI_DMA_IRQ_RESTORE(mask);
    goto done;
  }

  uint8_t completed[3]={captured_rx[0],captured_rx[1],captured_rx[2]};
  LOGIC_SSI_DMA_DESELECT_ENCODER();
  LOGIC_SSI_DMA_DSB();
  if (!both_cs_high())
  {
    logic_ssi_dma_report.overrun_errors++;
    set_fault_locked(LOGIC_SSI_DMA_FAULT_COLLECT_SELECT);
    abort_locked();
    LOGIC_SSI_DMA_IRQ_RESTORE(mask);
    goto done;
  }
  SPI1->CR2 = prepared_spi_cr2;
  CLEAR_BIT(DMA1_Channel2->CCR, DMA_CCR_EN);
  CLEAR_BIT(DMA1_Channel3->CCR, DMA_CCR_EN);
  LOGIC_SSI_DMA_COLLECT_CRITICAL_HOOK();
  LOGIC_SSI_DMA_CLEAR_FLAGS(DMA_IFCR_CGIF2 | DMA_IFCR_CGIF3);
  rearm_dma_channels();
  LOGIC_SSI_DMA_REARM_READBACK_HOOK();
  if (!rearm_readback_ok())
  {
    logic_ssi_dma_report.overrun_errors++;
    set_fault_locked(LOGIC_SSI_DMA_FAULT_COLLECT_CONFIG);
    abort_locked();
    LOGIC_SSI_DMA_IRQ_RESTORE(mask);
    goto done;
  }
  for (unsigned i=0;i<3U;i++) rx[i]=completed[i];
  logic_ssi_dma_report.collected++;
  const uint32_t next_sequence=logic_ssi_dma_report.collected+1U;
  logic_ssi_dma_report.prepared_epoch = next_sequence;
  logic_ssi_dma_report.prepared_permit = 1U;
  captured_ready=false;
  captured_epoch=0U;
  logic_ssi_dma_report.state=LOGIC_SSI_DMA_ARMED;
  __DMB();
  launch_token=next_sequence;
  LOGIC_SSI_DMA_IRQ_RESTORE(mask);
  ok=true;
done:
  {
    const uint32_t elapsed=LOGIC_SSI_DMA_CYCLES()-before;
    if(elapsed>logic_ssi_dma_report.collect_body_max)
      logic_ssi_dma_report.collect_body_max=elapsed;
  }
  if (!ok) record_after();
  return ok;
}

bool LogicSsiDma_End(void)
{
  if (!session_active)
  {
    record_after();
    return logic_ssi_dma_report.restore_result == LOGIC_SSI_DMA_RESTORE_OK;
  }
  if (TIM2->CR1 & TIM_CR1_CEN)
  {
    const uint32_t mask=LOGIC_SSI_DMA_IRQ_SAVE();
    LOGIC_SSI_DMA_IRQ_DISABLE();
    abort_locked();
    set_fault_locked(LOGIC_SSI_DMA_FAULT_END_BUSY);
    LOGIC_SSI_DMA_IRQ_RESTORE(mask);
    logic_ssi_dma_report.restore_result=LOGIC_SSI_DMA_RESTORE_BUSY;
    record_after();
    return false;
  }
  LogicSsiDma_Abort();
  const bool drained=drain_fault_residue();
  if (!drained || !spi_idle_ok() || !both_cs_high() ||
      (SPI1->CR2 & SPI_DMA_REQUESTS) != 0U ||
      (DMA1_Channel2->CCR & DMA_CCR_EN) || (DMA1_Channel3->CCR & DMA_CCR_EN))
  {
    set_fault(LOGIC_SSI_DMA_FAULT_END_BUSY);
    logic_ssi_dma_report.restore_result=LOGIC_SSI_DMA_RESTORE_BUSY;
    record_after();
    return false;
  }

  /* Preserve only this module's DMA flags; channel 1 and other users survive. */
  LOGIC_SSI_DMA_CLEAR_FLAGS(DMA_IFCR_CGIF2 | DMA_IFCR_CGIF3);
  LOGIC_SSI_DMA_RESTORE_REG(DMA1_Channel2->CCR,0U);
  LOGIC_SSI_DMA_RESTORE_REG(DMA1_Channel2->CNDTR,saved_ch2.cndtr);
  LOGIC_SSI_DMA_RESTORE_REG(DMA1_Channel2->CPAR,saved_ch2.cpar);
  LOGIC_SSI_DMA_RESTORE_REG(DMA1_Channel2->CMAR,saved_ch2.cmar);
  LOGIC_SSI_DMA_RESTORE_REG(DMA1_Channel2->CCR,saved_ch2.ccr);
  LOGIC_SSI_DMA_RESTORE_REG(DMA1_Channel3->CCR,0U);
  LOGIC_SSI_DMA_RESTORE_REG(DMA1_Channel3->CNDTR,saved_ch3.cndtr);
  LOGIC_SSI_DMA_RESTORE_REG(DMA1_Channel3->CPAR,saved_ch3.cpar);
  LOGIC_SSI_DMA_RESTORE_REG(DMA1_Channel3->CMAR,saved_ch3.cmar);
  LOGIC_SSI_DMA_RESTORE_REG(DMA1_Channel3->CCR,saved_ch3.ccr);
  LOGIC_SSI_DMA_RESTORE_REG(SPI1->CR2,saved_spi_cr2);
  record_after();
  const bool restored = DMA1_Channel2->CCR==saved_ch2.ccr &&
      DMA1_Channel2->CNDTR==saved_ch2.cndtr && DMA1_Channel2->CPAR==saved_ch2.cpar &&
      DMA1_Channel2->CMAR==saved_ch2.cmar && DMA1_Channel3->CCR==saved_ch3.ccr &&
      DMA1_Channel3->CNDTR==saved_ch3.cndtr && DMA1_Channel3->CPAR==saved_ch3.cpar &&
      DMA1_Channel3->CMAR==saved_ch3.cmar && SPI1->CR2==saved_spi_cr2 &&
      (RCC->AHBENR & RCC_AHBENR_DMA1EN)!=0U;
  if (!saved_dma_clock) __HAL_RCC_DMA1_CLK_DISABLE();
  logic_ssi_dma_report.dma_clock_after=RCC->AHBENR&RCC_AHBENR_DMA1EN;
  session_active=false;
  const bool clock_restored=logic_ssi_dma_report.dma_clock_after==saved_dma_clock;
  logic_ssi_dma_report.restore_result=(restored&&clock_restored)?
      LOGIC_SSI_DMA_RESTORE_OK:LOGIC_SSI_DMA_RESTORE_VERIFY;
  if (!(restored&&clock_restored)) set_fault(LOGIC_SSI_DMA_FAULT_RESTORE);
  else if (logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_NONE)
    logic_ssi_dma_report.state=LOGIC_SSI_DMA_DONE;
  record_after();
  return restored&&clock_restored;
}
