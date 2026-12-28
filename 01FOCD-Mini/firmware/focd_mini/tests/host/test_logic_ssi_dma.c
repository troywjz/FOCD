#undef NDEBUG
#include "main.h"
#include "logic_ssi_dma.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static DMA_TypeDef dma_regs;
static DMA_Channel_TypeDef ch2_regs,ch3_regs;
static SPI_TypeDef spi_regs;
static TIM_TypeDef tim1_regs,tim2_regs,tim3_regs,tim4_regs;
static GPIO_TypeDef gpioa_regs,gpiob_regs;
static RCC_TypeDef rcc_regs;
static NVIC_Type nvic_regs;
static USART_TypeDef usart3_regs;
static I2C_TypeDef i2c1_regs;
static DWT_Type dwt_regs;
#undef DMA1
#undef DMA1_Channel2
#undef DMA1_Channel3
#undef SPI1
#undef TIM1
#undef TIM2
#undef TIM3
#undef TIM4
#undef GPIOA
#undef GPIOB
#undef RCC
#undef NVIC
#undef USART3
#undef I2C1
#undef DWT
#define DMA1 (&dma_regs)
#define DMA1_Channel2 (&ch2_regs)
#define DMA1_Channel3 (&ch3_regs)
#define SPI1 (&spi_regs)
#define TIM1 (&tim1_regs)
#define TIM2 (&tim2_regs)
#define TIM3 (&tim3_regs)
#define TIM4 (&tim4_regs)
#define GPIOA (&gpioa_regs)
#define GPIOB (&gpiob_regs)
#define RCC (&rcc_regs)
#define NVIC (&nvic_regs)
#define USART3 (&usart3_regs)
#define I2C1 (&i2c1_regs)
#define DWT (&dwt_regs)

static bool pending2,pending3,stuck_select,fail_restore;
static bool inject_abort_before_collect,inject_abort_during_collect;
static bool inject_fault_in_claim,pending_abort,pending_fault;
static bool corrupt_prepared_config;
static bool corrupt_rearm_readback;
static bool drain_clears,drain_saw_dr,drain_saw_sr;
static uint32_t drain_read_order,dr_order,sr_order;
static uint32_t select_advance;
static volatile uint32_t *restore_stuck_address;
static uint32_t cycle_tick,mock_primask,irq_disable_count;
static void set_fault(LogicSsiDmaFault fault);
static uint32_t flags_cleared(uint32_t mask)
{
  uint32_t clear=0U;
  if(mask&DMA_IFCR_CGIF2)clear|=DMA_ISR_GIF2|DMA_ISR_TCIF2|DMA_ISR_HTIF2|DMA_ISR_TEIF2;
  if(mask&DMA_IFCR_CGIF3)clear|=DMA_ISR_GIF3|DMA_ISR_TCIF3|DMA_ISR_HTIF3|DMA_ISR_TEIF3;
  return clear;
}
static uint32_t test_drain_read_dr(void)
{
  drain_saw_dr=true;dr_order=++drain_read_order;
  const uint32_t value=SPI1->DR;
  if(drain_clears)SPI1->SR&=~SPI_SR_RXNE;
  return value;
}
static uint32_t test_drain_read_sr(void)
{
  drain_saw_sr=true;sr_order=++drain_read_order;
  const uint32_t observed=SPI1->SR;
  if(drain_clears)SPI1->SR&=~SPI_SR_OVR;
  return observed;
}
static void test_irq_restore(uint32_t mask)
{
  mock_primask=mask;
  if(mask)return;
  if(pending_fault){pending_fault=false;set_fault(LOGIC_SSI_DMA_FAULT_COLLECT_DMA);}
  if(pending_abort){pending_abort=false;LogicSsiDma_Abort();}
}
static uint32_t pending_irq(IRQn_Type irq)
{return irq==DMA1_Channel2_IRQn?pending2:irq==DMA1_Channel3_IRQn?pending3:0U;}
#undef NVIC_GetPendingIRQ
#define NVIC_GetPendingIRQ(irq) pending_irq(irq)
#define LOGIC_SSI_DMA_CYCLES() (dwt_regs.CYCCNT+=cycle_tick)
#define LOGIC_SSI_DMA_TIMER_COUNT() (TIM2->CNT)
#define LOGIC_SSI_DMA_DSB() ((void)0)
#undef __DMB
#define __DMB() ((void)0)
#define LOGIC_SSI_DMA_SELECT_ENCODER() do { \
  if(!stuck_select){GPIOA->BRR=ENC_CS_Pin;GPIOA->ODR&=~ENC_CS_Pin;GPIOA->IDR&=~ENC_CS_Pin;} \
  TIM2->CNT+=select_advance; \
} while(0)
#define LOGIC_SSI_DMA_DESELECT_ENCODER() do { \
  if(!stuck_select){GPIOA->BSRR=ENC_CS_Pin;GPIOA->ODR|=ENC_CS_Pin;GPIOA->IDR|=ENC_CS_Pin;} \
} while(0)
#define LOGIC_SSI_DMA_CLEAR_FLAGS(mask) do {DMA1->IFCR=(mask);DMA1->ISR&=~flags_cleared(mask);} while(0)
#define LOGIC_SSI_DMA_RESTORE_REG(reg,value) do { \
  if(!fail_restore||(volatile uint32_t *)&(reg)!=restore_stuck_address)(reg)=(value); \
} while(0)
#define LOGIC_SSI_DMA_IRQ_SAVE() (mock_primask)
#define LOGIC_SSI_DMA_IRQ_DISABLE() do {mock_primask=1U;++irq_disable_count;} while(0)
#define LOGIC_SSI_DMA_IRQ_RESTORE(mask) test_irq_restore(mask)
#define LOGIC_SSI_DMA_FIRST_FAULT_HOOK() do {if(inject_fault_in_claim){inject_fault_in_claim=false;pending_fault=true;}} while(0)
#define LOGIC_SSI_DMA_COLLECT_PRECRITICAL_HOOK() do { \
  if(inject_abort_before_collect){inject_abort_before_collect=false;LogicSsiDma_Abort();} \
} while(0)
#define LOGIC_SSI_DMA_COLLECT_CRITICAL_HOOK() do { \
  if(inject_abort_during_collect&&mock_primask){inject_abort_during_collect=false;pending_abort=true;} \
} while(0)
#define LOGIC_SSI_DMA_PREPARED_CONFIG_HOOK() do { \
  if(corrupt_prepared_config){corrupt_prepared_config=false;DMA1_Channel2->CMAR^=4U;} \
} while(0)
#define LOGIC_SSI_DMA_REARM_READBACK_HOOK() do { \
  if(corrupt_rearm_readback){corrupt_rearm_readback=false;DMA1_Channel2->CNDTR=2U;} \
} while(0)
#define LOGIC_SSI_DMA_DRAIN_READ_DR() test_drain_read_dr()
#define LOGIC_SSI_DMA_DRAIN_READ_SR() test_drain_read_sr()

#include "../../Core/Src/logic_ssi_dma.c"

static void fixture(bool dma_clock)
{
  memset(&dma_regs,0,sizeof dma_regs);memset(&ch2_regs,0,sizeof ch2_regs);
  memset(&ch3_regs,0,sizeof ch3_regs);memset(&spi_regs,0,sizeof spi_regs);
  memset(&tim1_regs,0,sizeof tim1_regs);memset(&tim2_regs,0,sizeof tim2_regs);
  memset(&tim3_regs,0,sizeof tim3_regs);memset(&tim4_regs,0,sizeof tim4_regs);
  memset(&gpioa_regs,0,sizeof gpioa_regs);memset(&gpiob_regs,0,sizeof gpiob_regs);
  memset(&rcc_regs,0,sizeof rcc_regs);memset(&nvic_regs,0,sizeof nvic_regs);
  memset(&usart3_regs,0,sizeof usart3_regs);memset(&i2c1_regs,0,sizeof i2c1_regs);
  memset(&dwt_regs,0,sizeof dwt_regs);
  memset((void *)&logic_ssi_dma_report,0,sizeof logic_ssi_dma_report);
  session_active=false;captured_ready=false;active_epoch=0U;
  saved_dma_clock=0U;saved_spi_cr2=0U;
  saved_ch2=(DmaChannelSaved){0};saved_ch3=(DmaChannelSaved){0};
  pending2=pending3=stuck_select=fail_restore=false;
  inject_abort_before_collect=inject_abort_during_collect=false;
  inject_fault_in_claim=pending_abort=pending_fault=false;
  corrupt_prepared_config=false;
  corrupt_rearm_readback=false;
  drain_clears=true;drain_saw_dr=drain_saw_sr=false;
  drain_read_order=dr_order=sr_order=0U;
  mock_primask=irq_disable_count=0U;
  select_advance=0U;restore_stuck_address=NULL;cycle_tick=3U;
  if(dma_clock)RCC->AHBENR|=RCC_AHBENR_DMA1EN;
  RCC->APB2ENR=RCC_APB2ENR_TIM1EN;
  RCC->APB1ENR=RCC_APB1ENR_TIM2EN|RCC_APB1ENR_TIM3EN|RCC_APB1ENR_TIM4EN;
  GPIOA->ODR=GPIOA->IDR=DRV_CS_Pin|ENC_CS_Pin;
  GPIOB->IDR=GPIO_PIN_4;
  SPI1->CR1=SPI_STREAM_EXPECTED;SPI1->CR2=0U;SPI1->SR=SPI_SR_TXE;
  TIM2->CR1=0U;TIM2->CR2=TIM_CR2_MMS_1;TIM2->DIER=TIM_DIER_CC1IE;
  TIM2->PSC=0U;TIM2->ARR=LOGIC_SSI_DMA_TIMER_PERIOD_HCLK-1U;
  TIM2->CCR1=LOGIC_SSI_DMA_TIMER_COMPARE;TIM2->CCER=0U;TIM2->CNT=2U;
  ch2_regs=(DMA_Channel_TypeDef){.CPAR=0x11223344U,.CMAR=0x55667788U};
  ch3_regs=(DMA_Channel_TypeDef){.CPAR=0x22334455U,.CMAR=0x66778899U};
  DMA1->ISR=DMA_ISR_GIF1|DMA_ISR_TCIF1;
}
static void complete_wire_frame(void)
{
  DMA1->ISR|=DMA_ISR_GIF2|DMA_ISR_TCIF2|DMA_ISR_HTIF2|
             DMA_ISR_GIF3|DMA_ISR_TCIF3|DMA_ISR_HTIF3;
  DMA1_Channel2->CNDTR=DMA1_Channel3->CNDTR=0U;
  /* F1 hardware may clear EN when normal-mode CNDTR reaches zero. */
  DMA1_Channel2->CCR&=~DMA_CCR_EN;DMA1_Channel3->CCR&=~DMA_CCR_EN;
  SPI1->SR=SPI_SR_TXE;
}
static void start_session(void)
{assert(LogicSsiDma_Begin());assert(logic_ssi_dma_report.state==LOGIC_SSI_DMA_ARMED);TIM2->CR1|=TIM_CR1_CEN;}
static void end_session(void)
{
  TIM2->CR1&=~TIM_CR1_CEN;
  assert(LogicSsiDma_End());
}

static void test_normal_frame_and_restore(void)
{
  fixture(false);const uint32_t channel1=DMA1->ISR;
  start_session();assert((RCC->AHBENR&RCC_AHBENR_DMA1EN)!=0U);
  assert(logic_ssi_dma_report.prepared_epoch==1U&&logic_ssi_dma_report.prepared_permit==1U);
  assert(DMA1_Channel2->CNDTR==3U&&(DMA1_Channel2->CCR&DMA_CCR_EN));
  assert(DMA1_Channel3->CNDTR==3U&&(DMA1_Channel3->CCR&DMA_CCR_EN));
  assert((SPI1->CR2&SPI_CR2_RXDMAEN)&&!(SPI1->CR2&SPI_CR2_TXDMAEN));
  assert(LogicSsiDma_Launch());
  assert(logic_ssi_dma_report.starts==1U&&logic_ssi_dma_report.start_latency_max<=128U);
  assert(logic_ssi_dma_report.prepared_permit==0U);
  assert((SPI1->CR2&(SPI_CR2_RXDMAEN|SPI_CR2_TXDMAEN))==
         (SPI_CR2_RXDMAEN|SPI_CR2_TXDMAEN));
  assert((GPIOA->ODR&ENC_CS_Pin)==0U);
  TIM2->CNT=45U;complete_wire_frame();
  dma_rx[0]=0x8dU;dma_rx[1]=0xc0U;dma_rx[2]=0x17U;
  LogicSsiDma_CaptureEntry();
  assert(logic_ssi_dma_report.ready_at_entry==1U&&logic_ssi_dma_report.entry_epoch==1U);
  assert(logic_ssi_dma_report.transfer_observed_upper_max==
         logic_ssi_dma_report.entry_timer_snapshot-logic_ssi_dma_report.launch_timer_snapshot);
  dma_rx[0]=0xeeU;dma_rx[1]=0xeeU;dma_rx[2]=0xeeU; /* Accepted frame is already frozen. */
  uint8_t rx[3]={0xaaU,0xaaU,0xaaU};assert(LogicSsiDma_Collect(rx));
  assert(rx[0]==0x8dU&&rx[1]==0xc0U&&rx[2]==0x17U);
  assert(logic_ssi_dma_report.collected==1U&&logic_ssi_dma_report.state==LOGIC_SSI_DMA_ARMED);
  assert(logic_ssi_dma_report.prepared_epoch==2U&&logic_ssi_dma_report.prepared_permit==1U);
  assert((DMA1->ISR&(DMA_ISR_GIF1|DMA_ISR_TCIF1))==channel1);
  assert((DMA1->ISR&(DMA_ISR_GIF2|DMA_ISR_GIF3))==0U);
  assert(both_cs_high()&&(SPI1->CR2&SPI_CR2_RXDMAEN)&&!(SPI1->CR2&SPI_CR2_TXDMAEN));
  assert(DMA1_Channel2->CNDTR==3U&&(DMA1_Channel2->CCR&DMA_CCR_EN));
  assert(DMA1_Channel3->CNDTR==3U&&(DMA1_Channel3->CCR&DMA_CCR_EN));
  assert((SPI1->CR2&SPI_CR2_RXDMAEN)&&!(SPI1->CR2&SPI_CR2_TXDMAEN));
  end_session();
  assert(logic_ssi_dma_report.state==LOGIC_SSI_DMA_DONE);
  assert(!(RCC->AHBENR&RCC_AHBENR_DMA1EN));
  assert(DMA1_Channel2->CPAR==0x11223344U&&DMA1_Channel2->CMAR==0x55667788U);
  assert(DMA1_Channel3->CPAR==0x22334455U&&DMA1_Channel3->CMAR==0x66778899U);
  assert((DMA1->ISR&(DMA_ISR_GIF1|DMA_ISR_TCIF1))==channel1);
}

static void test_launch_and_sequence_faults(void)
{
  fixture(true);start_session();TIM2->CNT=129U;
  assert(!LogicSsiDma_Launch());
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_LAUNCH_LATE);
  assert(logic_ssi_dma_report.launch_timer_snapshot==129U&&
         logic_ssi_dma_report.start_latency_max==0U);
  assert(logic_ssi_dma_report.starts==0U&&both_cs_high());end_session();

  fixture(true);start_session();assert(LogicSsiDma_Launch());
  assert(!LogicSsiDma_Launch());
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_LAUNCH_STATE);
  assert(both_cs_high());end_session();

  fixture(true);start_session();assert(LogicSsiDma_Launch());
  DMA1_Channel2->CMAR^=4U;complete_wire_frame();
  LogicSsiDma_CaptureEntry();uint8_t invalid_rx[3]={0x91U,0x92U,0x93U};
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_ENTRY_DMA&&
         logic_ssi_dma_report.ready_at_entry==0U);
  assert(!LogicSsiDma_Collect(invalid_rx));
  assert(invalid_rx[0]==0x91U&&invalid_rx[1]==0x92U&&invalid_rx[2]==0x93U);
  end_session();

  fixture(true);start_session();assert(LogicSsiDma_Launch());complete_wire_frame();
  dma_rx[0]=1U;dma_rx[1]=2U;dma_rx[2]=3U;TIM2->CNT=40U;
  LogicSsiDma_CaptureEntry();uint8_t rx[3]={0U,0U,0U};assert(LogicSsiDma_Collect(rx));
  memset(rx,0xa5,sizeof rx);assert(!LogicSsiDma_Collect(rx));
  assert(rx[0]==0xa5U&&rx[1]==0xa5U&&rx[2]==0xa5U);
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_COLLECT_SEQUENCE);end_session();
}

static void test_entry_not_ready_never_waits(void)
{
  fixture(true);start_session();assert(LogicSsiDma_Launch());
  TIM2->CNT=40U;LogicSsiDma_CaptureEntry();
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_ENTRY_NOT_READY);
  assert(logic_ssi_dma_report.ready_at_entry==0U&&logic_ssi_dma_report.late_entries==1U);
  complete_wire_frame();dma_rx[0]=9U;dma_rx[1]=8U;dma_rx[2]=7U;
  uint8_t rx[3]={0xa1U,0xa2U,0xa3U};
  assert(!LogicSsiDma_Collect(rx));
  assert(rx[0]==0xa1U&&rx[1]==0xa2U&&rx[2]==0xa3U);
  assert(logic_ssi_dma_report.transfer_observed_upper_max==0U);end_session();
}
static void test_duplicate_capture_refuses_frame(void)
{
  fixture(true);start_session();assert(LogicSsiDma_Launch());
  complete_wire_frame();TIM2->CNT=40U;LogicSsiDma_CaptureEntry();
  assert(logic_ssi_dma_report.ready_at_entry==1U);
  LogicSsiDma_CaptureEntry();
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_ENTRY_NOT_READY);
  uint8_t rx[3]={0x51U,0x52U,0x53U};assert(!LogicSsiDma_Collect(rx));
  assert(rx[0]==0x51U&&rx[1]==0x52U&&rx[2]==0x53U);end_session();
}
static void test_pending_capture_cannot_be_overrun(void)
{
  fixture(true);start_session();assert(LogicSsiDma_Launch());complete_wire_frame();
  dma_rx[0]=0x41U;dma_rx[1]=0x42U;dma_rx[2]=0x43U;TIM2->CNT=40U;
  LogicSsiDma_CaptureEntry();assert(captured_ready&&launch_token==0U);
  assert(!LogicSsiDma_Launch());
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_LAUNCH_STATE&&
         !captured_ready&&launch_token==0U);
  uint8_t rx[3]={0x51U,0x52U,0x53U};assert(!LogicSsiDma_Collect(rx));
  assert(rx[0]==0x51U&&rx[1]==0x52U&&rx[2]==0x53U);end_session();
}
static void test_collect_abort_races(void)
{
  fixture(true);start_session();assert(LogicSsiDma_Launch());complete_wire_frame();
  TIM2->CNT=40U;LogicSsiDma_CaptureEntry();
  inject_abort_before_collect=true;
  uint8_t rx[3]={0x31U,0x32U,0x33U};
  assert(!LogicSsiDma_Collect(rx));
  assert(rx[0]==0x31U&&rx[1]==0x32U&&rx[2]==0x33U);
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_COLLECT_SEQUENCE);
  end_session();

  fixture(true);start_session();assert(LogicSsiDma_Launch());complete_wire_frame();
  TIM2->CNT=40U;LogicSsiDma_CaptureEntry();dma_rx[0]=0x41U;dma_rx[1]=0x42U;dma_rx[2]=0x43U;
  inject_abort_during_collect=true;
  assert(LogicSsiDma_Collect(rx));
  assert(rx[0]==0x41U&&rx[1]==0x42U&&rx[2]==0x43U);
  assert(logic_ssi_dma_report.state==LOGIC_SSI_DMA_ABORTED&&
         !(DMA1_Channel2->CCR&DMA_CCR_EN)&&both_cs_high());
  end_session();
}
static void test_first_fault_is_atomic(void)
{
  fixture(true);inject_fault_in_claim=true;
  set_fault(LOGIC_SSI_DMA_FAULT_ENTRY_DMA);
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_ENTRY_DMA);
  assert(irq_disable_count>=2U&&mock_primask==0U);
  mock_primask=1U;set_fault(LOGIC_SSI_DMA_FAULT_COLLECT_SPI);
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_ENTRY_DMA&&mock_primask==1U);
  mock_primask=0U;
}

static void test_entry_and_collect_faults(void)
{
  fixture(true);start_session();assert(LogicSsiDma_Launch());complete_wire_frame();
  TIM2->CNT=30U;SPI1->CR1^=SPI_CR1_CPHA;LogicSsiDma_CaptureEntry();
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_ENTRY_SPI&&
         logic_ssi_dma_report.ready_at_entry==0U);end_session();

  fixture(true);start_session();assert(LogicSsiDma_Launch());complete_wire_frame();
  TIM2->CNT=30U;DMA1_Channel2->CMAR^=4U;LogicSsiDma_CaptureEntry();
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_ENTRY_DMA&&
         logic_ssi_dma_report.ready_at_entry==0U);end_session();

  fixture(true);start_session();assert(LogicSsiDma_Launch());complete_wire_frame();
  TIM2->CNT=30U;TIM2->PSC=1U;LogicSsiDma_CaptureEntry();
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_ENTRY_DMA&&
         logic_ssi_dma_report.ready_at_entry==0U);end_session();

  fixture(true);start_session();assert(LogicSsiDma_Launch());
  complete_wire_frame();DMA1->ISR|=DMA_ISR_TEIF2;LogicSsiDma_CaptureEntry();
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_ENTRY_DMA);
  fail_restore=true;restore_stuck_address=(volatile uint32_t *)&DMA1_Channel2->CMAR;
  TIM2->CR1&=~TIM_CR1_CEN;assert(!LogicSsiDma_End());
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_ENTRY_DMA);

  fixture(true);start_session();assert(LogicSsiDma_Launch());
  complete_wire_frame();SPI1->DR=0x5aU;SPI1->SR|=SPI_SR_RXNE|SPI_SR_OVR;LogicSsiDma_CaptureEntry();
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_ENTRY_SPI);
  TIM2->CR1&=~TIM_CR1_CEN;assert(LogicSsiDma_End());
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_ENTRY_SPI&&
         logic_ssi_dma_report.restore_result==LOGIC_SSI_DMA_RESTORE_OK);
  assert(logic_ssi_dma_report.drain_result==LOGIC_SSI_DMA_DRAIN_DONE&&
         logic_ssi_dma_report.drain_count==1U&&logic_ssi_dma_report.spi_dr_discarded==0x5aU&&
         logic_ssi_dma_report.spi_sr_before_drain==(SPI_SR_TXE|SPI_SR_RXNE|SPI_SR_OVR)&&
         logic_ssi_dma_report.spi_sr_after_drain==(SPI_SR_TXE|SPI_SR_OVR)&&
         logic_ssi_dma_report.spi_sr_verify_after_drain==SPI_SR_TXE&&
         drain_saw_dr&&drain_saw_sr&&dr_order<sr_order);

  fixture(true);start_session();assert(LogicSsiDma_Launch());
  complete_wire_frame();GPIOA->IDR|=ENC_CS_Pin;LogicSsiDma_CaptureEntry();
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_ENTRY_SELECT);end_session();

  fixture(true);start_session();assert(LogicSsiDma_Launch());complete_wire_frame();
  dma_rx[0]=0x61U;dma_rx[1]=0x62U;dma_rx[2]=0x63U;TIM2->CNT=30U;
  LogicSsiDma_CaptureEntry();DMA1_Channel2->CMAR^=4U;
  dma_rx[0]=0x71U;dma_rx[1]=0x72U;dma_rx[2]=0x73U;
  uint8_t rx[3]={0xeeU,0xeeU,0xeeU};assert(LogicSsiDma_Collect(rx));
  assert(rx[0]==0x61U&&rx[1]==0x62U&&rx[2]==0x63U);
  end_session();

  fixture(true);start_session();assert(LogicSsiDma_Launch());complete_wire_frame();
  dma_rx[0]=0x21U;dma_rx[1]=0x22U;dma_rx[2]=0x23U;TIM2->CNT=30U;
  LogicSsiDma_CaptureEntry();SPI1->CR1^=SPI_CR1_CPHA;
  assert(LogicSsiDma_Collect(rx));assert(rx[0]==0x21U&&rx[1]==0x22U&&rx[2]==0x23U);
  end_session();

  fixture(true);start_session();assert(LogicSsiDma_Launch());complete_wire_frame();
  dma_rx[0]=0x31U;dma_rx[1]=0x32U;dma_rx[2]=0x33U;TIM2->CNT=30U;
  LogicSsiDma_CaptureEntry();SPI1->SR|=SPI_SR_MODF;
  assert(LogicSsiDma_Collect(rx));assert(rx[0]==0x31U&&rx[1]==0x32U&&rx[2]==0x33U);
  TIM2->CR1&=~TIM_CR1_CEN;assert(!LogicSsiDma_End());
  assert(logic_ssi_dma_report.restore_result==LOGIC_SSI_DMA_RESTORE_BUSY);

  fixture(true);start_session();assert(LogicSsiDma_Launch());complete_wire_frame();
  dma_rx[0]=0x81U;dma_rx[1]=0x82U;dma_rx[2]=0x83U;TIM2->CNT=30U;
  LogicSsiDma_CaptureEntry();corrupt_rearm_readback=true;
  rx[0]=0xc1U;rx[1]=0xc2U;rx[2]=0xc3U;
  assert(!LogicSsiDma_Collect(rx));
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_COLLECT_CONFIG&&
         launch_token==0U&&!captured_ready&&rx[0]==0xc1U&&rx[1]==0xc2U&&rx[2]==0xc3U);
  end_session();

  fixture(true);start_session();assert(LogicSsiDma_Launch());complete_wire_frame();
  dma_rx[0]=0x91U;dma_rx[1]=0x92U;dma_rx[2]=0x93U;TIM2->CNT=30U;
  LogicSsiDma_CaptureEntry();GPIOA->IDR|=ENC_CS_Pin;
  assert(LogicSsiDma_Collect(rx));
  assert(rx[0]==0x91U&&rx[1]==0x92U&&rx[2]==0x93U);end_session();
}

static void test_resource_refusal(void)
{
  fixture(true);TIM2->CR2=0U;TIM2->DIER=0U;TIM2->ARR=65535U;
  assert(LogicSsiDma_Begin());assert(logic_ssi_dma_report.prepared_epoch==1U&&launch_token==1U);
  TIM2->CR1=0U;assert(LogicSsiDma_End());

  fixture(false);DMA1_Channel2->CCR=DMA_CCR_EN;
  assert(!LogicSsiDma_Begin());assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_BEGIN_RESOURCE);
  assert(!(RCC->AHBENR&RCC_AHBENR_DMA1EN));
  assert(!LogicSsiDma_Begin()); /* First fault is sticky; no retry/reset. */
  fixture(false);DMA1->ISR|=DMA_ISR_GIF3;
  assert(!LogicSsiDma_Begin());assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_BEGIN_RESOURCE);
  fixture(false);pending2=true;
  assert(!LogicSsiDma_Begin());assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_BEGIN_RESOURCE);
  fixture(false);NVIC->ISER[((uint32_t)DMA1_Channel3_IRQn)>>5U]|=1UL<<((uint32_t)DMA1_Channel3_IRQn&31U);
  assert(!LogicSsiDma_Begin());assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_BEGIN_RESOURCE);
  fixture(false);SPI1->CR2=SPI_CR2_RXDMAEN;
  assert(!LogicSsiDma_Begin());assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_BEGIN_RESOURCE);
  fixture(false);TIM4->DIER=TIM_DIER_CC2DE;
  assert(!LogicSsiDma_Begin());assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_BEGIN_RESOURCE);
  fixture(false);RCC->APB1ENR|=RCC_APB1ENR_USART3EN;USART3->CR3=USART_CR3_DMAT;
  assert(!LogicSsiDma_Begin());assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_BEGIN_RESOURCE);
  fixture(false);RCC->APB1ENR|=RCC_APB1ENR_I2C1EN;I2C1->CR2=I2C_CR2_DMAEN;
  assert(!LogicSsiDma_Begin());assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_BEGIN_RESOURCE);
  fixture(false);TIM2->CR1=TIM_CR1_CEN;
  assert(!LogicSsiDma_Begin());assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_BEGIN_RESOURCE);
  fixture(false);SPI1->CR1^=SPI_CR1_CPHA;
  assert(!LogicSsiDma_Begin());assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_BEGIN_SPI);
  fixture(true);corrupt_prepared_config=true;
  fail_restore=true;restore_stuck_address=(volatile uint32_t *)&DMA1_Channel2->CMAR;
  assert(!LogicSsiDma_Begin());
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_BEGIN_RESOURCE&&
         logic_ssi_dma_report.restore_result==LOGIC_SSI_DMA_RESTORE_VERIFY);
  assert(!(SPI1->CR2&SPI_CR2_TXDMAEN)&&!(DMA1_Channel2->CCR&DMA_CCR_EN)&&
         !(DMA1_Channel3->CCR&DMA_CCR_EN));
}

static void test_end_busy_and_restore_failure(void)
{
  fixture(true);start_session();TIM2->CR1|=TIM_CR1_CEN;
  assert(!LogicSsiDma_End());
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_END_BUSY&&
         logic_ssi_dma_report.restore_result==LOGIC_SSI_DMA_RESTORE_BUSY);
  assert(!(SPI1->CR2&(SPI_CR2_RXDMAEN|SPI_CR2_TXDMAEN))&&
         !(DMA1_Channel2->CCR&DMA_CCR_EN)&&!(DMA1_Channel3->CCR&DMA_CCR_EN)&&both_cs_high());
  TIM2->CR1&=~TIM_CR1_CEN;assert(LogicSsiDma_End());
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_END_BUSY);

  fixture(true);start_session();
  fail_restore=true;restore_stuck_address=(volatile uint32_t *)&DMA1_Channel2->CMAR;
  TIM2->CR1&=~TIM_CR1_CEN;assert(!LogicSsiDma_End());
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_RESTORE&&
         logic_ssi_dma_report.restore_result==LOGIC_SSI_DMA_RESTORE_VERIFY);
}
static void test_fault_drain_refusals(void)
{
  fixture(true);start_session();assert(LogicSsiDma_Launch());complete_wire_frame();
  SPI1->DR=0x6bU;SPI1->SR|=SPI_SR_RXNE|SPI_SR_OVR;LogicSsiDma_CaptureEntry();
  drain_clears=false;TIM2->CR1&=~TIM_CR1_CEN;
  assert(!LogicSsiDma_End());
  assert(logic_ssi_dma_report.drain_result==LOGIC_SSI_DMA_DRAIN_PENDING&&
         logic_ssi_dma_report.drain_count==1U&&logic_ssi_dma_report.spi_dr_discarded==0x6bU&&
         logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_ENTRY_SPI);

  fixture(true);start_session();assert(LogicSsiDma_Launch());complete_wire_frame();
  SPI1->DR=0x7cU;SPI1->SR=SPI_SR_TXE|SPI_SR_BSY|SPI_SR_RXNE|SPI_SR_OVR;
  LogicSsiDma_CaptureEntry();TIM2->CR1&=~TIM_CR1_CEN;
  assert(!LogicSsiDma_End());
  assert(logic_ssi_dma_report.drain_result==LOGIC_SSI_DMA_DRAIN_UNSAFE&&
         logic_ssi_dma_report.drain_count==0U&&!drain_saw_dr&&!drain_saw_sr);

  fixture(true);start_session();assert(LogicSsiDma_Launch());complete_wire_frame();
  SPI1->DR=0x3dU;SPI1->SR=SPI_SR_TXE|SPI_SR_MODF|SPI_SR_RXNE|SPI_SR_OVR;
  LogicSsiDma_CaptureEntry();TIM2->CR1&=~TIM_CR1_CEN;
  assert(!LogicSsiDma_End());
  assert(logic_ssi_dma_report.drain_result==LOGIC_SSI_DMA_DRAIN_UNSAFE&&
         logic_ssi_dma_report.drain_count==0U&&!drain_saw_dr&&!drain_saw_sr);
}

static void test_late_after_select_and_first_fault(void)
{
  fixture(true);start_session();select_advance=LOGIC_SSI_DMA_START_LIMIT_HCLK+1U;
  assert(!LogicSsiDma_Launch());
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_LAUNCH_LATE);
  select_advance=0U;TIM2->CR1&=~TIM_CR1_CEN;
  assert(LogicSsiDma_End());assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_LAUNCH_LATE);
}
static void test_cc1_advance_window_and_epochs(void)
{
  fixture(true);start_session();
  TIM2->CNT=LOGIC_SSI_DMA_TIMER_COMPARE;
  assert(LogicSsiDma_Launch());
  assert(logic_ssi_dma_report.launch_timer_snapshot==LOGIC_SSI_DMA_TIMER_COMPARE&&
         logic_ssi_dma_report.start_latency_max==0U&&
         logic_ssi_dma_report.launch_offset_min==(uint32_t)(int32_t)-128&&
         logic_ssi_dma_report.launch_offset_max==(uint32_t)(int32_t)-128);
  complete_wire_frame();TIM2->CNT=360U;LogicSsiDma_CaptureEntry();
  assert(logic_ssi_dma_report.transfer_observed_upper_max==488U);
  uint8_t rx[3];assert(LogicSsiDma_Collect(rx));

  TIM2->CNT=LOGIC_SSI_DMA_TIMER_PERIOD_HCLK-1U;
  assert(LogicSsiDma_Launch());
  assert((int32_t)logic_ssi_dma_report.launch_offset_min==-128&&
         (int32_t)logic_ssi_dma_report.launch_offset_max==-1);
  complete_wire_frame();TIM2->CNT=400U;LogicSsiDma_CaptureEntry();assert(LogicSsiDma_Collect(rx));

  TIM2->CNT=128U;assert(LogicSsiDma_Launch());
  assert(logic_ssi_dma_report.start_latency_max==128U&&
         (int32_t)logic_ssi_dma_report.launch_offset_max==128);
  LogicSsiDma_Abort();TIM2->CR1=0U;assert(LogicSsiDma_End());

  fixture(true);start_session();uint8_t frame[3];
  for(uint32_t seq=1U;seq<=2400U;seq++)
  {
    TIM2->CNT=LOGIC_SSI_DMA_TIMER_COMPARE;
    assert(LogicSsiDma_Launch());complete_wire_frame();TIM2->CNT=360U;
    LogicSsiDma_CaptureEntry();assert(logic_ssi_dma_report.entry_epoch==seq);
    assert(LogicSsiDma_Collect(frame));
  }
  assert(logic_ssi_dma_report.starts==2400U&&logic_ssi_dma_report.collected==2400U&&
         logic_ssi_dma_report.ready_at_entry==2400U&&logic_ssi_dma_report.expected_sequence==2400U&&
         logic_ssi_dma_report.prepared_epoch==2401U&&logic_ssi_dma_report.prepared_permit==1U);
  assert(logic_ssi_dma_report.transfer_observed_upper_max==488U&&
         logic_ssi_dma_report.start_latency_max==0U);
  end_session();

  fixture(true);start_session();TIM2->CNT=LOGIC_SSI_DMA_START_LIMIT_HCLK;
  assert(LogicSsiDma_Launch());LogicSsiDma_Abort();TIM2->CR1=0U;assert(LogicSsiDma_End());
  fixture(true);start_session();TIM2->CNT=LOGIC_SSI_DMA_START_LIMIT_HCLK+1U;
  assert(!LogicSsiDma_Launch());
  assert(logic_ssi_dma_report.launch_timer_snapshot==129U&&
         logic_ssi_dma_report.start_latency_max==0U);TIM2->CR1=0U;assert(LogicSsiDma_End());
  fixture(true);start_session();TIM2->CNT=LOGIC_SSI_DMA_TIMER_COMPARE;
  assert(LogicSsiDma_Launch());complete_wire_frame();TIM2->CNT=LOGIC_SSI_DMA_TIMER_COMPARE+1U;
  LogicSsiDma_CaptureEntry();assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_ENTRY_NOT_READY&&
                                    logic_ssi_dma_report.ready_at_entry==0U);
  end_session();
  for(uint32_t invalid=LOGIC_SSI_DMA_START_LIMIT_HCLK+1U;
      invalid<LOGIC_SSI_DMA_TIMER_COMPARE;invalid+=1000U)
  {
    fixture(true);start_session();TIM2->CNT=invalid;
    assert(!LogicSsiDma_Launch()&&logic_ssi_dma_report.starts==0U);
    TIM2->CR1=0U;assert(LogicSsiDma_End());
  }
}
static void test_token_is_authoritative(void)
{
  fixture(true);assert(LogicSsiDma_Begin());
  launch_token=0U;
  logic_ssi_dma_report.state=LOGIC_SSI_DMA_ARMED;
  logic_ssi_dma_report.fault=LOGIC_SSI_DMA_FAULT_NONE;
  logic_ssi_dma_report.prepared_permit=1U;
  TIM2->CR1|=TIM_CR1_CEN;
  assert(!LogicSsiDma_Launch());
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_LAUNCH_STATE&&launch_token==0U);
  TIM2->CR1=0U;assert(LogicSsiDma_End());

  fixture(true);assert(LogicSsiDma_Begin());
  LogicSsiDma_Abort();
  logic_ssi_dma_report.state=LOGIC_SSI_DMA_ARMED;
  logic_ssi_dma_report.fault=LOGIC_SSI_DMA_FAULT_NONE;
  logic_ssi_dma_report.prepared_permit=1U;
  TIM2->CR1|=TIM_CR1_CEN;
  assert(!LogicSsiDma_Launch());
  assert(logic_ssi_dma_report.fault==LOGIC_SSI_DMA_FAULT_LAUNCH_STATE&&launch_token==0U);
  TIM2->CR1=0U;(void)LogicSsiDma_End();
}

int main(void)
{
  /* Real runner order: claim SPI/DMA first; ADC owner configures TIM2 later. */
  fixture(true);TIM2->ARR=65535U;TIM2->CR2=TIM2->DIER=0U;
  assert(LogicSsiDma_Begin());assert(LogicSsiDma_End());
  test_normal_frame_and_restore();test_launch_and_sequence_faults();
  test_entry_not_ready_never_waits();test_duplicate_capture_refuses_frame();
  test_pending_capture_cannot_be_overrun();
  test_collect_abort_races();test_first_fault_is_atomic();
  test_entry_and_collect_faults();
  test_resource_refusal();test_end_busy_and_restore_failure();test_fault_drain_refusals();
  test_late_after_select_and_first_fault();test_token_is_authoritative();
  test_cc1_advance_window_and_epochs();
  puts("PASS: SSI DMA overlap lifecycle, entry readiness, resource conflicts and restore");
  return 0;
}
