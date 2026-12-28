#undef NDEBUG
#include "main.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "logic_ssi_timing.h"

static SPI_TypeDef spi_regs;
static DWT_Type dwt_regs;
#ifdef FOCD_CPU_BENCH_SSI_DMA
static TIM_TypeDef timer_regs;
#undef TIM2
#define TIM2 (&timer_regs)
#endif
#undef SPI1
#undef DWT
#define SPI1 (&spi_regs)
#define DWT (&dwt_regs)

static MiniSpiResult begin_result, read_result, end_result;
static bool hal_init_fails;
static uint8_t next_bytes[3];
static uint32_t wire_cycles, begin_calls, end_calls, hal_calls, expected_cr1;
SPI_HandleTypeDef hspi1;

static HAL_StatusTypeDef fake_hal_spi_init(SPI_HandleTypeDef *handle)
{
  assert(handle==&hspi1);
  ++hal_calls;
  if(hal_init_fails)return HAL_ERROR;
  SPI1->CR1=expected_cr1&~SPI_CR1_SPE;
  return HAL_OK;
}
#undef HAL_SPI_Init
#define HAL_SPI_Init(handle) fake_hal_spi_init(handle)
#undef __HAL_SPI_ENABLE
#define __HAL_SPI_ENABLE(handle) do { (void)(handle); SET_BIT(SPI1->CR1,SPI_CR1_SPE); } while(0)
#undef __HAL_SPI_DISABLE
#define __HAL_SPI_DISABLE(handle) do { (void)(handle); CLEAR_BIT(SPI1->CR1,SPI_CR1_SPE); } while(0)
#define LOGIC_SSI_CYCLES() (DWT->CYCCNT)

MiniSpiResult MiniSpi_StreamBegin(void)
{
  ++begin_calls;
  if(begin_result==MINI_SPI_OK)
    SPI1->CR1=SPI_CR1_CPHA|SPI_CR1_SPE|SPI_BAUDRATEPRESCALER_8;
  return begin_result;
}
MiniSpiResult MiniSpi_StreamRead(uint8_t rx[3])
{
  DWT->CYCCNT+=wire_cycles;
  if(read_result==MINI_SPI_OK)memcpy(rx,next_bytes,sizeof next_bytes);
  return read_result;
}
MiniSpiResult MiniSpi_StreamEnd(void)
{
  ++end_calls;
  if(end_result==MINI_SPI_OK)
    SPI1->CR1=SPI_CR1_CPHA|SPI_CR1_SPE|SPI_CR1_DFF|SPI_BAUDRATEPRESCALER_16;
  return end_result;
}

#ifdef FOCD_CPU_BENCH_SSI_DMA
#include "logic_ssi_dma.h"
volatile LogicSsiDmaReport logic_ssi_dma_report;
static bool dma_begin_ok,dma_end_ok,dma_capture_ok,dma_launch_ok;
static unsigned dma_begin_calls,dma_end_calls,dma_abort_calls;
bool LogicSsiDma_Begin(void)
{
  ++dma_begin_calls;
  if(!dma_begin_ok)logic_ssi_dma_report.fault=LOGIC_SSI_DMA_FAULT_BEGIN_RESOURCE;
  return dma_begin_ok;
}
bool LogicSsiDma_Launch(void)
{
  if(!dma_launch_ok)logic_ssi_dma_report.fault=LOGIC_SSI_DMA_FAULT_LAUNCH_LATE;
  return dma_launch_ok;
}
void LogicSsiDma_CaptureEntry(void)
{
  if(!dma_capture_ok)logic_ssi_dma_report.fault=LOGIC_SSI_DMA_FAULT_ENTRY_NOT_READY;
}
bool LogicSsiDma_Collect(uint8_t rx[3])
{
  if(MiniSpi_StreamRead(rx)==MINI_SPI_OK)return true;
  logic_ssi_dma_report.fault=LOGIC_SSI_DMA_FAULT_COLLECT_DMA;return false;
}
void LogicSsiDma_Abort(void) { ++dma_abort_calls; }
bool LogicSsiDma_End(void) { ++dma_end_calls;return dma_end_ok; }
#endif

#include "../../Core/Src/logic_ssi_timing.c"

static uint8_t crc6(uint32_t payload)
{
  uint8_t crc=0U;
  for(int bit=17;bit>=0;--bit)
  {
    const unsigned feedback=((crc>>5)^(payload>>(unsigned)bit))&1U;
    crc=(uint8_t)((crc<<1)&63U);
    if(feedback)crc^=3U;
  }
  return crc;
}
static void sensor_frame(uint16_t angle,uint8_t mg,uint8_t out[3])
{
  const uint32_t payload=((uint32_t)angle<<4)|(mg&15U);
  const uint32_t raw=(payload<<6)|crc6(payload);
  out[0]=(uint8_t)(raw>>16);out[1]=(uint8_t)(raw>>8);out[2]=(uint8_t)raw;
}
static void reset_fixture(void)
{
  memset((void *)&logic_ssi_timing_report,0,sizeof logic_ssi_timing_report);
  begin_result=read_result=end_result=MINI_SPI_OK;
  hal_init_fails=false;wire_cycles=120U;begin_calls=end_calls=hal_calls=0U;
  hspi1=(SPI_HandleTypeDef){0};
  hspi1.Instance=SPI1;hspi1.State=HAL_SPI_STATE_READY;hspi1.Lock=HAL_UNLOCKED;
  hspi1.Init=(SPI_InitTypeDef){.Mode=SPI_MODE_MASTER,.Direction=SPI_DIRECTION_2LINES,
    .DataSize=SPI_DATASIZE_8BIT,.CLKPolarity=SPI_POLARITY_LOW,.CLKPhase=SPI_PHASE_1EDGE,
    .NSS=SPI_NSS_SOFT,.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_4,
    .FirstBit=SPI_FIRSTBIT_MSB,.TIMode=SPI_TIMODE_DISABLE,
    .CRCCalculation=SPI_CRCCALCULATION_DISABLE,.CRCPolynomial=7U};
  expected_cr1=SPI_CR1_MSTR|SPI_CR1_SSM|SPI_CR1_SSI|SPI_BAUDRATEPRESCALER_4;
  SPI1->CR1=expected_cr1|SPI_CR1_SPE;
  SPI1->CR2=SPI_CR2_SSOE;
  SPI1->SR=SPI_SR_TXE;DWT->CYCCNT=100U;
#ifdef FOCD_CPU_BENCH_SSI_DMA
  timer_regs=(TIM_TypeDef){0};
  logic_ssi_dma_report=(LogicSsiDmaReport){0};
  dma_begin_ok=dma_end_ok=dma_capture_ok=dma_launch_ok=true;
  dma_begin_calls=dma_end_calls=dma_abort_calls=0;
#endif
}

static void normal_and_classification(void)
{
  reset_fixture();sensor_frame(1234U,4U,next_bytes);
  assert(LogicSsiTiming_Start(0U));
  assert(LogicSsiTiming_Frame());
  assert(logic_ssi_timing_report.row[0].frames==1U);
  assert(logic_ssi_timing_report.row[0].last_angle==1234U);
  assert(logic_ssi_timing_report.row[0].last_mg==4U);
#ifdef FOCD_CPU_BENCH_SSI_DMA
  assert(logic_ssi_timing_report.transport_mode==1U);
  assert(logic_ssi_timing_report.row[0].max_wire_cycles==0U); /* Unmeasured. */
  assert(logic_ssi_compare_report.polled_raw==logic_ssi_compare_report.first_dma_raw);
  assert(logic_ssi_compare_report.compared==1U&&logic_ssi_compare_report.delta_count==0U);
#else
  assert(logic_ssi_timing_report.transport_mode==0U);
  assert(logic_ssi_timing_report.row[0].max_wire_cycles==wire_cycles);
#endif
  next_bytes[2]^=1U;assert(LogicSsiTiming_Frame()); /* CRC error is diagnostic data. */
  sensor_frame(4321U,1U,next_bytes);assert(LogicSsiTiming_Frame());
  memset(next_bytes,0,sizeof next_bytes);assert(LogicSsiTiming_Frame());
  const volatile LogicSsiTimingRow *r=&logic_ssi_timing_report.row[0];
  assert(r->classified&&r->frames==4U&&r->valid==1U&&r->crc_bad==1U&&
         r->mag_bad==1U&&r->other==1U);
  assert(LogicSsiTiming_Finish());
  assert(end_calls==1U&&hal_calls==1U);
  assert(logic_ssi_timing_report.restore_rc==LOGIC_SSI_RESTORE_OK);
  assert(SPI1->CR1==(expected_cr1|SPI_CR1_SPE));
  assert(SPI1->CR2==SPI_CR2_SSOE);

  /* Later stages time the real read but leave CRC classification unrun. */
  assert(LogicSsiTiming_Start(3U));sensor_frame(777U,4U,next_bytes);
  assert(LogicSsiTiming_Frame());
  r=&logic_ssi_timing_report.row[3];
  assert(!r->classified&&r->frames==1U&&r->last_raw!=0U&&
         r->last_angle==777U&&r->last_mg==4U&&r->valid==0U&&
         r->crc_bad==0U&&r->mag_bad==0U&&r->other==0U);
  assert(LogicSsiTiming_Finish());
}
static void start_failure(void)
{
  reset_fixture();begin_result=MINI_SPI_CONFIG;
  assert(!LogicSsiTiming_Start(1U));
  assert(logic_ssi_timing_report.state==LOGIC_SSI_FAULT);
  assert(logic_ssi_timing_report.begin_rc==MINI_SPI_CONFIG&&end_calls==0U&&hal_calls==0U);
  assert(!LogicSsiTiming_Start(2U)&&begin_calls==1U); /* Failed begin is never retried. */
}
static void read_failure(void)
{
  reset_fixture();assert(LogicSsiTiming_Start(2U));read_result=MINI_SPI_TIMEOUT;
  assert(!LogicSsiTiming_Frame());
#ifdef FOCD_CPU_BENCH_SSI_DMA
  const MiniSpiResult expected=MINI_SPI_IO;
#else
  const MiniSpiResult expected=MINI_SPI_TIMEOUT;
#endif
  assert(logic_ssi_timing_report.read_rc==(uint32_t)expected&&
         logic_ssi_timing_report.row[2].frames==0U);
  end_result=MINI_SPI_TIMEOUT;
  assert(!LogicSsiTiming_Finish());
  assert(end_calls==1U&&hal_calls==0U&&
         logic_ssi_timing_report.restore_rc==LOGIC_SSI_RESTORE_END_FAILED);
  reset_fixture();assert(LogicSsiTiming_Start(2U));read_result=MINI_SPI_IO;
  assert(!LogicSsiTiming_Frame());
  /* Even a clean end/restore cannot erase the first failed transfer. */
  assert(!LogicSsiTiming_Finish());
  assert(logic_ssi_timing_report.state==LOGIC_SSI_FAULT&&
         logic_ssi_timing_report.read_rc==MINI_SPI_IO&&
         logic_ssi_timing_report.restore_rc==LOGIC_SSI_RESTORE_OK);
  assert(!LogicSsiTiming_Start(3U)&&begin_calls==1U);
}
static void end_failure(void)
{
  reset_fixture();assert(LogicSsiTiming_Start(4U));
  end_result=MINI_SPI_IO;assert(!LogicSsiTiming_Finish());
  assert(logic_ssi_timing_report.end_rc==MINI_SPI_IO&&hal_calls==0U&&
         logic_ssi_timing_report.restore_rc==LOGIC_SSI_RESTORE_END_FAILED);
}
static void restore_failure(void)
{
  reset_fixture();assert(LogicSsiTiming_Start(5U));
  SPI1->SR|=SPI_SR_BSY;
  assert(!LogicSsiTiming_Finish());
#ifdef FOCD_CPU_BENCH_SSI_DMA
  assert(end_calls==0U&&hal_calls==0U&&logic_ssi_timing_report.restore_rc==LOGIC_SSI_RESTORE_DMA_FAILED);
  SPI1->SR&=~SPI_SR_BSY;assert(!LogicSsiTiming_Finish()); /* Cleanup keeps first fault. */
#else
  assert(hal_calls==0U&&logic_ssi_timing_report.restore_rc==LOGIC_SSI_RESTORE_BUSY);
#endif

  reset_fixture();assert(LogicSsiTiming_Start(6U));
  hal_init_fails=true;assert(!LogicSsiTiming_Finish());
  assert(logic_ssi_timing_report.end_rc==MINI_SPI_OK&&hal_calls==1U);
  assert(logic_ssi_timing_report.restore_rc==LOGIC_SSI_RESTORE_HAL);
}

#ifdef FOCD_CPU_BENCH_SSI_DMA
static void dma_lifecycle(void)
{
  reset_fixture();read_result=MINI_SPI_TIMEOUT;
  assert(!LogicSsiTiming_Start(0U));
  assert(logic_ssi_compare_report.polled_rc==MINI_SPI_TIMEOUT&&dma_begin_calls==0U);
  assert(!LogicSsiTiming_Finish());assert(end_calls==1U&&dma_end_calls==0U);
  reset_fixture();dma_begin_ok=false;
  assert(!LogicSsiTiming_Start(0U));
  assert(begin_calls==1U&&dma_begin_calls==1U);
  assert(!LogicSsiTiming_Finish());
  assert(end_calls==1U&&dma_end_calls==1U&&hal_calls==1U);
  assert(logic_ssi_timing_report.state==LOGIC_SSI_FAULT);

  reset_fixture();assert(LogicSsiTiming_Start(0U));dma_capture_ok=false;
  assert(!LogicSsiTiming_CaptureEntry());
  LogicSsiTiming_Abort();assert(dma_abort_calls==1U);
  assert(!LogicSsiTiming_Finish());
  assert(logic_ssi_timing_report.read_rc==MINI_SPI_IO);
  assert(logic_ssi_timing_report.restore_rc==LOGIC_SSI_RESTORE_OK);

  reset_fixture();assert(LogicSsiTiming_Start(0U));dma_launch_ok=false;
  assert(!LogicSsiTiming_Launch());assert(!LogicSsiTiming_Finish());
  assert(logic_ssi_timing_report.state==LOGIC_SSI_FAULT);

  reset_fixture();assert(LogicSsiTiming_Start(0U));dma_end_ok=false;
  assert(!LogicSsiTiming_Finish());
  assert(end_calls==0U&&hal_calls==0U);
  assert(logic_ssi_timing_report.restore_rc==LOGIC_SSI_RESTORE_DMA_FAILED);
  dma_end_ok=true;assert(!LogicSsiTiming_Finish()); /* Explicit cleanup only. */
  assert(end_calls==1U&&logic_ssi_timing_report.state==LOGIC_SSI_FAULT);

  reset_fixture();assert(LogicSsiTiming_Start(0U));TIM2->CR1=TIM_CR1_CEN;
  assert(!LogicSsiTiming_Finish());assert(end_calls==0U&&hal_calls==0U);
  TIM2->CR1=0U;assert(!LogicSsiTiming_Finish());assert(end_calls==1U);

  reset_fixture();assert(LogicSsiTiming_Start(0U));
  LogicSsiTiming_Abort();assert(LogicSsiTiming_Finish()); /* Normal stop. */
}
#endif

int main(void)
{
  normal_and_classification();start_failure();read_failure();end_failure();restore_failure();
#ifdef FOCD_CPU_BENCH_SSI_DMA
  dma_lifecycle();
#endif
  puts("PASS: isolated SSI timing, stage classification and SPI restore failures");
  return 0;
}
