#include "main.h"
#include "logic_ssi_timing.h"
#include "motion_export.h"
#ifdef FOCD_CPU_BENCH_SSI_DMA
#include "logic_ssi_dma.h"
#endif

#ifndef LOGIC_SSI_CYCLES
#define LOGIC_SSI_CYCLES() (DWT->CYCCNT)
#endif

extern SPI_HandleTypeDef hspi1;
MOTION_SWDEXPORT volatile LogicSsiTimingReport logic_ssi_timing_report = {
  .state=LOGIC_SSI_IDLE
};

static SPI_InitTypeDef saved_init;
static uint32_t saved_cr1, saved_cr2;
static volatile uint32_t active_stage;
static volatile bool stream_open;
static bool snapshot_valid;
#ifdef FOCD_CPU_BENCH_SSI_DMA
static bool dma_claim_attempted;
MOTION_SWDEXPORT volatile LogicSsiCompareReport logic_ssi_compare_report;
#endif

static void capture_final_registers(void)
{
  logic_ssi_timing_report.final_cr1 = SPI1->CR1;
  logic_ssi_timing_report.final_cr2 = SPI1->CR2;
}

bool LogicSsiTiming_Start(uint32_t stage)
{
  if (stage >= LOGIC_SSI_STAGE_COUNT || stream_open ||
      logic_ssi_timing_report.state == LOGIC_SSI_STREAMING ||
      logic_ssi_timing_report.state == LOGIC_SSI_FAULT)
    return false;

  active_stage = stage;
  logic_ssi_timing_report.stage = stage;
  logic_ssi_timing_report.begin_rc = MINI_SPI_UNSAFE;
  logic_ssi_timing_report.read_rc = MINI_SPI_UNSAFE;
  logic_ssi_timing_report.end_rc = MINI_SPI_UNSAFE;
  logic_ssi_timing_report.restore_rc = LOGIC_SSI_RESTORE_NOT_RUN;
#ifdef FOCD_CPU_BENCH_SSI_DMA
  logic_ssi_timing_report.transport_mode=1U;
  dma_claim_attempted=false;
#else
  logic_ssi_timing_report.transport_mode=0U;
#endif
  logic_ssi_timing_report.row[stage] = (LogicSsiTimingRow){
    .classified=(stage == 0U)
  };
  saved_init = hspi1.Init;
  saved_cr1 = SPI1->CR1;
  saved_cr2 = SPI1->CR2;
  snapshot_valid = true;
  logic_ssi_timing_report.original_cr1 = saved_cr1;
  logic_ssi_timing_report.original_cr2 = saved_cr2;
  capture_final_registers();

  const MiniSpiResult rc = MiniSpi_StreamBegin();
  logic_ssi_timing_report.begin_rc = (uint32_t)rc;
  if (rc != MINI_SPI_OK)
  {
    logic_ssi_timing_report.state = LOGIC_SSI_FAULT;
    capture_final_registers();
    snapshot_valid = false;
    return false;
  }
  stream_open = true;
  logic_ssi_timing_report.state = LOGIC_SSI_STREAMING;
#ifdef FOCD_CPU_BENCH_SSI_DMA
  if(stage==0U)
  {
    uint8_t polled[3]={0};Mt6701Sample sample;
    logic_ssi_compare_report=(LogicSsiCompareReport){.magic=0x31504353U,.version=1U};
    const MiniSpiResult poll_rc=MiniSpi_StreamRead(polled);
    logic_ssi_compare_report.polled_rc=(uint32_t)poll_rc;
    logic_ssi_compare_report.polled_raw=((uint32_t)polled[0]<<16)|((uint32_t)polled[1]<<8)|polled[2];
    logic_ssi_compare_report.polled_decode=(uint32_t)Mt6701_Decode(polled,&sample);
    if(poll_rc!=MINI_SPI_OK)
    {
      logic_ssi_timing_report.begin_rc=(uint32_t)poll_rc;
      logic_ssi_timing_report.state=LOGIC_SSI_FAULT;
      return false; /* No DMA claim and no second transaction. */
    }
  }
  dma_claim_attempted=true;
  if(!LogicSsiDma_Begin())
  {
    logic_ssi_timing_report.begin_rc=MINI_SPI_UNSAFE;
    logic_ssi_timing_report.state=LOGIC_SSI_FAULT;
    return false; /* Main caller must Finish the opened SPI stream. */
  }
#endif
  return true;
}

#ifdef FOCD_CPU_BENCH_SSI_DMA
bool LogicSsiTiming_Launch(void)
{
  if(LogicSsiDma_Launch())return true;
  logic_ssi_timing_report.read_rc=MINI_SPI_IO;
  logic_ssi_timing_report.state=LOGIC_SSI_FAULT;
  return false;
}
bool LogicSsiTiming_CaptureEntry(void)
{
  LogicSsiDma_CaptureEntry();
  if(!logic_ssi_dma_report.fault)return true;
  logic_ssi_timing_report.read_rc=MINI_SPI_IO;
  logic_ssi_timing_report.state=LOGIC_SSI_FAULT;
  return false;
}
void LogicSsiTiming_Abort(void) { LogicSsiDma_Abort(); }
#endif

bool LogicSsiTiming_Frame(void)
{
  if (!stream_open || logic_ssi_timing_report.state != LOGIC_SSI_STREAMING)
    return false;

  uint8_t bytes[3] = {0U,0U,0U};
#ifdef FOCD_CPU_BENCH_SSI_DMA
  const MiniSpiResult rc=LogicSsiDma_Collect(bytes) ? MINI_SPI_OK : MINI_SPI_IO;
#else
  const uint32_t before = LOGIC_SSI_CYCLES();
  const MiniSpiResult rc = MiniSpi_StreamRead(bytes);
  const uint32_t elapsed = LOGIC_SSI_CYCLES() - before;
#endif
  volatile LogicSsiTimingRow *row = &logic_ssi_timing_report.row[active_stage];
  logic_ssi_timing_report.read_rc = (uint32_t)rc;
#ifndef FOCD_CPU_BENCH_SSI_DMA
  if (elapsed > row->max_wire_cycles) row->max_wire_cycles = elapsed;
#endif
  if (rc != MINI_SPI_OK)
  {
    logic_ssi_timing_report.state = LOGIC_SSI_FAULT;
    capture_final_registers();
    return false;
  }

  const uint32_t raw = ((uint32_t)bytes[0] << 16U) |
                       ((uint32_t)bytes[1] << 8U) | bytes[2];
  row->frames++;
  row->last_raw = raw;
  row->last_angle = (raw >> 10U) & 0x3fffU;
  row->last_mg = (raw >> 6U) & 0x0fU;
  if (active_stage == 0U)
  {
    Mt6701Sample sample;
    const MiniSpiResult decoded = Mt6701_Decode(bytes, &sample);
#ifdef FOCD_CPU_BENCH_SSI_DMA
    if(row->frames==1U)
    {
      logic_ssi_compare_report.first_dma_raw=raw;
      logic_ssi_compare_report.first_dma_decode=(uint32_t)decoded;
      if(logic_ssi_compare_report.polled_decode==MINI_SPI_OK && decoded==MINI_SPI_OK)
      {
        int32_t d=(int32_t)(raw>>10)-(int32_t)(logic_ssi_compare_report.polled_raw>>10);
        if(d>8192)d-=16384;else if(d< -8192)d+=16384;
        logic_ssi_compare_report.delta_count=(uint32_t)d;
        logic_ssi_compare_report.compared=1U;
      }
      else logic_ssi_compare_report.compared=2U; /* Quality not qualified for delta. */
    }
#endif
    if (decoded == MINI_SPI_OK) row->valid++;
    else if (decoded == MINI_SPI_CRC) row->crc_bad++;
    else if (decoded == MINI_SPI_MAGNET) row->mag_bad++;
    else row->other++;
  }
  return true;
}

bool LogicSsiTiming_Finish(void)
{
  const bool prior_fault=logic_ssi_timing_report.state==LOGIC_SSI_FAULT;
  if (!stream_open)
  {
    capture_final_registers();
    return logic_ssi_timing_report.state == LOGIC_SSI_DONE;
  }

#ifdef FOCD_CPU_BENCH_SSI_DMA
  const bool dma_restored=!dma_claim_attempted || LogicSsiDma_End();
  /* A failed or still-active DMA owner cannot be reconfigured through HAL.
   * Keep the stream snapshot for explicit cleanup or the diagnostic reset. */
  if(dma_claim_attempted && (!dma_restored || (TIM2->CR1&TIM_CR1_CEN) ||
     (SPI1->CR2&(SPI_CR2_RXDMAEN|SPI_CR2_TXDMAEN)) ||
     !(SPI1->SR&SPI_SR_TXE) ||
     (SPI1->SR&(SPI_SR_BSY|SPI_SR_RXNE|SPI_SR_OVR|SPI_SR_MODF))))
  {
    logic_ssi_timing_report.restore_rc=LOGIC_SSI_RESTORE_DMA_FAILED;
    logic_ssi_timing_report.state=LOGIC_SSI_FAULT;
    capture_final_registers();
    return false;
  }
#endif
  const MiniSpiResult end_rc = MiniSpi_StreamEnd();
  stream_open = false;
  logic_ssi_timing_report.end_rc = (uint32_t)end_rc;
  capture_final_registers();
  if (end_rc != MINI_SPI_OK)
  {
    logic_ssi_timing_report.restore_rc = LOGIC_SSI_RESTORE_END_FAILED;
    logic_ssi_timing_report.state = LOGIC_SSI_FAULT;
    snapshot_valid = false;
    return false;
  }

  if (!snapshot_valid || hspi1.State != HAL_SPI_STATE_READY ||
      hspi1.Lock != HAL_UNLOCKED || (SPI1->SR & SPI_SR_BSY) != 0U)
  {
    logic_ssi_timing_report.restore_rc = LOGIC_SSI_RESTORE_BUSY;
    logic_ssi_timing_report.state = LOGIC_SSI_FAULT;
    snapshot_valid = false;
    return false;
  }

  hspi1.Init = saved_init;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    logic_ssi_timing_report.restore_rc = LOGIC_SSI_RESTORE_HAL;
    logic_ssi_timing_report.state = LOGIC_SSI_FAULT;
    capture_final_registers();
    snapshot_valid = false;
    return false;
  }
  SPI1->CR2 = saved_cr2;
  if (saved_cr1 & SPI_CR1_SPE) __HAL_SPI_ENABLE(&hspi1);
  else __HAL_SPI_DISABLE(&hspi1);
  capture_final_registers();
  snapshot_valid = false;
  if (logic_ssi_timing_report.final_cr1 != saved_cr1 ||
      logic_ssi_timing_report.final_cr2 != saved_cr2)
  {
    logic_ssi_timing_report.restore_rc = LOGIC_SSI_RESTORE_MISMATCH;
    logic_ssi_timing_report.state = LOGIC_SSI_FAULT;
    return false;
  }
  logic_ssi_timing_report.restore_rc = LOGIC_SSI_RESTORE_OK;
  /* Successful cleanup preserves an earlier transfer fault. */
  logic_ssi_timing_report.state = prior_fault ? LOGIC_SSI_FAULT : LOGIC_SSI_DONE;
  return !prior_fault;
}
