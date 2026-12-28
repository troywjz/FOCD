#ifndef LOGIC_SSI_DMA_H
#define LOGIC_SSI_DMA_H

#include <stdbool.h>
#include <stdint.h>

enum {
  LOGIC_SSI_DMA_MAGIC = 0x31445353U,
  LOGIC_SSI_DMA_VERSION = 4U,
  LOGIC_SSI_DMA_TIMER_PERIOD_HCLK = 3600U,
  LOGIC_SSI_DMA_TRIGGER_ADVANCE_HCLK = 128U,
  LOGIC_SSI_DMA_TIMER_COMPARE = 3472U,
  LOGIC_SSI_DMA_START_LIMIT_HCLK = 128U
};

typedef enum {
  LOGIC_SSI_DMA_IDLE = 0U,
  LOGIC_SSI_DMA_ARMED = 1U,
  LOGIC_SSI_DMA_ACTIVE = 2U,
  LOGIC_SSI_DMA_ABORTED = 3U,
  LOGIC_SSI_DMA_DONE = 4U,
  LOGIC_SSI_DMA_FAULT = 5U
} LogicSsiDmaState;

typedef enum {
  LOGIC_SSI_DMA_FAULT_NONE = 0U,
  LOGIC_SSI_DMA_FAULT_BEGIN_RESOURCE = 1U,
  LOGIC_SSI_DMA_FAULT_BEGIN_SPI = 2U,
  LOGIC_SSI_DMA_FAULT_LAUNCH_STATE = 3U,
  LOGIC_SSI_DMA_FAULT_LAUNCH_TIMER = 4U,
  LOGIC_SSI_DMA_FAULT_LAUNCH_SPI = 5U,
  LOGIC_SSI_DMA_FAULT_LAUNCH_LATE = 6U,
  LOGIC_SSI_DMA_FAULT_LAUNCH_SELECT = 7U,
  LOGIC_SSI_DMA_FAULT_ENTRY_NOT_READY = 8U,
  LOGIC_SSI_DMA_FAULT_ENTRY_DMA = 9U,
  LOGIC_SSI_DMA_FAULT_ENTRY_SPI = 10U,
  LOGIC_SSI_DMA_FAULT_ENTRY_SELECT = 11U,
  LOGIC_SSI_DMA_FAULT_COLLECT_SEQUENCE = 12U,
  LOGIC_SSI_DMA_FAULT_COLLECT_CONFIG = 13U,
  LOGIC_SSI_DMA_FAULT_COLLECT_DMA = 14U,
  LOGIC_SSI_DMA_FAULT_COLLECT_SPI = 15U,
  LOGIC_SSI_DMA_FAULT_COLLECT_SELECT = 16U,
  LOGIC_SSI_DMA_FAULT_END_BUSY = 17U,
  LOGIC_SSI_DMA_FAULT_RESTORE = 18U
} LogicSsiDmaFault;
typedef enum {
  LOGIC_SSI_DMA_RESTORE_NOT_RUN = 0U,
  LOGIC_SSI_DMA_RESTORE_OK = 1U,
  LOGIC_SSI_DMA_RESTORE_BUSY = 2U,
  LOGIC_SSI_DMA_RESTORE_VERIFY = 3U
} LogicSsiDmaRestoreResult;
typedef enum {
  LOGIC_SSI_DMA_DRAIN_NOT_RUN = 0U,
  LOGIC_SSI_DMA_DRAIN_DONE = 1U,
  LOGIC_SSI_DMA_DRAIN_PENDING = 2U,
  LOGIC_SSI_DMA_DRAIN_UNSAFE = 3U
} LogicSsiDmaDrainResult;

/* Fixed-width SWD report. DMA transfer duration is an observed upper bound,
 * not a wire-time measurement; all saved/restored register words are raw. */
typedef struct {
  uint32_t magic, version, state, fault;
  uint32_t starts, collected, ready_at_entry, late_entries, overrun_errors;
  uint32_t start_latency_max, launch_body_max, collect_body_max;
  uint32_t launch_timer_snapshot, entry_timer_snapshot, transfer_observed_upper_max;
  uint32_t launch_offset_min, launch_offset_max; /* Signed two's-complement HCLK offset. */
  uint32_t dma_isr_snapshot, dma_cndtr_tx_snapshot, dma_cndtr_rx_snapshot;
  uint32_t spi_sr_snapshot, launch_epoch, entry_epoch, expected_sequence;
  uint32_t spi_cr1_before, spi_cr1_after, spi_cr2_before, spi_cr2_after;
  uint32_t dma_ccr2_before, dma_cndtr2_before, dma_cpar2_before, dma_cmar2_before;
  uint32_t dma_ccr3_before, dma_cndtr3_before, dma_cpar3_before, dma_cmar3_before;
  uint32_t dma_ccr2_after, dma_cndtr2_after, dma_cpar2_after, dma_cmar2_after;
  uint32_t dma_ccr3_after, dma_cndtr3_after, dma_cpar3_after, dma_cmar3_after;
  uint32_t dma_clock_before, dma_clock_after, restore_result;
  uint32_t prepared_epoch, prepared_permit;
  uint32_t spi_sr_before_drain, spi_dr_discarded, spi_sr_after_drain;
  uint32_t drain_count, drain_result, spi_sr_verify_after_drain;
} LogicSsiDmaReport;

extern volatile LogicSsiDmaReport logic_ssi_dma_report;

/* Exclusive lease: between Begin and End no other code, SWD writer, or
 * peripheral may change SPI1, DMA1 channels 2/3, or their shared requests. */
/* Main context: after the wrapper opened MiniSpi's encoder stream, claim DMA1 ch2/3. */
bool LogicSsiDma_Begin(void);
/* TIM2 update ISR: caller owns/validates TIM2 update source and interrupt state;
 * Launch consumes the sole prepared token, while the exclusive lease keeps
 * static configuration stable until ADC entry/Collect revalidate it. */
bool LogicSsiDma_Launch(void);
/* ADC IRQ entry: freeze readiness/error/count evidence for this epoch. */
void LogicSsiDma_CaptureEntry(void);
/* ADC body: copy only the same-launch frame captured ready at IRQ entry. */
bool LogicSsiDma_Collect(uint8_t rx[3]);
/* IRQ-safe stop; no wait, retry, or bus reset. Call only from the owning
 * TIM2/ADC path, never from an interrupt that can preempt LogicSsiDma_Launch. */
void LogicSsiDma_Abort(void);
/* Main context only after timer stop and ADC cleanup. Returns restore success;
 * an earlier first-fault remains in report even when cleanup succeeds. */
bool LogicSsiDma_End(void);

#endif
