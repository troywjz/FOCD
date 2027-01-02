#include "mini_spi.h"
#include "motion_export.h"
#include "bench_safety.h"
#if defined(FOCD_SYNC_CHECK) || defined(FOCD_MOTION)
#include "current_sync.h"
#endif
#ifdef FOCD_BOARD_CHECK
#include "board_check.h"
#endif

extern SPI_HandleTypeDef hspi1;

/* One bare-metal main loop owns SPI1. Never mask nFAULT or service IWDG here. */
static enum { IDLE, ACTIVE, LOCKED } bus;
enum {
  CS_BOTH = DRV_CS_Pin | ENC_CS_Pin,
  SPI_TIMEOUT_MS = 2U,
  SPI_PCLK_HZ = 72000000U,
  GUARD_CYCLES = 72U
};

static void guard_time(void)
{
  /* At least 1 us at HCLK <= 72 MHz. For bench use only, not a control ISR. */
  for (unsigned i = 0; i < GUARD_CYCLES; ++i) __NOP();
}

static bool pins_match(uint16_t expected)
{
  return (GPIOA->ODR & CS_BOTH) == expected && (GPIOA->IDR & CS_BOTH) == expected;
}

static bool deselect(void)
{
  HAL_GPIO_WritePin(GPIOA, CS_BOTH, GPIO_PIN_SET);
  guard_time();
  return pins_match(CS_BOTH);
}

static bool idle(void)
{
  return hspi1.State == HAL_SPI_STATE_READY && hspi1.Lock == HAL_UNLOCKED &&
         (SPI1->SR & (SPI_SR_BSY | SPI_SR_RXNE | SPI_SR_OVR | SPI_SR_MODF)) == 0U;
}

static MiniSpiResult acquire(void)
{
  /* No ISR/reentrant calls, and polling timeouts require an active SysTick. */
  if (__get_IPSR() || __get_PRIMASK() || __get_BASEPRI() || __get_FAULTMASK())
    return MINI_SPI_UNSAFE;
  if (bus == LOCKED) return MINI_SPI_LOCKED;
  if (bus == ACTIVE) return MINI_SPI_BUSY;
  if (!BenchSafety_DiagnosticsAllowed(HAL_GetTick())) return MINI_SPI_UNSAFE;
  if (hspi1.Instance != SPI1 || !__HAL_RCC_SPI1_IS_CLK_ENABLED() ||
      HAL_RCC_GetPCLK2Freq() != SPI_PCLK_HZ) return MINI_SPI_CONFIG;
  if (!idle()) return MINI_SPI_BUSY;
  bus = ACTIVE;
  return MINI_SPI_OK;
}

static MiniSpiResult configure_mode(uint16_t cs, bool idle_high)
{
  const bool enc = cs == ENC_CS_Pin;
  if (!deselect()) return MINI_SPI_SELECT;
  /* HAL_SPI_Init disables SPE before changing CPOL/CPHA/DFF. Settle the new
   * idle clock with both slaves deselected, including the U5 output gate. */
  hspi1.Init.CLKPolarity = idle_high ? SPI_POLARITY_HIGH : SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = idle_high ? SPI_PHASE_1EDGE : SPI_PHASE_2EDGE;
  hspi1.Init.DataSize = enc ? SPI_DATASIZE_8BIT : SPI_DATASIZE_16BIT;
  hspi1.Init.BaudRatePrescaler = enc ? SPI_BAUDRATEPRESCALER_8 : SPI_BAUDRATEPRESCALER_16;
  if (HAL_SPI_Init(&hspi1) != HAL_OK) return MINI_SPI_CONFIG;
  __HAL_SPI_ENABLE(&hspi1);
  guard_time();
  const uint32_t expected = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_SPE |
                            (enc ? SPI_BAUDRATEPRESCALER_8 : SPI_BAUDRATEPRESCALER_16) |
                            (idle_high ? SPI_CR1_CPOL : SPI_CR1_CPHA) |
                            (enc ? 0U : SPI_CR1_DFF);
  if (SPI1->CR1 != expected || ((GPIOB->IDR & GPIO_PIN_3) != 0U) != idle_high)
    return MINI_SPI_CONFIG;
  return MINI_SPI_OK;
}

static MiniSpiResult configure(uint16_t cs)
{
  /* On this PCB the MT6701 needs the first rising edge before sampling.
   * Mode 1 produced 16/16 CRC-valid frames, mode 2 produced 0/16. */
  return configure_mode(cs, false);
}

static MiniSpiResult transfer(uint16_t cs, const uint8_t *tx, uint8_t *rx, uint16_t count)
{
  if (!BenchSafety_DiagnosticsAllowed(HAL_GetTick())) return MINI_SPI_UNSAFE;
  if (!idle()) return MINI_SPI_IO;
  if (!pins_match(CS_BOTH)) return MINI_SPI_SELECT;
  HAL_GPIO_WritePin(GPIOA, cs, GPIO_PIN_RESET);
  guard_time();
  if (!pins_match(CS_BOTH ^ cs)) return MINI_SPI_SELECT;

  HAL_StatusTypeDef rc = HAL_SPI_TransmitReceive(&hspi1, tx, rx, count, SPI_TIMEOUT_MS);
  guard_time();
  const bool selected = pins_match(CS_BOTH ^ cs);
  const bool sck_idle = ((GPIOB->IDR & GPIO_PIN_3) != 0U) ==
                        (hspi1.Init.CLKPolarity == SPI_POLARITY_HIGH);
  if (!deselect()) return MINI_SPI_SELECT;
  if (rc == HAL_TIMEOUT) return MINI_SPI_TIMEOUT;
  if (!selected) return MINI_SPI_SELECT;
  if (rc != HAL_OK || !idle() || !sck_idle) return MINI_SPI_IO;
  return BenchSafety_DiagnosticsAllowed(HAL_GetTick()) ? MINI_SPI_OK : MINI_SPI_UNSAFE;
}

static MiniSpiResult finish(MiniSpiResult rc)
{
  /* Once acquired, even a partially completed frame must release both CS.
   * Avoid reconfiguring a possibly busy peripheral after a failed transfer. */
  if (rc != MINI_SPI_OK)
  {
    if (!deselect()) rc = MINI_SPI_SELECT;
    bus = LOCKED;
  }
  else
  {
    bus = IDLE;
  }
  return rc;
}

#if defined(FOCD_MUSIC_CHECK) || defined(FOCD_MOTION)
static volatile bool streaming;
static volatile MiniSpiResult stream_error;

MiniSpiResult MiniSpi_StreamBegin(void)
{
  MiniSpiResult rc = acquire();
  if (rc != MINI_SPI_OK) return rc;
  rc = configure(ENC_CS_Pin);
  if (rc != MINI_SPI_OK) return finish(rc);
  stream_error = MINI_SPI_OK;
  streaming = true;
  return MINI_SPI_OK;
}

/* Encoder-only 9 MHz (MT6701 minimum period 64 ns), three 8-bit transfers.
 * Driver accesses retain 4.5 MHz. Keep time and polling bounded even
 * if clocks stop. CS high before returning, including a stalled peripheral. */
MOTION_FASTCODE MiniSpiResult MiniSpi_StreamRead(uint8_t rx[3])
{
  if (!streaming || bus != ACTIVE || !rx) return MINI_SPI_UNSAFE;
  if (stream_error != MINI_SPI_OK) return stream_error;
  const uint32_t mask=SPI_CR1_DFF|SPI_CR1_CPOL|SPI_CR1_CPHA|SPI_CR1_SPE|SPI_CR1_LSBFIRST|SPI_CR1_BR;
  const uint32_t expected=SPI_CR1_CPHA|SPI_CR1_SPE|SPI_BAUDRATEPRESCALER_8;
  if (!pins_match(CS_BOTH) || !idle() || (SPI1->CR1&mask)!=expected)
    return stream_error = MINI_SPI_CONFIG;
#ifdef FOCD_MOTION
  /* Both slaves have been deselected since the preceding 50 us frame.
   * R4 pulls the shared MISO high; a low bus cannot qualify a zero angle. */
  if(!(GPIOB->IDR&GPIO_PIN_4))return stream_error=MINI_SPI_IO;
#endif
  GPIOA->BRR = ENC_CS_Pin;
  __DSB();
  if (!pins_match(DRV_CS_Pin)) stream_error = MINI_SPI_SELECT;
  unsigned budget = 160;
#if defined(FOCD_MOTION_RECITAL) || defined(FOCD_MOTION_SERVO)
  /* Pipeline the three bytes at the same 9 MHz. Never queue the third
   * until the first has been drained. All waits share the same bound. */
  if(stream_error==MINI_SPI_OK) {
    if(!(SPI1->SR&SPI_SR_TXE))stream_error=MINI_SPI_IO;
    else SPI1->DR=0xffU;
  }
#ifdef FOCD_SERVO_PAIRED_ADC
#pragma GCC unroll 3
#endif
  for(unsigned j=0;j<3 && stream_error==MINI_SPI_OK;j++)
  {
    if(j<2) {
      while(!(SPI1->SR&SPI_SR_TXE) && --budget){}
      if(!budget){stream_error=MINI_SPI_TIMEOUT;break;}
      SPI1->DR=0xffU;
    }
    while(!(SPI1->SR&SPI_SR_RXNE) && --budget){}
    if(!budget){stream_error=MINI_SPI_TIMEOUT;break;}
    rx[j]=(uint8_t)SPI1->DR;
  }
#else
  for (unsigned j = 0; j < 3 && stream_error == MINI_SPI_OK; ++j)
  {
    if (!(SPI1->SR & SPI_SR_TXE)) { stream_error = MINI_SPI_IO; break; }
    SPI1->DR = 0xffU;
    while (!(SPI1->SR & SPI_SR_RXNE) && --budget) {}
    if (!budget) { stream_error = MINI_SPI_TIMEOUT; break; }
    rx[j] = (uint8_t)SPI1->DR;
  }
#endif
  if (stream_error == MINI_SPI_OK)
  {
    while ((SPI1->SR & SPI_SR_BSY) && --budget) {}
    if (!budget) stream_error = MINI_SPI_TIMEOUT;
    else if (!idle() || !pins_match(DRV_CS_Pin)) stream_error = MINI_SPI_IO;
  }
  GPIOA->BSRR = ENC_CS_Pin;
  __DSB();
  if (!pins_match(CS_BOTH)) stream_error = MINI_SPI_SELECT;
  return stream_error;
}

MiniSpiResult MiniSpi_StreamEnd(void)
{
  if (!streaming || bus != ACTIVE) return MINI_SPI_UNSAFE;
  streaming = false;
  MiniSpiResult rc = stream_error;
  if (rc == MINI_SPI_OK && !idle()) rc = MINI_SPI_BUSY;
  if (rc == MINI_SPI_OK) rc = configure(DRV_CS_Pin);
  return finish(rc);
}
#endif

#if defined(FOCD_SYNC_CHECK) || defined(FOCD_MOTION)
/* DRV traffic occurs with DRVOFF high, before/after the isolated window. */
static MiniSpiResult drv_word(uint16_t cmd, uint32_t *response)
{
  uint16_t rx = 0;
  MiniSpiResult rc = transfer(DRV_CS_Pin, (const uint8_t *)&cmd, (uint8_t *)&rx, 1U);
  if (rc == MINI_SPI_OK && response) *response = rx;
  return rc;
}

static MiniSpiResult read_registers(uint32_t regs[9])
{
  static const uint16_t reads[] = {0x8100,0x8200,0x8400,0x8700,0x8800,0x8B00,0x8D00,0x8E00,0x9000};
  for (unsigned i = 0; i < 9; ++i)
  {
    MiniSpiResult rc = drv_word(reads[i], &regs[i]);
    if (rc != MINI_SPI_OK) return rc;
  }
  return MINI_SPI_OK;
}

static bool expected_regs(const uint32_t r[9], bool initialized, uint8_t gain_code)
{
  uint8_t status = (uint8_t)r[0];
  if (status != 0x09U && status != 0x08U &&
      (initialized || status != 0x01U)) return false;
  for (unsigned i = 0; i < 9; ++i)
    if ((r[i] >> 8) != status) return false;
  if ((uint8_t)r[1] || (uint8_t)r[2] || (uint8_t)r[5] != 0x46U ||
      (uint8_t)r[6] != 0x10U || (uint8_t)r[8]) return false;
  if ((uint8_t)r[3] != 6U && (initialized || (uint8_t)r[3] != 0U)) return false;
  if (initialized) return (uint8_t)r[4] == 0x64U && (uint8_t)r[7] == gain_code;
  if ((uint8_t)r[4] == 0x64U) return (uint8_t)r[7] <= 3U;
  return (uint8_t)r[4] == 0x60U && !(uint8_t)r[7];
}

MiniSpiResult MiniSpi_SyncRead(uint32_t snapshot[9])
{
  MiniSpiResult rc = acquire();
  if (rc != MINI_SPI_OK) return rc;
  rc = configure(DRV_CS_Pin);
  if (rc == MINI_SPI_OK) rc = read_registers(snapshot);
  return finish(rc);
}

MiniSpiResult MiniSpi_SyncDriver(uint32_t before[9], uint32_t after[9], uint16_t gain_mv_a)
{
  if (!before || !after) return MINI_SPI_INVALID;
  uint8_t gain_code;
  uint16_t gain_word;
  switch (gain_mv_a)
  {
    case 150U: gain_code=0U; gain_word=0x0F00U; break;
    case 300U: gain_code=1U; gain_word=0x0E01U; break;
    case 600U: gain_code=2U; gain_word=0x0E02U; break;
    case 1200U: gain_code=3U; gain_word=0x0F03U; break;
    default: return MINI_SPI_INVALID;
  }
  MiniSpiResult rc = MiniSpi_SyncRead(before);
  if (rc != MINI_SPI_OK) return rc;
  if (!expected_regs(before, false, gain_code) ||
      (GPIOA->IDR & (PWM_UH_Pin | PWM_VH_Pin | PWM_WH_Pin))) return MINI_SPI_UNSAFE;
  if (expected_regs(before, true, gain_code))
  {
    /* Warm MCU reset: do not repeat changes or clear new faults. */
    rc = MiniSpi_SyncRead(after);
    if (rc != MINI_SPI_OK) return rc;
    return expected_regs(after, true, gain_code) ? MINI_SPI_OK : MINI_SPI_CONFIG;
  }
  rc = acquire();
  if (rc != MINI_SPI_OK) return rc;
  uint32_t readback = 0;
  rc = drv_word(0x0603U, NULL);
  if (rc == MINI_SPI_OK) rc = drv_word(0x8700U, &readback);
  if (rc == MINI_SPI_OK && (uint8_t)readback != 3U) rc = MINI_SPI_CONFIG;
  /* CTRL5 gain and CTRL2=64 (3x, preserving SDO/slew).
   * Only pulse CLR_FLT for the isolated cold NPOR signature. */
  if (rc == MINI_SPI_OK) rc = drv_word(gain_word, NULL);
  if (rc == MINI_SPI_OK) rc = drv_word((uint8_t)before[0] == 1U ? 0x0965U : 0x0864U, NULL);
  MiniSpiResult lock_rc = drv_word(0x0606U, NULL);
  if (lock_rc != MINI_SPI_OK) return finish(lock_rc);
  if (rc != MINI_SPI_OK) return finish(rc);
  HAL_Delay(1);
  rc = read_registers(after);
  if (rc == MINI_SPI_OK && !expected_regs(after, true, gain_code)) rc = MINI_SPI_CONFIG;
  return finish(rc);
}
#endif

MiniSpiResult MiniSpi_ReadDriver(Drv8316Status *out)
{
  if (!out) return MINI_SPI_INVALID;
  *out = (Drv8316Status){0};
  MiniSpiResult rc = acquire();
  if (rc != MINI_SPI_OK) return rc;
  /* SLVSH07: B15=read, B14:9=address, B8=even parity, low byte zero.
   * Only IC_STATUS, STAT1, STAT2. HAL Size counts 16-bit words in this mode. */
  static const uint16_t requests[3] = {0x8100U, 0x8200U, 0x8400U};
  uint16_t rx[3] = {0};
  rc = configure(DRV_CS_Pin);
  for (unsigned i = 0; i < 3U && rc == MINI_SPI_OK; ++i)
  {
    rc = transfer(DRV_CS_Pin, (const uint8_t *)&requests[i], (uint8_t *)&rx[i], 1U);
  }
  rc = finish(rc);
#ifdef FOCD_BOARD_CHECK
  if (rc == MINI_SPI_OK)
    for (unsigned i = 0; i < 3; ++i) board_check.drv_rx[i] = rx[i];
#endif
  return rc == MINI_SPI_OK ? Drv8316_Decode(rx, out) : rc;
}

#ifdef FOCD_MOTION_SERVO
/* Foreground can be preempted between bytes. Do not pipeline the next
 * byte ahead of RXNE as in the high-priority ADC handler. */
MiniSpiResult MiniSpi_InhibitedRead(volatile uint32_t frames[16],bool slow)
{
  MiniSpiResult rc=acquire();
  if(rc!=MINI_SPI_OK)return rc;
  rc=configure(ENC_CS_Pin);
  if(rc==MINI_SPI_OK && slow){
    hspi1.Init.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_16;
    if(HAL_SPI_Init(&hspi1)!=HAL_OK)rc=MINI_SPI_CONFIG;
    else {
      __HAL_SPI_ENABLE(&hspi1);
      guard_time();
      if((SPI1->CR1&SPI_CR1_BR)!=SPI_BAUDRATEPRESCALER_16)rc=MINI_SPI_CONFIG;
    }
  }
  const uint8_t tx[3]={255,255,255};
  for(unsigned i=0;i<16 && rc==MINI_SPI_OK;i++){
    uint8_t rx[3];
    if(!(GPIOB->IDR&GPIO_PIN_4)){rc=MINI_SPI_IO;break;}
    rc=transfer(ENC_CS_Pin,tx,rx,3);
    if(rc==MINI_SPI_OK)frames[i]=((uint32_t)rx[0]<<16)|((uint32_t)rx[1]<<8)|rx[2];
  }
  if(rc==MINI_SPI_OK)rc=configure(DRV_CS_Pin);
  return finish(rc);
}
#endif

MiniSpiResult MiniSpi_ReadEncoder(Mt6701Sample *out)
{
  if (!out) return MINI_SPI_INVALID;
  *out = (Mt6701Sample){0};
  MiniSpiResult rc = acquire();
  if (rc != MINI_SPI_OK) return rc;
  static const uint8_t dummy[3] = {0xFFU, 0xFFU, 0xFFU};
  uint8_t rx[3] = {0};
  rc = configure(ENC_CS_Pin);
  if (rc == MINI_SPI_OK) rc = transfer(ENC_CS_Pin, dummy, rx, 3U);
  if (rc == MINI_SPI_OK) rc = configure(DRV_CS_Pin);
  rc = finish(rc);
#ifdef FOCD_BOARD_CHECK
  if (rc == MINI_SPI_OK)
    board_check.enc_raw = ((uint32_t)rx[0] << 16) | ((uint32_t)rx[1] << 8) | rx[2];
#endif
  return rc == MINI_SPI_OK ? Mt6701_Decode(rx, out) : rc;
}

#ifdef FOCD_POR_CHECK
/* Only available in the inhibited lab image, never a generic write API.
 * SLVSH07 table 8-19: preserve CTRL2 reset settings, pulse only CLR_FLT. */
MiniSpiResult BoardCheck_ClearPor(void)
{
  static const uint16_t check[] = {0x8100U,0x8200U,0x8400U,0x8800U,0x8B00U};
  static const uint16_t expected[] = {0x0101U,0x0100U,0x0100U,0x0160U,0x0146U};
  static const uint16_t lock_read = 0x8700U;
  static const uint16_t open = 0x0603U, lock = 0x0606U;
  static const uint16_t clear = 0x0861U; /* addr 4, W, even parity, 0x60 | 1 */
  uint16_t rx = 0;
  MiniSpiResult rc = acquire();
  if (rc != MINI_SPI_OK) return rc;
  rc = configure(DRV_CS_Pin);
  for (unsigned i = 0; i < sizeof check / sizeof check[0] && rc == MINI_SPI_OK; ++i)
  {
    rc = transfer(DRV_CS_Pin, (const uint8_t *)&check[i], (uint8_t *)&rx, 1);
    if (rc == MINI_SPI_OK && rx != expected[i]) rc = MINI_SPI_UNSAFE;
  }
  if (rc != MINI_SPI_OK) return finish(rc);
  rc = transfer(DRV_CS_Pin, (const uint8_t *)&lock_read, (uint8_t *)&rx, 1);
  board_check.lock_before = rx;
  if (rc != MINI_SPI_OK) return finish(rc);
  if ((rx != 0x0100U && rx != 0x0106U) ||
      (GPIOA->IDR & (DRV_FAULT_Pin | PWM_UH_Pin | PWM_VH_Pin | PWM_WH_Pin)))
    return finish(MINI_SPI_UNSAFE);
  /* TI table 8-18: bracket CTRL2 W1C with REG_LOCK writes. Only attempt
   * re-lock if the serial port is idle and the electrical inhibit still holds. */
  rc = transfer(DRV_CS_Pin, (const uint8_t *)&open, (uint8_t *)&rx, 1);
  if (rc == MINI_SPI_OK)
    rc = transfer(DRV_CS_Pin, (const uint8_t *)&lock_read, (uint8_t *)&rx, 1);
  board_check.lock_open = rx;
  if (rc == MINI_SPI_OK)
  {
    if (rx != 0x0103U || (GPIOA->IDR & (DRV_FAULT_Pin | PWM_UH_Pin | PWM_VH_Pin | PWM_WH_Pin)))
      rc = MINI_SPI_UNSAFE;
    else
    {
      rc = transfer(DRV_CS_Pin, (const uint8_t *)&clear, (uint8_t *)&rx, 1);
      board_check.clear_reply = rx;
    }
  }
  MiniSpiResult lock_rc = transfer(DRV_CS_Pin, (const uint8_t *)&lock, (uint8_t *)&rx, 1);
  if (lock_rc == MINI_SPI_OK)
    lock_rc = transfer(DRV_CS_Pin, (const uint8_t *)&lock_read, (uint8_t *)&rx, 1);
  if (lock_rc != MINI_SPI_OK) return finish(lock_rc);
  board_check.lock_final = rx;
  if ((rx & 0xFFU) != 6U) return finish(MINI_SPI_CONFIG);
  return finish(rc);
}

#endif

#ifdef FOCD_BOARD_CHECK
/* Read-only register snapshot and paired 24-bit edge tests with U5 selected. */
void BoardCheck_CompareSpi(void)
{
  static const uint16_t reads[] = {0x8700,0x8800,0x8B00,0x8D00,0x8E00,0x9000};
  static const uint8_t dummy[3] = {0xFF,0xFF,0xFF};
  MiniSpiResult rc = acquire();
  if (rc != MINI_SPI_OK)
  {
    board_check.compare_rc = rc;
    return;
  }
  rc = configure(DRV_CS_Pin);
  for (unsigned i = 0; i < 6 && rc == MINI_SPI_OK; ++i)
  {
    uint16_t rx = 0;
    rc = transfer(DRV_CS_Pin, (const uint8_t *)&reads[i], (uint8_t *)&rx, 1);
    if (rc == MINI_SPI_OK) board_check.ctrl[i] = rx;
  }
  for (unsigned mode = 0; mode < 2 && rc == MINI_SPI_OK; ++mode)
  {
    rc = configure_mode(ENC_CS_Pin, mode == 0);
    for (unsigned i = 0; i < BOARD_SAMPLES && rc == MINI_SPI_OK; ++i)
    {
      uint8_t rx[3];
      rc = transfer(ENC_CS_Pin, dummy, rx, 3);
      if (rc == MINI_SPI_OK)
      {
        Mt6701Sample sample;
        uint32_t result = Mt6701_Decode(rx, &sample);
        board_check.frames[mode][i] = (result << 24) | ((uint32_t)rx[0] << 16) |
                                      ((uint32_t)rx[1] << 8) | rx[2];
      }
    }
  }
  if (rc == MINI_SPI_OK) rc = configure(DRV_CS_Pin);
  board_check.compare_rc = finish(rc);
}
#endif
