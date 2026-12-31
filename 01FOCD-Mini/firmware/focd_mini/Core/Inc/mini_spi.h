#ifndef MINI_SPI_H
#define MINI_SPI_H

#include <stdint.h>
#include <stdbool.h>

/* Shared bus decoders and explicit bench/motion transactions. Driver setup
 * and streaming are opt-in build APIs; power-enable decisions stay outside. */
typedef enum {
  MINI_SPI_OK,
  MINI_SPI_INVALID,
  MINI_SPI_BUSY,
  MINI_SPI_UNSAFE,
  MINI_SPI_CONFIG,
  MINI_SPI_SELECT,
  MINI_SPI_TIMEOUT,
  MINI_SPI_IO,
  MINI_SPI_LOCKED,
  MINI_SPI_AMBIGUOUS,
  MINI_SPI_DRV_ALERT,
  MINI_SPI_CRC,
  MINI_SPI_MAGNET
} MiniSpiResult;

typedef struct {
  uint8_t sdo_status[3]; /* Upper bytes in transaction order, no address echo. */
  uint8_t ic_status;
  uint8_t stat1;
  uint8_t stat2;
} Drv8316Status;

typedef struct {
  uint16_t angle; /* 0..16383 counts, use only on MINI_SPI_OK. */
  uint8_t mg;     /* bit 3: lost track, bit 2: push, bits 1:0: field state. */
} Mt6701Sample;

/* Pure decoders. Only complete frame sets may be passed in. */
MiniSpiResult Drv8316_Decode(const uint16_t words[3], Drv8316Status *out);
MiniSpiResult Mt6701_Decode(const uint8_t bytes[3], Mt6701Sample *out);
/* Accept the otherwise ambiguous all-zero frame only after a qualified prior
 * sample, with SSI physically idle-high and circular motion within max_delta. */
MiniSpiResult Mt6701_DecodeContinuous(const uint8_t bytes[3], Mt6701Sample *out,
                                      bool qualified, uint16_t previous_raw,
                                      uint16_t max_delta, bool bus_idle_high);

/* Main loop only, after power and wake-up are stable. Never called at boot.
 * HAL/CS failures lock the bus; no automatic retry. Check return codes first.
 * A DRV alert retains the snapshot. A magnet error retains only Mg.
 */
MiniSpiResult MiniSpi_ReadDriver(Drv8316Status *out);
MiniSpiResult MiniSpi_ReadEncoder(Mt6701Sample *out);
#ifdef FOCD_MOTION_SERVO
/* Inhibited bench diagnostic. Report raw words, never control feedback. */
MiniSpiResult MiniSpi_InhibitedRead(volatile uint32_t frames[16],bool slow);
#endif

#if defined(FOCD_MUSIC_CHECK) || defined(FOCD_MOTION)
/* Exclusive SSI ownership between Begin and End. No HAL tick waits in IRQ. */
MiniSpiResult MiniSpi_StreamBegin(void);
MiniSpiResult MiniSpi_StreamRead(uint8_t rx[3]);
MiniSpiResult MiniSpi_StreamEnd(void);
#endif

#endif
