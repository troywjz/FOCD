#ifndef MINI_SPI_H
#define MINI_SPI_H

#include <stdint.h>

/* M2 bench diagnostics only. No write commands, no drive-enable decisions. */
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

/* Main loop only, after power and wake-up are stable. Never called at boot.
 * HAL/CS failures lock the bus; no automatic retry. Check return codes first.
 * A DRV alert retains the snapshot. A magnet error retains only Mg.
 */
MiniSpiResult MiniSpi_ReadDriver(Drv8316Status *out);
MiniSpiResult MiniSpi_ReadEncoder(Mt6701Sample *out);

#endif
