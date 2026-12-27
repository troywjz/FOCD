#include "mini_spi.h"

MiniSpiResult Drv8316_Decode(const uint16_t words[3], Drv8316Status *out)
{
  if (!out) return MINI_SPI_INVALID;
  *out = (Drv8316Status){0};
  if (!words) return MINI_SPI_INVALID;

  /* A stuck line can return a perfectly repeatable but meaningless snapshot. */
  if ((words[0] | words[1] | words[2]) == 0U ||
      (words[0] & words[1] & words[2]) == UINT16_MAX)
  {
    return MINI_SPI_AMBIGUOUS;
  }
  /* SLVSH07 tables 8-9/10: parity is on SDI only. Preserve raw SDO status. */
  for (unsigned i = 0; i < 3U; ++i)
  {
    out->sdo_status[i] = (uint8_t)(words[i] >> 8);
  }
  out->ic_status = (uint8_t)words[0];
  out->stat1 = (uint8_t)words[1];
  out->stat2 = (uint8_t)words[2];

  /* IC_STATUS.NPOR (bit 3) is active low. Flag any other set bit for review. */
  if (out->ic_status != 0x08U || out->stat1 || out->stat2)
  {
    return MINI_SPI_DRV_ALERT;
  }
  return MINI_SPI_OK;
}

/* MT6701 §7.8.2: D13..D0, Mg3..Mg0, MSB first. Seed and final XOR = 0. */
static uint8_t crc6(uint32_t payload)
{
  /* Each entry is (index << 6) mod 0x43. Host tests exhaust all 18-bit inputs. */
  static const uint8_t rem[64] = {
    0, 3, 6, 5, 12, 15, 10, 9, 24, 27, 30, 29, 20, 23, 18, 17,
    48, 51, 54, 53, 60, 63, 58, 57, 40, 43, 46, 45, 36, 39, 34, 33,
    35, 32, 37, 38, 47, 44, 41, 42, 59, 56, 61, 62, 55, 52, 49, 50,
    19, 16, 21, 22, 31, 28, 25, 26, 11, 8, 13, 14, 7, 4, 1, 2,
  };
  uint8_t crc = rem[payload >> 12];
  crc = rem[crc ^ ((payload >> 6) & 63U)];
  return rem[crc ^ (payload & 63U)];
}

MiniSpiResult Mt6701_Decode(const uint8_t bytes[3], Mt6701Sample *out)
{
  if (!out) return MINI_SPI_INVALID;
  *out = (Mt6701Sample){0};
  if (!bytes) return MINI_SPI_INVALID;

  const uint32_t frame = ((uint32_t)bytes[0] << 16) | ((uint32_t)bytes[1] << 8) | bytes[2];
  /* 零角度、正常磁场的全零合法帧和 MISO 恒低无法区分，台架单独上报。 */
  if (frame == 0U || frame == 0xFFFFFFU) return MINI_SPI_AMBIGUOUS;
  if (crc6(frame >> 6) != (frame & 0x3FU)) return MINI_SPI_CRC;
  out->mg = (uint8_t)((frame >> 6) & 0x0FU);
  if (out->mg & 0x0BU) return MINI_SPI_MAGNET; /* Push alone is informational. */
  out->angle = (uint16_t)(frame >> 10);
  return MINI_SPI_OK;
}

MiniSpiResult Mt6701_DecodeContinuous(const uint8_t bytes[3], Mt6701Sample *out,
                                      bool qualified, uint16_t previous_raw,
                                      uint16_t max_delta, bool bus_idle_high)
{
  if (!out) return MINI_SPI_INVALID;
  *out = (Mt6701Sample){0};
  if (!bytes) return MINI_SPI_INVALID;

  const uint32_t frame = ((uint32_t)bytes[0] << 16) |
                         ((uint32_t)bytes[1] << 8) | bytes[2];
  if (frame != 0U)
  {
    /* Preserve the established CRC, field and stuck-high diagnostics. */
    return Mt6701_Decode(bytes, out);
  }

  /* Zero is accepted only as a continuous, near-wrap sample. A valid held
   * zero and a sensor electrically stuck at zero remain indistinguishable. */
  if (!qualified || !bus_idle_high || previous_raw >= 16384U ||
      max_delta == 0U || max_delta > 128U)
  {
    return MINI_SPI_AMBIGUOUS;
  }
  const uint16_t to_zero = previous_raw;
  const uint16_t from_zero = (uint16_t)(16384U - previous_raw);
  if (to_zero > max_delta && from_zero > max_delta)
  {
    return MINI_SPI_AMBIGUOUS;
  }
  out->angle = 0U;
  out->mg = 0U;
  return MINI_SPI_OK;
}
