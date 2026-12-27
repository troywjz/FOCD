#undef NDEBUG
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "mini_spi.h"

/* Independent polynomial long division for the MT6701 18-bit payload. */
static uint32_t frame_for(uint16_t angle, uint8_t mg)
{
  const uint32_t payload = ((uint32_t)angle << 4) | (mg & 15U);
  uint32_t rem = payload << 6;
  for (int i = 17; i >= 0; --i)
    if (rem & (1U << (i + 6))) rem ^= 0x43U << i;
  return (payload << 6) | rem;
}

static MiniSpiResult decode(uint16_t angle, uint8_t mg, Mt6701Sample *sample,
                            bool qualified, uint16_t previous,
                            uint16_t max_delta, bool idle_high)
{
  const uint32_t frame = frame_for(angle, mg);
  const uint8_t bytes[] = {(uint8_t)(frame >> 16), (uint8_t)(frame >> 8),
                           (uint8_t)frame};
  return Mt6701_DecodeContinuous(bytes, sample, qualified, previous,
                                 max_delta, idle_high);
}

static void expect_zero(uint16_t previous)
{
  Mt6701Sample sample = {.angle = 42U, .mg = 15U};
  assert(decode(0U, 0U, &sample, true, previous, 64U, true) == MINI_SPI_OK);
  assert(sample.angle == 0U && sample.mg == 0U);
}

static void rotations(void)
{
  Mt6701Sample sample;
  /* Clockwise: establish history at nonzero angle, then visit and hold zero. */
  assert(decode(64U, 0U, &sample, false, 0U, 64U, true) == MINI_SPI_OK);
  assert(sample.angle == 64U && sample.mg == 0U);
  for (uint16_t angle = 0U; angle < 16384U; angle = (uint16_t)(angle + 64U))
  {
    if (angle == 0U) expect_zero(16320U);
    else assert(decode(angle, 0U, &sample, true,
                       (uint16_t)(angle - 64U), 64U, true) == MINI_SPI_OK);
  }
  /* Repeated low-velocity samples at the ambiguous zero position. */
  for (unsigned i = 0; i < 40U; ++i) expect_zero(0U);

  /* Counterclockwise wrap and a full turn back through zero. */
  assert(decode(16320U, 0U, &sample, true, 0U, 64U, true) == MINI_SPI_OK);
  for (int32_t angle = 16320; angle >= 0; angle -= 64)
  {
    if (angle == 0) expect_zero(64U);
    else assert(decode((uint16_t)angle, 0U, &sample, true,
                       (uint16_t)(angle + 64), 64U, true) == MINI_SPI_OK);
  }
  for (int32_t angle = 16320; angle >= 64; angle -= 64)
    assert(decode((uint16_t)angle, 0U, &sample, true,
                  (uint16_t)(angle + 64), 64U, true) == MINI_SPI_OK);
}

static void faults(void)
{
  Mt6701Sample sample = {.angle = 7U, .mg = 7U};
  const uint8_t zero[3] = {0U, 0U, 0U};
  const uint8_t ones[3] = {0xFFU, 0xFFU, 0xFFU};
  uint32_t frame = frame_for(1000U, 0U);
  uint8_t bad_crc[3] = {(uint8_t)(frame >> 16), (uint8_t)(frame >> 8),
                        (uint8_t)(frame ^ 1U)};
  frame = frame_for(1000U, 1U);
  const uint8_t weak_field[3] = {(uint8_t)(frame >> 16), (uint8_t)(frame >> 8),
                                 (uint8_t)frame};
  frame = frame_for(1000U, 8U);
  const uint8_t lost_track[3] = {(uint8_t)(frame >> 16), (uint8_t)(frame >> 8),
                                 (uint8_t)frame};

  assert(Mt6701_DecodeContinuous(NULL, &sample, true, 0U, 64U, true) == MINI_SPI_INVALID);
  assert(Mt6701_DecodeContinuous(zero, NULL, true, 0U, 64U, true) == MINI_SPI_INVALID);
  assert(Mt6701_DecodeContinuous(NULL, NULL, true, 0U, 64U, true) == MINI_SPI_INVALID);
  assert(Mt6701_DecodeContinuous(zero, &sample, false, 16380U, 64U, true) == MINI_SPI_AMBIGUOUS);
  assert(Mt6701_DecodeContinuous(zero, &sample, true, 16380U, 64U, false) == MINI_SPI_AMBIGUOUS);
  assert(Mt6701_DecodeContinuous(zero, &sample, true, 8192U, 64U, true) == MINI_SPI_AMBIGUOUS);
  assert(Mt6701_DecodeContinuous(zero, &sample, true, 16380U, 0U, true) == MINI_SPI_AMBIGUOUS);
  assert(Mt6701_DecodeContinuous(zero, &sample, true, 16380U, 129U, true) == MINI_SPI_AMBIGUOUS);
  assert(Mt6701_DecodeContinuous(zero, &sample, true, 16384U, 64U, true) == MINI_SPI_AMBIGUOUS);
  assert(Mt6701_DecodeContinuous(bad_crc, &sample, true, 1000U, 64U, true) == MINI_SPI_CRC);
  assert(Mt6701_DecodeContinuous(weak_field, &sample, true, 1000U, 64U, true) == MINI_SPI_MAGNET);
  assert(Mt6701_DecodeContinuous(lost_track, &sample, true, 1000U, 64U, true) == MINI_SPI_MAGNET);
  assert(Mt6701_DecodeContinuous(ones, &sample, true, 16380U, 64U, true) == MINI_SPI_AMBIGUOUS);
  assert(sample.angle == 0U && sample.mg == 0U);
}

int main(void)
{
  rotations();
  faults();
  puts("PASS: continuous MT6701 zero-angle qualification and diagnostics");
  return 0;
}
