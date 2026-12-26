#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "mini_spi.h"

/* Independent reference: polynomial long division over a padded 24-bit message. */
static uint32_t frame_for(uint32_t payload)
{
  uint32_t rem = payload << 6;
  for (int i = 17; i >= 0; --i)
    if (rem & (1U << (i + 6))) rem ^= 0x43U << i;
  return (payload << 6) | rem;
}

static MiniSpiResult decode(uint32_t frame, Mt6701Sample *out)
{
  const uint8_t rx[] = {(uint8_t)(frame >> 16), (uint8_t)(frame >> 8), (uint8_t)frame};
  return Mt6701_Decode(rx, out);
}

static void encoder(void)
{
  Mt6701Sample sample = {.angle = 123U, .mg = 4U};
  assert(Mt6701_Decode(NULL, &sample) == MINI_SPI_INVALID && !sample.angle && !sample.mg);
  assert(decode(0U, NULL) == MINI_SPI_INVALID);
  assert(decode(0xFFFFFFU, &sample) == MINI_SPI_AMBIGUOUS);
  assert(frame_for(0x12345U) == 0x48D15DU && frame_for(0x3FFFFU) == 0xFFFFCEU);
  for (uint32_t p = 0; p < (1U << 18); ++p)
  {
    const uint8_t mg = p & 15U;
    const MiniSpiResult rc = decode(frame_for(p), &sample);
    if (p == 0U) assert(rc == MINI_SPI_AMBIGUOUS);
    else if (mg == 0U || mg == 4U) assert(rc == MINI_SPI_OK);
    else assert(rc == MINI_SPI_MAGNET);
    assert(sample.mg == mg);
    assert(sample.angle == (rc == MINI_SPI_OK ? (p >> 4) : 0U));
  }
  for (unsigned bit = 0; bit < 24U; ++bit)
  {
    const uint32_t valid = frame_for(0x12340U);
    assert(decode(valid, &sample) == MINI_SPI_OK);
    assert(decode(valid ^ (1U << bit), &sample) == MINI_SPI_CRC);
    assert(!sample.angle && !sample.mg);
  }
}

static void driver(void)
{
  Drv8316Status s = {.stat2 = 1};
  uint16_t words[3] = {0};
  assert(Drv8316_Decode(NULL, &s) == MINI_SPI_INVALID && !s.stat2);
  assert(Drv8316_Decode(words, NULL) == MINI_SPI_INVALID);
  assert(Drv8316_Decode(words, &s) == MINI_SPI_AMBIGUOUS);
  words[0] = words[1] = words[2] = 0xFFFFU;
  assert(Drv8316_Decode(words, &s) == MINI_SPI_AMBIGUOUS);
  words[0] = 0x0808U;
  words[1] = words[2] = 0x0800U;
  assert(Drv8316_Decode(words, &s) == MINI_SPI_OK);
  for (unsigned i = 0; i < 3; ++i)
  {
    const uint16_t saved = words[i];
    for (unsigned bit = 0; bit < 8; ++bit)
    {
      words[i] = saved ^ (1U << bit);
      assert(Drv8316_Decode(words, &s) == MINI_SPI_DRV_ALERT);
      assert(s.ic_status == (uint8_t)words[0] && s.stat1 == (uint8_t)words[1]);
      assert(s.stat2 == (uint8_t)words[2]);
    }
    words[i] = saved;
  }
  words[0] = 0x0909U;
  words[1] = 0x0B80U;
  words[2] = 0x2907U;
  assert(Drv8316_Decode(words, &s) == MINI_SPI_DRV_ALERT);
  assert(s.sdo_status[0] == 9 && s.sdo_status[1] == 11 && s.sdo_status[2] == 41);
  assert(s.ic_status == 9 && s.stat1 == 128 && s.stat2 == 7);
}

int main(void)
{
  encoder();
  driver();
  puts("PASS: 262144 SSI payloads, 24 bit flips, all DRV register bits and stuck lines");
}
