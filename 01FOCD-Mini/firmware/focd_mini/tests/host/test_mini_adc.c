#undef NDEBUG
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "mini_adc.h"

static MiniAdcConfig config(void)
{
  return (MiniAdcConfig){
      .vdda_mv = 3300U,
      .gain_mv_per_a = 150U,
      .zero = {2048U, 2048U, 2048U},
      .polarity = 1,
  };
}

static void nominal_and_polarity(void)
{
  MiniAdcConfig c = config();
  MiniAdcSample s = {.ma = {7, 8, 9}, .bus_mv = 10U};
  const uint16_t counts[4] = {2048U, 2049U, 1048U, 1145U};
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_OK);
  assert(s.ma[0] == 0 && s.ma[1] == 5 && s.ma[2] == -5372);
  assert(s.bus_mv == 11995U);

  c.polarity = -1;
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_OK);
  assert(s.ma[1] == -5 && s.ma[2] == 5372);
}

static void gain_and_boundary(void)
{
  MiniAdcConfig c = config();
  uint16_t counts[4] = {4094U, 2U, 2048U, 2048U};
  MiniAdcSample s = {0};
  const uint16_t gains[] = {150U, 300U, 600U, 1200U};
  const int32_t full_scale_ma[] = {10992, 5496, 2748, 1374};
  for (unsigned i = 0U; i < 4U; ++i)
  {
    c.gain_mv_per_a = gains[i];
    assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_OK);
    assert(s.ma[0] == full_scale_ma[i]);
    assert(s.ma[1] == -full_scale_ma[i]);
  }
  c.gain_mv_per_a = 150U;
  counts[0] = 4095U;
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_CLIPPED && s.ma[0] == 0);
  counts[0] = 1U;
  counts[3] = 0U;
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_CLIPPED && s.bus_mv == 0U);
}

static void calibrate(void)
{
  MiniAdcConfig c = config();
  uint16_t samples[16][3];
  for (unsigned i = 0; i < 16; ++i)
    for (unsigned k = 0; k < 3; ++k) samples[i][k] = 2048 + k + (i & 1U);
  assert(MiniAdc_Zero(&c, samples, 15, 1) == MINI_ADC_INVALID);
  assert(MiniAdc_Zero(&c, samples, 16, 1) == MINI_ADC_OK);
  assert(c.zero[0] == 2049 && c.zero[1] == 2050 && c.zero[2] == 2051);
  samples[15][2] += 10U;
  assert(MiniAdc_Zero(&c, samples, 16, 1) == MINI_ADC_UNSTABLE);
  assert(!c.zero[0] && !c.zero[1] && !c.zero[2]);
  samples[15][2] = 0;
  assert(MiniAdc_Zero(&c, samples, 16, 1) == MINI_ADC_CLIPPED);
  for (unsigned i = 0; i < 16; ++i) samples[i][2] = 10;
  assert(MiniAdc_Zero(&c, samples, 16, 1) == MINI_ADC_CONFIG);
}

static void invalid_clears_output(void)
{
  MiniAdcConfig c = config();
  uint16_t counts[4] = {2048U, 2048U, 2048U, 2048U};
  MiniAdcSample s = {.ma = {11, 12, 13}, .bus_mv = 14U};
  assert(MiniAdc_Convert(NULL, counts, &s) == MINI_ADC_INVALID);
  assert(s.ma[0] == 0 && s.ma[1] == 0 && s.ma[2] == 0 && s.bus_mv == 0U);
  s = (MiniAdcSample){.ma = {1, 2, 3}, .bus_mv = 4U};
  assert(MiniAdc_Convert(&c, NULL, &s) == MINI_ADC_INVALID);
  assert(s.ma[0] == 0 && s.ma[1] == 0 && s.ma[2] == 0 && s.bus_mv == 0U);
  assert(MiniAdc_Convert(&c, counts, NULL) == MINI_ADC_INVALID);

  const int8_t bad_polarities[] = {0, 2, -2};
  for (unsigned i = 0U; i < 3U; ++i)
  {
    c.polarity = bad_polarities[i];
    s = (MiniAdcSample){.ma = {1, 2, 3}, .bus_mv = 4U};
    assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_CONFIG);
    assert(s.ma[0] == 0 && s.ma[1] == 0 && s.ma[2] == 0 && s.bus_mv == 0U);
  }
  c = config();
  c.gain_mv_per_a = 151U;
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_CONFIG);
  c = config();
  c.zero[1] = 4096U;
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_CONFIG);
  c = config();
  c.vdda_mv = 0U;
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_CONFIG);
  c = config();
  counts[2] = 4096U;
  assert(MiniAdc_Convert(&c, counts, &s) == MINI_ADC_COUNT_RANGE);
  assert(s.ma[0] == 0 && s.ma[1] == 0 && s.ma[2] == 0 && s.bus_mv == 0U);
}

int main(void)
{
  nominal_and_polarity();
  gain_and_boundary();
  calibrate();
  invalid_clears_output();
  puts("mini_adc tests passed");
  return 0;
}
