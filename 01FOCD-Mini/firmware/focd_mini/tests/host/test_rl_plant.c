#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include "rl_plant.h"

static void test_init(void)
{
  RlPlant p;
  assert(RlPlant_Init(&p, 0.8, 0.0004, 24000));
  assert(p.r_ohm == 0.8 && p.bus_mv == 24000);
  assert(fabs(p.decay - exp(-0.8/(MINI_FOC_HZ*0.0004))) < 1e-15);
  for (unsigned k = 0; k < 3; ++k) assert(p.ma[k] == 0 && p.pending_mv[k] == 0);

  assert(!RlPlant_Init(NULL, 1, 1, 1));
  assert(!RlPlant_Init(&p, 0, 1, 1));
  assert(!RlPlant_Init(&p, -1, 1, 1));
  assert(!RlPlant_Init(&p, NAN, 1, 1));
  assert(!RlPlant_Init(&p, 1, 0, 1));
  assert(!RlPlant_Init(&p, 1, -1, 1));
  assert(!RlPlant_Init(&p, 1, INFINITY, 1));
  assert(!RlPlant_Init(&p, 1, 1, 0));
  assert(!RlPlant_Init(&p, 1, 1, 50000));
}

static void test_sampling(void)
{
  RlPlant p;
  uint16_t adc[4] = {0};
  assert(RlPlant_Init(&p, 0.8, 0.0004, 24000));
  assert(RlPlant_Sample(&p, adc));
  assert(adc[0] == 2046 && adc[1] == 2051 && adc[2] == 2049);
  assert(adc[3] == (uint16_t)lround(24000.0*4095.0/(3300.0*13.0)));

  p.ma[0] = (4095.0 - 2046.0) * 3300.0 / (0.300 * 4095.0);
  assert(RlPlant_Sample(&p, adc));
  p.ma[0] += 2.0;
  assert(!RlPlant_Sample(&p, adc));
  p.ma[0] = NAN;
  assert(!RlPlant_Sample(&p, adc));
  p.ma[0] = 0;
  assert(!RlPlant_Sample(NULL, adc));
  assert(!RlPlant_Sample(&p, NULL));
}

static void test_advance_and_delay(void)
{
  RlPlant p;
  uint16_t adc[4];
  const uint16_t ccr[3] = {900, 600, 300};
  assert(RlPlant_Init(&p, 0.8, 0.0004, 24000));
  assert(RlPlant_Advance(&p, ccr));
  /* First advance queues PWM but applies the initial zero voltage. */
  for (unsigned k = 0; k < 3; ++k) assert(p.ma[k] == 0);
  assert(p.pending_mv[0] == 4000 && p.pending_mv[1] == 0 && p.pending_mv[2] == -4000);
  assert(RlPlant_Sample(&p, adc));
  assert(adc[0] == 2046 && adc[1] == 2051 && adc[2] == 2049);

  double prior = p.decay*p.ma[0] + (1.0-p.decay)*p.pending_mv[0]/p.r_ohm;
  const uint16_t neutral[3] = {600, 600, 600};
  assert(RlPlant_Advance(&p, neutral));
  assert(fabs(p.ma[0] - prior) < 1e-12);
  assert(p.pending_mv[0] == 0 && p.pending_mv[1] == 0 && p.pending_mv[2] == 0);

  uint16_t invalid[3] = {0, 0, MINI_FOC_ARR + 1};
  assert(!RlPlant_Advance(&p, invalid));
  assert(!RlPlant_Advance(&p, NULL));
  assert(!RlPlant_Advance(NULL, neutral));
  p.pending_mv[0] = INFINITY;
  assert(!RlPlant_Advance(&p, neutral));
}

int main(void)
{
  test_init();
  test_sampling();
  test_advance_and_delay();
  puts("RL plant host tests passed");
  return 0;
}
