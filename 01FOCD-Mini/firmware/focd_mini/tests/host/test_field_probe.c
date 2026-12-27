#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "field_probe.h"

int main(void)
{
  unsigned pos = 0, neg = 0, quiet = 0, total = 0;
  int area = 0;
  double current = 0, peak = 0;
  FieldCommand c;
  for (unsigned i = 0; i < FIELD_SLOTS; ++i)
  {
    assert(FieldProbe_Command(i, &c));
    for (unsigned k = 0; k < 3; ++k)
    {
      unsigned w = FIELD_TOP - c.compare[k];
      assert(w <= 180 && (!!w == !!(c.mask & (1U << k))));
    }
    assert(c.compare[1] == c.compare[2]);
    assert(c.compare[1] - c.compare[0] == c.ticks);
    if (!c.ticks) ++quiet;
    else if (c.ticks > 0) ++pos;
    else ++neg;
    area += c.ticks;
    total += c.ticks < 0 ? -c.ticks : c.ticks;
    if ((i & 3U) == 3U) assert(!area);
    for (unsigned n = 1; n < FIELD_SAMPLES; ++n)
      assert(FieldProbe_Delay(n) >= FieldProbe_Delay(n-1) + (n == 1 ? 6 : 20));
    assert(FieldProbe_Delay(FIELD_SAMPLES-1) + 80 < FIELD_PERIOD_US);
    /* Ideal symmetric locked winding model. Check the expected signature,
     * including residual current between slots. No inference about real FETs. */
    double us = fabs((double)c.ticks) / 72.0;
    double decay = exp(-us / 112.);
    current *= exp(-(FIELD_PERIOD_US-us)/112.);
    current = current * decay + (c.ticks > 0 ? 1 : -1) * (1-decay) * (2.0/3)*7594/2.5;
    if (fabs(current) > peak) peak = fabs(current);
    if (c.ticks) assert(current * c.ticks > 0);
  }
  assert(quiet == 4 && pos == 6 && neg == 6 && !area && total == 1332);
  assert(!FieldProbe_Command(FIELD_SLOTS, &c) && !c.ticks && !c.mask);
  assert(c.compare[0] == FIELD_TOP && c.compare[1] == FIELD_TOP && c.compare[2] == FIELD_TOP);
  assert(!FieldProbe_Command(0, NULL));
  assert(peak > 43 && peak < 47);
  printf("16 slots, balanced differential on-time %.2f us, ideal nominal peak %.2f mA\n",
         total/72., peak);
}
