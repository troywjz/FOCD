#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "stator_pulse.h"

int main(void)
{
  StatorPulse p;
  uint16_t c[3];
  unsigned plus = 0, minus = 0, peak = 0, digest = 2166136261U, max_area = 0;
  assert(StatorPulse_Init(&p) == PULSE_BUSY);
  while (StatorPulse_Next(&p, c) == PULSE_BUSY)
  {
    assert(StatorPulse_Valid(c));
    const int x = c[1] - c[0];
    if (x > 0) plus += x;
    else minus -= x;
    unsigned a = x < 0 ? -x : x;
    if (a > peak) peak = a;
    a = p.area < 0 ? -p.area : p.area;
    if (a > max_area) max_area = a;
    assert(a <= STATOR_BALANCE);
    digest = (digest ^ (unsigned)x) * 16777619U;
    if (p.tick > 2500 && p.tick <= 3000) assert(!x);
  }
  assert(p.state == PULSE_DONE && p.tick == 18400 && p.score.next == 6);
  assert(plus > 100000 && plus == minus && !p.area && peak <= STATOR_MAX);
  printf("pulse ticks=%u +/- area=%u/%u max imbalance=%u peak=%u digest=%08X\n",
         p.tick,plus,minus,max_area,peak,digest);
  assert(StatorPulse_Next(&p,c) == PULSE_DONE);
  assert(c[0] == STATOR_OPM && c[1] == c[0] && c[2] == c[0]);
  for (unsigned i = 0; i < 3; ++i)
  {
    c[i] = 0;
    assert(!StatorPulse_Valid(c));
    c[i] = STATOR_OPM;
  }
  c[0] = STATOR_OPM - STATOR_MAX;
  assert(StatorPulse_Valid(c));
  --c[0];
  assert(!StatorPulse_Valid(c));
  c[0] = c[1] = c[2] = STATOR_OPM - 1;
  assert(!StatorPulse_Valid(c));
  StatorPulse_Init(&p);
  p.area = STATOR_BALANCE + 1;
  assert(StatorPulse_Next(&p, c) == PULSE_BALANCE);
  assert(c[0] == STATOR_OPM && c[1] == c[0] && c[2] == c[0]);
  StatorPulse_Init(&p);
  ++p.tick;
  assert(StatorPulse_Next(&p, c) == PULSE_SCORE);
  assert(StatorPulse_Next(&p, c) == PULSE_SCORE);
}
