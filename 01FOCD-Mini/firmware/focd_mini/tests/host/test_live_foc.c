#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "live_foc.h"

int main(void)
{
  LiveControl ctl;
  uint32_t zero[] = {2073,2071,2074};
  assert(!LiveFoc_Init(&ctl, zero, 0, 738));
  assert(!LiveFoc_Init(&ctl, zero, 3250, 4095));
  zero[1] = 4095;
  assert(!LiveFoc_Init(&ctl, zero, 3250, 738));
  zero[1] = 2071;
  assert(LiveFoc_Init(&ctl, zero, 3250, 738));
  for (unsigned i = 0; i < LIVE_COUNT; ++i)
  {
    LiveFrame *f = &live_frames[i];
    for (unsigned k = 0; k < 3; ++k) f->raw[k] = (uint16_t)zero[k];
    f->cnt = 1220;
    f->start = (uint16_t)(65000U + i * LIVE_PERIOD);
    f->flags = LIVE_DOWN | LIVE_UPDATE;
    f->irq_cycles = 1500;
    f->math_cycles = 1250;
    assert(LiveFoc_Step(&ctl, i, f));
    assert(!f->id_ma && !f->iq_ma);
    for (unsigned k = 0; k < 3; ++k)
      assert(f->ccr[k] >= 600 && f->ccr[k] <= 1200);
    if (i < 64) assert(f->ccr[0] == 900 && f->ccr[1] == 900 && f->ccr[2] == 900);
  }
  assert(LiveFoc_Analyze() == SYNC_PASS && live_metrics.saturated == 64);
  live_metrics = (LiveMetrics){0};
  live_frames[3].flags |= LIVE_LATE;
  assert(LiveFoc_Analyze() == SYNC_CADENCE && live_metrics.late == 1);
  assert(LiveFoc_Init(&ctl, zero, 3250, 738));
  assert(LiveFoc_Step(&ctl, 0, &live_frames[0]));
  assert(!LiveFoc_Step(&ctl, 2, &live_frames[2]) && live_metrics.foc_rc == MINI_FOC_SEQUENCE);
  live_frames[0].raw[1] = 4095;
  assert(!LiveFoc_Step(&ctl, 0, &live_frames[0]) && live_metrics.adc_rc == MINI_ADC_CLIPPED);
  puts("PASS: calibrated input, phase wrap, saturation, timer wrap, late update and failed frames");
}
