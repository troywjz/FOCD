#include "shadow.h"
#include "model_config.h"

typedef struct { uint16_t adc[4], ccr[3]; } ShadowFrame;
#include "shadow_vectors.h"

#ifdef FOCD_SHADOW
#include "main.h"
#endif

volatile ShadowReport shadow_report;
static MiniPlayback player;
static MiniEventQueue queue;

void Shadow_Poll(bool permitted)
{
  if (shadow_report.state > SHADOW_RUNNING) return;
  if (!permitted)
  {
    if (shadow_report.state == SHADOW_RUNNING)
    {
      MiniPlayback_Stop(&player);
      shadow_report.state = SHADOW_INHIBITED;
    }
    return;
  }
  if (shadow_report.state == SHADOW_PENDING)
  {
    MiniPlaybackConfig cfg = shadow_fixture();
    /* Host reference uses a full event table. Exercise the MCU's bounded queue here. */
    const unsigned count = sizeof stimulus / sizeof stimulus[0];
    bool ready = MiniQueue_Init(&queue, count, end_tick, budget);
    for (unsigned i = 0; i < count && ready; ++i)
      ready = MiniQueue_Push(&queue, i, stimulus[i]);
    if (!ready || MiniPlayback_StartQueue(&player, &cfg, &queue) != PLAY_ACTIVE)
    {
      shadow_report.state = SHADOW_MISMATCH;
      return;
    }
    shadow_report.state = SHADOW_RUNNING;
  }
  const uint32_t n = shadow_report.checked;
  const ShadowFrame *frame = &frames[n];
  MiniFeedback fb = {.adc_seq = n, .encoder_seq = n, .driver_ok = true,
                     .ssi = {0x48,0xD0,0x12}};
  for (unsigned k = 0; k < 4; ++k) fb.adc[k] = frame->adc[k];
  MiniCommand cmd;

#ifdef FOCD_SHADOW
  /* Measure elapsed cycles including the SysTick interrupt when it preempts us. */
  const uint32_t ms = HAL_GetTick();
  const uint32_t before = SysTick->VAL;
  __asm volatile ("" ::: "memory");
#endif
  (void)MiniPlayback_Prepare(&player);
#ifdef FOCD_SHADOW
  __asm volatile ("" ::: "memory");
  const uint32_t split = SysTick->VAL;
  __asm volatile ("" ::: "memory");
#endif
  MiniPlayState state = MiniPlayback_Step(&player, &fb, &cmd);
#ifdef FOCD_SHADOW
  __asm volatile ("" ::: "memory");
  const uint32_t after = SysTick->VAL;
  const uint32_t wraps = HAL_GetTick() - ms;
  if (wraps > 1U || (wraps == 0U && before <= after) ||
      (wraps == 1U && before >= after) || SysTick->LOAD != 71999U ||
      SystemCoreClock != 72000000U)
    ++shadow_report.timing_invalid;
  else
  {
    const uint32_t cycles = before + wraps * 72000U - after;
    shadow_report.sum_cycles += cycles;
    shadow_report.crossed_tick += wraps;
    if (cycles > shadow_report.max_cycles)
    {
      shadow_report.max_cycles = cycles;
      shadow_report.max_tick = n;
    }
    if (cycles > 1800U) ++shadow_report.over_budget;
    if (cycles > 3600U) ++shadow_report.over_period;
    const uint32_t control = split + (split < after ? 72000U : 0U) - after;
    if (control == 0U || control > cycles) ++shadow_report.control_invalid;
    else
    {
      if (control > shadow_report.control_max) shadow_report.control_max = control;
      if (control > 1800U) ++shadow_report.control_over;
      shadow_report.control_sum += control;
    }
  }
#endif
  const bool last = n + 1U == sizeof frames / sizeof frames[0];
  bool match = state == (last ? PLAY_DONE : PLAY_ACTIVE);
  for (unsigned k = 0; k < 3; ++k) match = match && cmd.foc.ccr[k] == frame->ccr[k];
  if (!match)
  {
    MiniPlayback_Stop(&player);
    shadow_report.state = SHADOW_MISMATCH;
    return;
  }
  ++shadow_report.checked;
  if (last) shadow_report.state = SHADOW_MATCH;
}
