/* Connect the actual controller and its RAM protocol to an offline host.
 * Simulated clock, ADC and RL load. No registers or USB devices are used. */
#include "motor_player.h"
#include <math.h>
#include <stddef.h>

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

static uint32_t ms, skip, drive_windows, arm_windows, inject;
static bool model_run(const SongWindow *w, unsigned axis, bool power, PlayerResult *out)
{
  if (!MotorSong_Check(w, axis)) return false;
  if (power) ++drive_windows; else ++arm_windows;
  out->status = 2;
  out->bus_raw = 735;
  out->duration_us = w->at_us[w->count-1] + 50;
  skip = 5 + out->duration_us/1000;
  if (power && inject == 1) { out->status = 7; return false; }
  double current[3] = {0};
  double last = 0;
  for (unsigned n = 0; n < w->count; ++n)
  {
    unsigned mask = w->mask[n];
    unsigned phases = (mask&1U) + ((mask>>1)&1U) + ((mask>>2)&1U);
    uint16_t pre[3], post[3];
    double t = w->at_us[n];
    for (unsigned k = 0; k < 3; ++k)
    {
      /* Inactive intervals decay at L/R. Account for the pre-OPM delay
       * and sequential ADC sampling in the recirculation interval. */
      double dt = t - last;
      double pre_current = current[k];
      current[k] *= exp(-dt/112.);
      double eq = ((int)((mask >> k)&1U)-phases/3.) * 7580./2.5;
      current[k] = eq + (current[k]-eq)*exp(-2.5/112.);
      unsigned a = 0, b = 0;
      for (unsigned j = 0; j < SONG_ADC_READS; ++j)
      {
        double offset = j*10.0+k*1.667;
        double before = pre_current * exp(-fmax(0,dt-50.0+offset)/112.);
        double after = current[k] * exp(-(8.+offset)/112.);
        a += 2048 + lround(before * 4095*0.300/3250);
        int x = (int)lround(after * 4095*0.300/3250);
        b += 2048+x;
        unsigned delta = (unsigned)(x < 0 ? -x : x);
        if (delta > out->peak && power) out->peak = delta;
      }
      pre[k] = (uint16_t)((a + SONG_ADC_READS/2U)/SONG_ADC_READS);
      post[k] = (uint16_t)((b + SONG_ADC_READS/2U)/SONG_ADC_READS);
    }
    last = t + 2.5;
    if (power && !MotorSong_Measure(&out->response,axis,mask,pre,inject==2 ? pre : post))
      return false;
    ++out->pulses;
    out->last_mask = mask;
  }
  return true;
}

API void *model_buffer(unsigned index)
{
  switch (index)
  {
    case 0: return (void *)&player_report;
    case 1: return (void *)&player_input;
    case 2: return (void *)&player_last;
    default: return NULL;
  }
}
API void model_reset(unsigned mode)
{
  ms = UINT32_MAX-700U;
  skip = drive_windows = arm_windows = 0;
  inject = mode;
  player_report = (PlayerReport){.magic=PLAYER_MAGIC,.abi=PLAYER_ABI};
  player_input = (PlayerInput){0};
  player_last = (PlayerResult){0};
}
API unsigned model_powered(void) { return drive_windows; }
API unsigned model_previewed(void) { return arm_windows; }
API void model_tick(unsigned duration)
{
  for (unsigned n = 0; n < duration; ++n, ++ms)
  {
    if (skip) { --skip; continue; }
    for (unsigned i = 0; i < 5 && !skip; ++i) MotorPlayer_Poll(ms, true, model_run);
  }
}
