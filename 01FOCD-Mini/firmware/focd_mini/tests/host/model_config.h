#ifndef MODEL_CONFIG_H
#define MODEL_CONFIG_H

#include "mini_playback.h"

/* Synthetic locked-rotor fixture, for host or isolated shadow checks only. */
#define TEST_TAU 6.28318530717958647692
#define TEST_BUS_MV 12000U
static const MiniFocConfig model_config = {
  .zero_count = 211, .pole_pairs = 7, .direction = 1, .max_delta_count = 128,
  .min_bus_mv = 8000, .max_bus_mv = 17000,
  .max_current_ma = 1200, .max_residual_ma = 20,
  .max_voltage_mv = 3000, .guard_ticks = 90,
  .kp_q12 = 9421, .ki_step_q12 = 901
};

static inline MiniPlaybackConfig playback_fixture(void)
{
  return (MiniPlaybackConfig){
    .foc = model_config,
    .adc = {.vdda_mv = 3300, .gain_mv_per_a = 300, .zero = {2046,2051,2049}, .polarity = 1},
    .peak_ma = 300, .max_iq_ma = 60, .phase_rms_ma = 250, .max_motion_counts = 32,
    .max_saturated_ticks = 4, .max_vbat_age_ticks = 100,
    .settle_ticks = MINI_FOC_HZ / 100, .settled_ma = 10
  };
}

static inline MiniPlaybackConfig shadow_fixture(void)
{
  MiniPlaybackConfig cfg = playback_fixture();
  cfg.ff_mohm = 800;
  cfg.ff_uh = 400;
  return cfg;
}

#endif
