#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "motion_runtime.h"
#include "rl_plant.h"

typedef struct {
  MotionRuntime runtime;
  RuntimeConfig cfg;
  RuntimeInput input;
  RuntimeOutput output;
  volatile MotionUpload upload;
  RlPlant plant;
  unsigned valid_frames;
  int peak_ma;
  bool refresh_heartbeat;
} Fixture;

static RuntimeConfig config(void)
{
  RuntimeConfig c = {0};
  c.calibration_valid = true;
  c.encoderless = true;
  c.adc = (MiniAdcConfig){3300, 300, {2048, 2048, 2048}, 1};
  c.foc = (MiniFocConfig){.pole_pairs=1, .direction=1, .max_delta_count=128,
    .min_bus_mv=6900, .max_bus_mv=8400, .max_current_ma=150,
    .max_residual_ma=30, .max_voltage_mv=400, .guard_ticks=90,
    .kp_q12=2458, .ki_step_q12=512};
  c.motion = (MotionConfig){.lease_ms=100, .max_duration_ms=3000,
    .max_speed=10000, .accel=12000, .current_slew=10000,
    .min_position=-100000, .max_position=100000, .max_current=100,
    .max_error=3000, .position_kp_q12=4096, .speed_kp_q12=512,
    .speed_ki_q12=4};
  return c;
}

static void init(Fixture *f)
{
  *f = (Fixture){0};
  f->cfg = config();
  assert(MotionRuntime_Init(&f->runtime, &f->cfg) == RUN_OK);
  assert(RlPlant_Init(&f->plant, 2.5, 280e-6, 7600));
  f->input = (RuntimeInput){.fresh=true, .driver_ok=true,
    .calibration_valid=true};
  f->refresh_heartbeat = true;
}

static void command(Fixture *f, uint32_t seq, MotionMode mode,
                    int32_t target, uint32_t duration)
{
  MotionUpload p = {.commit=MOTION_COMMIT, .session=1, .seq=seq, .mode=mode,
    .target=target, .duration_ms=duration, .heartbeat=1};
  p.check = MotionMailbox_Check(&p);
  f->upload = p;
}

static RuntimeFault tick(Fixture *f, uint32_t frame, const unsigned order[3], int sign)
{
  f->input.seq = frame;
  f->input.time_us = frame * 50U;
  f->input.fresh = true;
  f->input.driver_ok = true;
  f->input.calibration_valid = true;
  for (unsigned k = 0; k < 3; ++k) f->input.ssi[k] = 0;
  for (unsigned logical = 0; logical < 3; ++logical) {
    unsigned raw = order[logical];
    double counts = 2048.0 + sign * f->plant.ma[logical] * 0.300 * 4095.0 / 3300.0;
    long q = lround(counts);
    assert(q >= 0 && q <= 4095);
    f->input.adc[raw] = (uint16_t)q;
  }
  f->input.adc[3] = (uint16_t)lround(7600.0 * 4095.0 / (3300.0 * 13.0));
  if (f->refresh_heartbeat && frame && frame % 400U == 380U) ++f->upload.heartbeat;
  RuntimeFault rc = MotionRuntime_Step(&f->runtime, &f->input, &f->upload, &f->output);
  const uint16_t neutral[3] = {900, 900, 900};
  const uint16_t *ccr = f->output.valid ? f->output.foc.ccr : neutral;
  if (f->output.valid) {
    ++f->valid_frames;
    for (unsigned k = 0; k < 3; ++k) {
      int a = (int)lround(fabs(f->plant.ma[k]));
      if (a > f->peak_ma) f->peak_ma = a;
      assert(a <= f->cfg.foc.max_current_ma);
    }
  }
  assert(RlPlant_Advance(&f->plant, ccr));
  return rc;
}

static void run_probe(Fixture *f, const unsigned order[3], int sign)
{
  command(f, 1, MOT_CURRENT_PROBE, 150, 200);
  RuntimeFault rc = RUN_OK;
  for (uint32_t n = 0; n < 1800 && rc == RUN_OK; ++n)
    rc = tick(f, n, order, sign);
  assert(rc == RUN_OK);
  assert(f->runtime.electrical.qualified);
  assert(f->runtime.electrical.state == ENCODERLESS_QUALIFIED);
  assert(f->runtime.electrical.fault == ENCODERLESS_FAULT_NONE);
  assert(f->runtime.motor.mode == MOT_DISABLED);
  assert(f->runtime.feedback.position == 0 && f->runtime.feedback.speed == 0);
  assert(!f->runtime.feedback.encoder_ok);
  assert(f->peak_ma <= 150);
  assert(f->runtime.electrical.common_sign == sign);
  for (unsigned logical = 0; logical < 3; ++logical)
    assert(f->runtime.electrical.order[logical] == order[logical]);
}

static void qualify_wiring_cases(void)
{
  const unsigned identity[3] = {0, 1, 2};
  const unsigned permuted[3] = {2, 0, 1};
  for (int sign = -1; sign <= 1; sign += 2) {
    const unsigned *order = sign > 0 ? identity : permuted;
    Fixture f;
    init(&f);
    run_probe(&f, order, sign);
  }
}

static void rotate_without_encoder(void)
{
  const unsigned order[3] = {2, 0, 1};
  Fixture f;
  init(&f);
  run_probe(&f, order, -1);
  f.valid_frames = 0;
  f.peak_ma = 0;
  command(&f, 2, MOT_OPENLOOP, (80 << 16) | 500, 1000);
  RuntimeFault rc = RUN_OK;
  for (uint32_t n = 1800; n < 22200 && rc == RUN_OK; ++n)
    rc = tick(&f, n, order, -1);
  assert(rc == RUN_OK);
  assert(!f.runtime.motor.running && f.runtime.motor.mode == MOT_DISABLED);
  assert(!f.output.valid && f.valid_frames > 1000);
  assert(f.peak_ma <= 150);
  assert(!f.runtime.feedback.encoder_ok);
  assert(f.runtime.feedback.position == 0 && f.runtime.feedback.speed == 0);
}

static void reject_unqualified_and_mechanical_modes(void)
{
  const unsigned identity[3] = {0, 1, 2};
  Fixture f;
  init(&f);
  command(&f, 1, MOT_OPENLOOP, (80 << 16) | 500, 1000);
  assert(tick(&f, 0, identity, 1) == RUN_OK && !f.output.valid);
  RuntimeFault rc = RUN_OK;
  for (uint32_t n = 1; n < 80 && rc == RUN_OK; ++n)
    rc = tick(&f, n, identity, 1);
  assert(rc == RUN_ENCODERLESS);
  assert(!f.output.valid && !f.runtime.electrical.qualified);

  init(&f);
  run_probe(&f, identity, 1);
  command(&f, 2, MOT_VELOCITY, 100, 500);
  rc = RUN_OK;
  for (uint32_t n = 1800; n < 1850 && rc == RUN_OK; ++n)
    rc = tick(&f, n, identity, 1);
  assert(rc == RUN_MOTION);
  assert(f.runtime.motor.fault == MOT_FEEDBACK && !f.output.valid);
}

static void frame_current_and_lease_faults(void)
{
  const unsigned identity[3] = {0, 1, 2};
  Fixture f;
  init(&f);
  assert(tick(&f, 0, identity, 1) == RUN_OK);
  assert(tick(&f, 2, identity, 1) == RUN_FRAME && !f.output.valid);

  init(&f);
  f.input.adc[0] = (uint16_t)lround(2048.0 + 151.0 * 0.300 * 4095.0 / 3300.0);
  f.input.adc[1] = f.input.adc[2] = 2048;
  f.input.adc[3] = (uint16_t)lround(7600.0 * 4095.0 / (3300.0 * 13.0));
  f.input.fresh = f.input.driver_ok = f.input.calibration_valid = true;
  assert(MotionRuntime_Step(&f.runtime, &f.input, &f.upload, &f.output) == RUN_ADC);
  assert(!f.output.valid);

  init(&f);
  run_probe(&f, identity, 1);
  command(&f, 2, MOT_OPENLOOP, (80 << 16) | 500, 1000);
  f.refresh_heartbeat = false;
  RuntimeFault rc = RUN_OK;
  for (uint32_t n = 1800; n < 5000 && rc == RUN_OK; ++n)
    rc = tick(&f, n, identity, 1);
  assert(rc == RUN_MOTION);
  assert(f.runtime.motor.fault == MOT_EXPIRED && !f.output.valid);
}

static void stop_preserves_qualification(void)
{
  const unsigned identity[3] = {0, 1, 2};
  Fixture f;
  init(&f, identity, 1);
  run_probe(&f, identity, 1);
  command(&f, 2, MOT_OPENLOOP, (80 << 16) | 500, 1000);
  RuntimeFault rc = RUN_OK;
  uint32_t n;
  for (n = 1800; n < 2400 && rc == RUN_OK; ++n)
    rc = tick(&f, n, identity, 1);
  assert(rc == RUN_OK && f.runtime.motor.running);
  f.upload.commit = MOTION_STOP;
  assert(tick(&f, n, identity, 1) == RUN_OK);
  assert(!f.output.valid && !f.runtime.motor.running);
  assert(f.runtime.electrical.qualified);
}

int main(void)
{
  qualify_wiring_cases();
  rotate_without_encoder();
  reject_unqualified_and_mechanical_modes();
  frame_current_and_lease_faults();
  stop_preserves_qualification();
  puts("PASS: encoderless MotionRuntime probe, rotation, protection and unavailable mechanical feedback");
}
