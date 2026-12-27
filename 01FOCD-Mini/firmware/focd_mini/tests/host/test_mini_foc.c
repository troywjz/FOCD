#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "model_config.h"

static MiniFocInput input(void)
{
  return (MiniFocInput){.valid = true, .adc.bus_mv = TEST_BUS_MV,
                        .angle_count = model_config.zero_count};
}

static void fault_case(MiniFocInput in, MiniFocResult expected)
{
  MiniFoc ctl;
  MiniFocOutput out;
  assert(MiniFoc_Init(&ctl, &model_config) == MINI_FOC_OK);
  MiniFocInput good = input();
  good.iq_ref_ma = 200;
  assert(MiniFoc_Step(&ctl, &good, &out) == MINI_FOC_OK && ctl.integral_q12[1] > 0);
  assert(MiniFoc_Step(&ctl, &in, &out) == expected);
  assert(out.ccr[0] == 0 && out.ccr[1] == 0 && out.ccr[2] == 0);
  assert(!ctl.integral_q12[0] && !ctl.integral_q12[1]);
  good.seq++;
  assert(MiniFoc_Step(&ctl, &good, &out) == expected); /* No implicit recovery. */
}

static void faults(void)
{
  MiniFocInput f = input();
  fault_case(f, MINI_FOC_SEQUENCE);
  f.seq = 2; fault_case(f, MINI_FOC_SEQUENCE);
  f.seq = 1; f.valid = false; fault_case(f, MINI_FOC_FEEDBACK);
  f.valid = true; f.angle_count = 16384; fault_case(f, MINI_FOC_ANGLE);
  f.angle_count = model_config.zero_count + 129; fault_case(f, MINI_FOC_ANGLE);
  f = input(); f.seq = 1;
  f.adc.bus_mv = 7999; fault_case(f, MINI_FOC_BUS);
  f.adc.bus_mv = 17001; fault_case(f, MINI_FOC_BUS);
  f.adc.bus_mv = TEST_BUS_MV;
  f.adc.ma[2] = INT32_MIN; fault_case(f, MINI_FOC_CURRENT);
  f.adc.ma[2] = 21; fault_case(f, MINI_FOC_RESIDUAL);
  f.adc.ma[2] = 0; f.id_ref_ma = INT32_MAX; fault_case(f, MINI_FOC_REFERENCE);
  f.id_ref_ma = f.iq_ref_ma = 900; fault_case(f, MINI_FOC_REFERENCE);

  MiniFoc ctl = {0};
  MiniFocOutput out;
  assert(MiniFoc_Step(&ctl, &f, &out) == MINI_FOC_OFF);
  MiniFocConfig cfg = model_config;
  cfg.pole_pairs = 0;
  assert(MiniFoc_Init(&ctl, &cfg) == MINI_FOC_CONFIG);
  cfg = model_config; cfg.guard_ticks = MINI_FOC_CC4-MINI_FOC_ADC_TICKS-MINI_FOC_ARR/2U-1U;
  assert(MiniFoc_Init(&ctl, &cfg) == MINI_FOC_CONFIG);
  cfg = model_config; cfg.direction = 0;
  assert(MiniFoc_Init(&ctl, &cfg) == MINI_FOC_CONFIG);
  assert(MiniFoc_Init(&ctl, NULL) == MINI_FOC_CONFIG);
}

static void sweep(void)
{
  double worst = 0;
  for (unsigned i = 0; i < 65536; i++)
  {
    double err = fabs(MiniFoc_SinQ15((uint16_t)i) - 32767.0 * sin(TEST_TAU*i/65536));
    if (err > worst) worst = err;
  }
  assert(worst < 4.0);
  /* Independent three-phase reference, all angles and both encoder polarities. */
  for (int sign = -1; sign <= 1; sign += 2)
  {
    MiniFocConfig cfg = model_config;
    cfg.direction = (int8_t)sign;
    MiniFoc ctl;
    MiniFocInput f = input();
    MiniFocOutput out;
    assert(MiniFoc_Init(&ctl, &cfg) == MINI_FOC_OK);
    f.seq = UINT32_MAX - 1U;
    for (int n = -2; n < 16384; ++n, ++f.seq)
    {
      f.angle_count = (uint16_t)((n + 16384) % 16384);
      const double theta = TEST_TAU * sign * (n - cfg.zero_count) * cfg.pole_pairs / 16384;
      for (int k = 0; k < 3; ++k)
      {
        const double a = theta - k*TEST_TAU/3;
        f.adc.ma[k] = (int32_t)lround(300*cos(a) + 400*sin(a));
      }
      /* Alternate between linear modulation and vector saturation. */
      f.id_ref_ma = n & 1 ? -900 : 500;
      f.iq_ref_ma = n & 1 ? 600 : -300;
      assert(MiniFoc_Step(&ctl, &f, &out) == MINI_FOC_OK);
      assert(out.id_ma >= 298 && out.id_ma <= 302 && out.iq_ma >= -402 && out.iq_ma <= -398);
      assert(hypot(out.vd_mv, out.vq_mv) <= 2302.0);
      int hi = 0, lo = 1800;
      double avg = (out.ccr[0] + out.ccr[1] + out.ccr[2]) / 3.0;
      for (int k = 0; k < 3; ++k)
      {
        int t = out.ccr[k];
        if (t > hi) hi = t;
        if (t < lo) lo = t;
        const double a = theta - k*TEST_TAU/3;
        double ideal_mv = out.vd_mv*cos(a) - out.vq_mv*sin(a);
        assert(fabs((t-avg)*TEST_BUS_MV/MINI_FOC_ARR - ideal_mv) < 8.0);
      }
      assert(lo >= 600 && hi <= 1200 && hi + lo == 1800);
    }
  }
  printf("PASS: 65536 sine phases (max %.3f Q15 counts), full forward/reverse sweep\n", worst);
}

static void saturation(void)
{
  MiniFoc ctl;
  MiniFocOutput out;
  MiniFocInput f = input();
  assert(MiniFoc_Init(&ctl, &model_config) == MINI_FOC_OK);
  f.iq_ref_ma = 1200;
  for (f.seq = 0; f.seq < 2000; ++f.seq)
  {
    assert(MiniFoc_Step(&ctl, &f, &out) == MINI_FOC_OK && out.saturated);
    assert(ctl.integral_q12[1] == 0);
  }
  f.iq_ref_ma = 0;
  assert(MiniFoc_Step(&ctl, &f, &out) == MINI_FOC_OK && !out.saturated);
  assert(out.ccr[0] == 900 && out.ccr[1] == 900 && out.ccr[2] == 900);
  f.seq++;
  f.vd_ff_mv = INT32_MIN;
  assert(MiniFoc_Step(&ctl, &f, &out) == MINI_FOC_OK && out.saturated);
  assert(out.vd_mv < 0 && out.vd_mv >= -2302);
}

static void numeric_limits(void)
{
  MiniFocConfig c = model_config;
  c.max_bus_mv = c.max_voltage_mv = 35000;
  c.max_current_ma = c.max_residual_ma = 8000;
  c.kp_q12 = 32768;
  c.ki_step_q12 = 4096;
  c.guard_ticks = 1;
  c.pole_pairs = 255;
  MiniFoc ctl;
  MiniFocOutput out;
  MiniFocInput f = input();
  f.adc.bus_mv = 35000;
  f.id_ref_ma = 8000;
  f.adc.ma[0] = -8000;
  f.adc.ma[1] = 8000;
  f.adc.ma[2] = 8000;
  assert(MiniFoc_Init(&ctl, &c) == MINI_FOC_OK);
  for (unsigned i = 0; i < 16384; ++i)
  {
    f.seq = i;
    f.vd_ff_mv = (i & 1U) ? INT32_MAX : INT32_MIN;
    f.angle_count = (uint16_t)i;
    assert(MiniFoc_Step(&ctl, &f, &out) == MINI_FOC_OK);
    assert(hypot(out.vd_mv, out.vq_mv) < 8750);
    for (int k = 0; k < 3; ++k) assert(out.ccr[k] >= 511 && out.ccr[k] <= 1289);
  }
}

int main(void)
{
  faults();
  sweep();
  saturation();
  numeric_limits();
  puts("PASS: feedback validation, latching, current limit, sample window and anti-windup");
}
