#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "model_config.h"

/* Independent copy of the pre-fast-path quarter-wave interpolation. */
static const int16_t reference_quarter[65] = {
  0, 804, 1608, 2410, 3212, 4011, 4808, 5602,
  6393, 7179, 7962, 8739, 9512, 10278, 11039, 11793,
  12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530,
  18204, 18868, 19519, 20159, 20787, 21403, 22005, 22594,
  23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790,
  27245, 27683, 28105, 28510, 28898, 29268, 29621, 29956,
  30273, 30571, 30852, 31113, 31356, 31580, 31785, 31971,
  32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757,
  32767,
};

static int32_t reference_sine(uint16_t phase)
{
  unsigned x = phase & 0x3FFFU;
  if (phase & 0x4000U) x = 16384U - x;
  unsigned i = x >> 8;
  int32_t value = reference_quarter[i];
  if (i < 64U)
    value += ((reference_quarter[i + 1U] - value) * (int32_t)(x & 255U) + 128) / 256;
  return (phase & 0x8000U) ? -value : value;
}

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
    assert(MiniFoc_SinQ15((uint16_t)i) == reference_sine((uint16_t)i));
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

static void cached_window_equivalence(void)
{
  const unsigned guards[]={1,90,200,
    MINI_FOC_CC4-MINI_FOC_ADC_TICKS-MINI_FOC_ARR/2U-2U},volts[]={50,400,30000};
  const unsigned buses[]={4500,4501,6900,8400,34999,35000};
  for(unsigned g=0;g<4;g++)for(unsigned v=0;v<3;v++)
  {
    MiniFocConfig c=model_config;c.min_bus_mv=4500;c.max_bus_mv=35000;
    c.guard_ticks=(uint16_t)guards[g];c.max_voltage_mv=(uint16_t)volts[v];
    int top=MINI_FOC_CC4-MINI_FOC_ADC_TICKS-c.guard_ticks;
    if(top>(int)MINI_FOC_COMPARE_MAX)top=MINI_FOC_COMPARE_MAX;
    int span=2*top-MINI_FOC_ARR-2;
    int minimum=((int)c.min_bus_mv*span/MINI_FOC_ARR)*18918/32768;
    for(unsigned b=0;b<6;b++)
    {
      MiniFoc ctl;MiniFocOutput out;MiniFocInput f=input();
      f.adc.bus_mv=buses[b];f.id_ref_ma=f.iq_ref_ma=0;
      f.adc.ma[0]=f.adc.ma[1]=f.adc.ma[2]=0;
      int limit=((int)buses[b]*span/MINI_FOC_ARR)*18918/32768;
      if(limit>c.max_voltage_mv)limit=c.max_voltage_mv;
      assert(MiniFoc_Init(&ctl,&c)==MINI_FOC_OK);
      assert(ctl.pwm_top==top&&ctl.fixed_voltage_limit==(minimum>=c.max_voltage_mv));
      assert(MiniFoc_VoltageElectrical(&ctl,&f,0,limit,0,&out)==MINI_FOC_OK);
      assert(out.vd_mv==limit);
      assert(MiniFoc_Init(&ctl,&c)==MINI_FOC_OK);
      assert(MiniFoc_VoltageElectrical(&ctl,&f,0,limit+1,0,&out)==
             (limit==c.max_voltage_mv?MINI_FOC_REFERENCE:MINI_FOC_WINDOW));
    }
  }
}
int main(void)
{
  /* Runtime's admitted ADC path must preserve the original numerical output. */
  for(unsigned phase=0;phase<65536U;phase+=257U)
  {
    MiniFoc a,b;MiniFocOutput x,y;MiniFocInput f=input();
    f.adc.ma[0]=(int32_t)(phase%9U)-4;f.adc.ma[1]=-f.adc.ma[0];
    assert(MiniFoc_Init(&a,&model_config)==MINI_FOC_OK);
    assert(MiniFoc_Init(&b,&model_config)==MINI_FOC_OK);
    assert(MiniFoc_StepElectrical(&a,&f,(uint16_t)phase,&x)==MINI_FOC_OK);
    f.adc_checked=true;
    assert(MiniFoc_StepElectrical(&b,&f,(uint16_t)phase,&y)==MINI_FOC_OK);
    for(unsigned k=0;k<3;k++)assert(x.ccr[k]==y.ccr[k]);
    assert(x.id_ma==y.id_ma&&x.iq_ma==y.iq_ma&&x.vd_mv==y.vd_mv&&x.vq_mv==y.vq_mv);
    f.seq=2;
    assert(MiniFoc_StepElectrical(&b,&f,(uint16_t)phase,&y)==MINI_FOC_SEQUENCE);
  }
  faults();
  sweep();
  saturation();
  numeric_limits();
  cached_window_equivalence();
  puts("PASS: feedback validation, latching, current limit, sample window and anti-windup");
}
