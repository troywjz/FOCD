#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "mini_foc.h"

static const MiniFocConfig cfg = {
  .zero_count = 1000, .pole_pairs = 7, .direction = 1, .max_delta_count = 128,
  .min_bus_mv = 8000, .max_bus_mv = 17000, .max_current_ma = 900,
  .max_residual_ma = 20, .max_voltage_mv = 2300, .guard_ticks = 20,
  .kp_q12 = 1024, .ki_step_q12 = 128
};

static MiniFocInput sample(uint32_t seq)
{
  MiniFocInput in = {.seq = seq, .valid = true, .angle_count = 1000,
                     .adc.bus_mv = 12000};
  return in;
}

static void init(MiniFoc *ctl) { assert(MiniFoc_Init(ctl, &cfg) == MINI_FOC_OK); }

static void mechanical_equivalence(void)
{
  MiniFoc a, b;
  MiniFocOutput x, y;
  MiniFocInput in = sample(4);
  in.adc.ma[0] = 101; in.adc.ma[1] = -49; in.adc.ma[2] = -52;
  in.id_ref_ma = 100; in.iq_ref_ma = -100;
  init(&a); init(&b);
  assert(MiniFoc_Step(&a, &in, &x) == MINI_FOC_OK);
  assert(MiniFoc_StepElectrical(&b, &in, 0, &y) == MINI_FOC_OK);
  assert(x.phase == 0 && y.phase == 0);
  assert(x.id_ma == y.id_ma && x.iq_ma == y.iq_ma && x.vd_mv == y.vd_mv && x.vq_mv == y.vq_mv);
  for (unsigned i = 0; i < 3; ++i) assert(x.ccr[i] == y.ccr[i]);
}

static void commanded_phase(void)
{
  MiniFoc ctl;
  MiniFocOutput out;
  MiniFocInput in = sample(0);
  init(&ctl);
  for (unsigned phase = 0; phase < 65536; ++phase)
  {
    in.seq = phase;
    in.angle_count = UINT16_MAX; /* Ignored in commanded-frame mode. */
    assert(MiniFoc_StepElectrical(&ctl, &in, (uint16_t)phase, &out) == MINI_FOC_OK);
    assert(out.phase == (uint16_t)phase);
  }
  init(&ctl); in = sample(0);
  assert(MiniFoc_StepElectrical(&ctl, &in, 0, &out) == MINI_FOC_OK);
  in.seq = 1;
  assert(MiniFoc_StepElectrical(&ctl, &in, 513, &out) == MINI_FOC_ANGLE);
}

static void signed_currents(void)
{
  MiniFoc ctl;
  MiniFocOutput out;
  MiniFocInput in = sample(0);
  init(&ctl);
  in.adc.ma[0] = 300; in.adc.ma[1] = -100; in.adc.ma[2] = -200;
  assert(MiniFoc_StepElectrical(&ctl, &in, 1234, &out) == MINI_FOC_OK);
  in.seq = 1;
  in.adc.ma[0] = -300; in.adc.ma[1] = 100; in.adc.ma[2] = 200;
  assert(MiniFoc_StepElectrical(&ctl, &in, 1235, &out) == MINI_FOC_OK);
  assert(out.phase == 1235);
}

static void voltage_patterns(void)
{
  MiniFoc ctl;
  MiniFocOutput out;
  MiniFocInput in = sample(0);
  MiniFocConfig wide = cfg;
  wide.max_delta_count = 8191;
  assert(MiniFoc_Init(&ctl, &wide) == MINI_FOC_OK);
  assert(MiniFoc_VoltageElectrical(&ctl, &in, 0, 1000, 0, &out) == MINI_FOC_OK);
  assert(out.phase == 0 && out.vd_mv == 1000 && out.vq_mv == 0);
  assert(out.ccr[0] > out.ccr[1] && out.ccr[0] > out.ccr[2]);
  /* Walk all six sectors; centered common-mode keeps the CCR sum at 3*ARR/2. */
  assert(MiniFoc_Init(&ctl, &wide) == MINI_FOC_OK);
  for (unsigned sector = 0; sector < 6; ++sector)
  {
    const uint16_t phase = (uint16_t)(sector * 10923U);
    in.seq = sector;
    assert(MiniFoc_VoltageElectrical(&ctl, &in, phase, 0, 1000, &out) == MINI_FOC_OK);
    unsigned sum = out.ccr[0] + out.ccr[1] + out.ccr[2];
    assert(sum >= 2698 && sum <= 2702);
    for (unsigned i = 0; i < 3; ++i) assert(out.ccr[i] >= 600 && out.ccr[i] <= 1200);
  }
  init(&ctl); in = sample(0);
  assert(MiniFoc_VoltageElectrical(&ctl, &in, 0, 2301, 0, &out) == MINI_FOC_REFERENCE);
  init(&ctl);
  assert(MiniFoc_VoltageElectrical(&ctl, &in, 0, 2000, 2000, &out) == MINI_FOC_REFERENCE);
  wide.max_voltage_mv = 3000;
  assert(MiniFoc_Init(&ctl, &wide) == MINI_FOC_OK);
  assert(MiniFoc_VoltageElectrical(&ctl, &in, 0, 2900, 0, &out) == MINI_FOC_WINDOW);
  assert(out.ccr[0] == 0 && out.ccr[1] == 0 && out.ccr[2] == 0);
}

static void protected_inputs_and_modes(void)
{
  MiniFoc ctl;
  MiniFocOutput out;
  MiniFocInput in = sample(0);
  init(&ctl); in.valid = false;
  assert(MiniFoc_StepElectrical(&ctl, &in, 0, &out) == MINI_FOC_FEEDBACK);
  init(&ctl); in = sample(0); in.adc.bus_mv = 0;
  assert(MiniFoc_StepElectrical(&ctl, &in, 0, &out) == MINI_FOC_BUS);
  init(&ctl); in = sample(0); in.adc.ma[0] = 901;
  assert(MiniFoc_StepElectrical(&ctl, &in, 0, &out) == MINI_FOC_CURRENT);
  init(&ctl); in = sample(0); in.adc.ma[0] = 21;
  assert(MiniFoc_StepElectrical(&ctl, &in, 0, &out) == MINI_FOC_RESIDUAL);
  init(&ctl); in = sample(0); in.iq_ref_ma = 901;
  assert(MiniFoc_StepElectrical(&ctl, &in, 0, &out) == MINI_FOC_REFERENCE);
  init(&ctl); in = sample(0);
  assert(MiniFoc_StepElectrical(&ctl, &in, 0, &out) == MINI_FOC_OK);
  in.seq = 2;
  assert(MiniFoc_StepElectrical(&ctl, &in, 1, &out) == MINI_FOC_SEQUENCE);
  init(&ctl); in = sample(0);
  assert(MiniFoc_StepElectrical(&ctl, &in, 0, &out) == MINI_FOC_OK);
  in.seq = 1;
  assert(MiniFoc_Step(&ctl, &in, &out) == MINI_FOC_CONFIG);
  init(&ctl); in = sample(0);
  assert(MiniFoc_VoltageElectrical(&ctl, &in, 0, 0, 0, &out) == MINI_FOC_OK);
  in.seq = 1;
  assert(MiniFoc_StepElectrical(&ctl, &in, 0, &out) == MINI_FOC_CONFIG);
  init(&ctl); in = sample(0);
  assert(MiniFoc_Step(&ctl, &in, &out) == MINI_FOC_OK);
  in.seq = 1;
  assert(MiniFoc_VoltageElectrical(&ctl, &in, 0, 0, 0, &out) == MINI_FOC_CONFIG);
  assert(MiniFoc_StepElectrical(NULL, &in, 0, &out) == MINI_FOC_CONFIG);
  init(&ctl);
  assert(MiniFoc_StepElectrical(&ctl, NULL, 0, &out) == MINI_FOC_FEEDBACK);
  init(&ctl);
  assert(MiniFoc_StepElectrical(&ctl, &in, 0, NULL) == MINI_FOC_FEEDBACK);
  init(&ctl);
  assert(MiniFoc_VoltageElectrical(&ctl, NULL, 0, 0, 0, &out) == MINI_FOC_FEEDBACK);
  init(&ctl);
  assert(MiniFoc_VoltageElectrical(&ctl, &in, 0, 0, 0, NULL) == MINI_FOC_FEEDBACK);
}

int main(void)
{
  MiniFoc reset;
  init(&reset);
  reset.started=true;reset.input_mode=MINI_FOC_INPUT_ELECTRICAL;
  reset.integral_q12[0]=123;reset.integral_q12[1]=-456;
  const uint16_t bus_limit=reset.cfg.max_bus_mv;
  assert(MiniFoc_ResetWindow(&reset));
  assert(!reset.started && reset.input_mode==MINI_FOC_INPUT_NONE);
  assert(!reset.integral_q12[0] && !reset.integral_q12[1] && reset.cfg.max_bus_mv==bus_limit);
  reset.state=MINI_FOC_CURRENT;
  assert(!MiniFoc_ResetWindow(&reset) && reset.state==MINI_FOC_CURRENT);
  assert(!MiniFoc_ResetWindow(NULL));
  mechanical_equivalence();
  commanded_phase();
  signed_currents();
  voltage_patterns();
  protected_inputs_and_modes();
  puts("PASS: commanded phase, bounded voltage probe, validation and session mode lock");
}


