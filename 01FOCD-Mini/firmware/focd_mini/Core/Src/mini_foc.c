#include "mini_foc.h"
#include "motion_export.h"

/* Full-wave 256-step table: each entry is the old Q15 algorithm at i*256.
 * The repeated final zero supplies the wrap interval at phase 0xffff. */
_Static_assert((-1 >> 1) == -1, "sine interpolation requires arithmetic signed right shift");
static const int16_t sine[257] = {
  0, 804, 1608, 2410, 3212, 4011, 4808, 5602,
  6393, 7179, 7962, 8739, 9512, 10278, 11039, 11793,
  12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530,
  18204, 18868, 19519, 20159, 20787, 21403, 22005, 22594,
  23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790,
  27245, 27683, 28105, 28510, 28898, 29268, 29621, 29956,
  30273, 30571, 30852, 31113, 31356, 31580, 31785, 31971,
  32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757,
  32767, 32757, 32728, 32678, 32609, 32521, 32412, 32285,
  32137, 31971, 31785, 31580, 31356, 31113, 30852, 30571,
  30273, 29956, 29621, 29268, 28898, 28510, 28105, 27683,
  27245, 26790, 26319, 25832, 25329, 24811, 24279, 23731,
  23170, 22594, 22005, 21403, 20787, 20159, 19519, 18868,
  18204, 17530, 16846, 16151, 15446, 14732, 14010, 13279,
  12539, 11793, 11039, 10278, 9512, 8739, 7962, 7179,
  6393, 5602, 4808, 4011, 3212, 2410, 1608, 804,
  0, -804, -1608, -2410, -3212, -4011, -4808, -5602,
  -6393, -7179, -7962, -8739, -9512, -10278, -11039, -11793,
  -12539, -13279, -14010, -14732, -15446, -16151, -16846, -17530,
  -18204, -18868, -19519, -20159, -20787, -21403, -22005, -22594,
  -23170, -23731, -24279, -24811, -25329, -25832, -26319, -26790,
  -27245, -27683, -28105, -28510, -28898, -29268, -29621, -29956,
  -30273, -30571, -30852, -31113, -31356, -31580, -31785, -31971,
  -32137, -32285, -32412, -32521, -32609, -32678, -32728, -32757,
  -32767, -32757, -32728, -32678, -32609, -32521, -32412, -32285,
  -32137, -31971, -31785, -31580, -31356, -31113, -30852, -30571,
  -30273, -29956, -29621, -29268, -28898, -28510, -28105, -27683,
  -27245, -26790, -26319, -25832, -25329, -24811, -24279, -23731,
  -23170, -22594, -22005, -21403, -20787, -20159, -19519, -18868,
  -18204, -17530, -16846, -16151, -15446, -14732, -14010, -13279,
  -12539, -11793, -11039, -10278, -9512, -8739, -7962, -7179,
  -6393, -5602, -4808, -4011, -3212, -2410, -1608, -804,
  0,
};
_Static_assert(sizeof(sine) / sizeof(sine[0]) == 257U, "full-wave table must have 257 entries");

MOTION_FASTCODE int32_t MiniFoc_SinQ15(uint16_t phase)
{
  /* Mirror the old quarter-wave ties: bias 128 above zero, 127 below.
   * |n| < 2^18; the asserted arithmetic shift implements floor(n/256). */
  unsigned i = phase >> 8;
  int32_t n = ((int32_t)sine[i + 1U] - sine[i]) * (int32_t)(phase & 255U)
              + 128 - (phase >> 15);
  return sine[i] + (n >> 8);
}

/* Bounded operands, symmetric rounding for negative currents and voltages. */
static int32_t rounded(int32_t n, int32_t d)
{
  return (n + (n < 0 ? -d/2 : d/2)) / d;
}
/* Exact symmetric rounding for powers of two. Arithmetic shift plus a
 * one-unit negative tie correction replaces signed division's extra fixup. */
static int32_t rounded_shift(int32_t n,unsigned shift)
{
  return (n+(1<<(shift-1U))-(n<0))>>shift;
}

static int32_t clamp(int32_t x, int32_t limit)
{
  return x > limit ? limit : (x < -limit ? -limit : x);
}

static MiniFocResult trip(MiniFoc *ctl, MiniFocResult reason)
{
  ctl->integral_q12[0] = ctl->integral_q12[1] = 0;
  ctl->state = reason;
  return reason;
}

MiniFocResult MiniFoc_Init(MiniFoc *ctl, const MiniFocConfig *cfg)
{
  if (!ctl) return MINI_FOC_CONFIG;
  const MiniFocConfig c = cfg ? *cfg : (MiniFocConfig){0};
  *ctl = (MiniFoc){.state = MINI_FOC_CONFIG};
#ifdef FOCD_MOTION_SERVO
  if(c.max_current_ma>200U || c.max_voltage_mv>400U)return MINI_FOC_CONFIG;
#endif
  /* Numerical bounds, not a motor profile. Never assume a 2804 winding. */
  if (!c.pole_pairs || c.zero_count >= 16384U || (c.direction != 1 && c.direction != -1) ||
      !c.max_delta_count || c.max_delta_count >= 8192U ||
      c.min_bus_mv < 4500U || c.min_bus_mv >= c.max_bus_mv || c.max_bus_mv > 35000U ||
      !c.max_current_ma || c.max_current_ma > 8000U || c.max_residual_ma > c.max_current_ma ||
      !c.max_voltage_mv || c.max_voltage_mv > c.max_bus_mv ||
      !c.guard_ticks || c.guard_ticks >= MINI_FOC_CC4 - MINI_FOC_ADC_TICKS - MINI_FOC_ARR/2U - 1U ||
      !c.kp_q12 || c.kp_q12 > 32768U || !c.ki_step_q12 || c.ki_step_q12 > 4096U)
    return MINI_FOC_CONFIG;
  ctl->cfg = c;
  int32_t top=MINI_FOC_CC4-MINI_FOC_ADC_TICKS-c.guard_ticks;
  if(top>(int32_t)MINI_FOC_COMPARE_MAX)top=MINI_FOC_COMPARE_MAX;
  ctl->pwm_top=(uint16_t)top;
  const int32_t span=2*top-(int32_t)MINI_FOC_ARR-2;
  const int32_t minimum_linear=((int32_t)c.min_bus_mv*span/(int32_t)MINI_FOC_ARR)*18918/32768;
  /* Positive integer operations are monotone in bus. Once the minimum bus
   * covers the configured limit, every validated bus has that same limit. */
  ctl->fixed_voltage_limit=minimum_linear>=c.max_voltage_mv;
  ctl->state = MINI_FOC_OK;
  return MINI_FOC_OK;
}

bool MiniFoc_ResetWindow(MiniFoc *ctl)
{
  if(!ctl || ctl->state!=MINI_FOC_OK)return false;
  ctl->integral_q12[0]=ctl->integral_q12[1]=0;
  ctl->started=false;ctl->input_mode=MINI_FOC_INPUT_NONE;
  return true;
}

static MiniFocResult validate(const MiniFoc *ctl, const MiniFocInput *in,
                              bool mechanical, uint16_t phase)
{
  const MiniFocConfig *c = &ctl->cfg;
  if (!in || !in->valid) return MINI_FOC_FEEDBACK;
  if (mechanical && in->angle_count >= 16384U) return MINI_FOC_ANGLE;
  if (ctl->started)
  {
    if (in->seq - ctl->last_seq != 1U) return MINI_FOC_SEQUENCE;
    if (mechanical)
    {
      unsigned delta = ((unsigned)in->angle_count - ctl->last_count) & 0x3FFFU;
      if (delta > 8192U) delta = 16384U - delta;
      if (delta > c->max_delta_count) return MINI_FOC_ANGLE;
    }
    else
    {
      unsigned delta = ((unsigned)phase - ctl->last_phase) & 0xFFFFU;
      if (delta > 32768U) delta = 65536U - delta;
      if (delta > (unsigned)c->max_delta_count * 4U) return MINI_FOC_ANGLE;
    }
  }
  const int32_t limit = c->max_current_ma;
  if(!in->adc_checked)
  {
    if (in->adc.bus_mv < c->min_bus_mv || in->adc.bus_mv > c->max_bus_mv)
      return MINI_FOC_BUS;
    int32_t sum = 0;
    for (unsigned i = 0; i < 3; ++i)
    {
      int32_t x = in->adc.ma[i];
      if (x < -limit || x > limit) return MINI_FOC_CURRENT;
      sum += x;
    }
    if (sum < -c->max_residual_ma || sum > c->max_residual_ma) return MINI_FOC_RESIDUAL;
  }
  int32_t d = in->id_ref_ma, q = in->iq_ref_ma;
  if (d < -limit || d > limit || q < -limit || q > limit || d*d + q*q > limit*limit)
    return MINI_FOC_REFERENCE;
  return MINI_FOC_OK;
}

/* Only used on saturation. Round magnitude up to keep the vector inside the circle. */
static int32_t norm_ceil(uint64_t squared)
{
  /* Common saturation path: start above sqrt(x), descend to floor with
   * hardware 32-bit division. Preserve the exact ceiling for small vectors. */
  if (squared <= UINT32_MAX)
  {
    uint32_t x = (uint32_t)squared;
    if (!x) return 0;
    /* Near the 400/500 mV ceilings, start with the exact first Newton
     * step from 512. Avoid the extra iterations of a 1024 seed just
     * above 512 mV. The integer ceiling below remains unchanged. */
    uint32_t root = x>=131072U && x<=524288U ? 256U+(x>>10) :
                    1U << ((33U - (unsigned)__builtin_clz(x)) / 2U);
    for (;;)
    {
      uint32_t next = (root + x / root) / 2U;
      /* Integer Newton stays at/above floor(sqrt(x)). Detect that floor
       * by its square and avoid the final confirming division. */
      const uint32_t next_squared=next*next;
      if(next_squared<=x)return (int32_t)(next+(next_squared!=x));
      root = next;
    }
  }
  uint32_t lo = 0, hi = 1U << 19;
  while (hi - lo > 1U)
  {
    uint32_t mid = (lo + hi) / 2U;
    if ((uint64_t)mid * mid < squared) lo = mid;
    else hi = mid;
  }
  return (int32_t)hi;
}

static void regulate(MiniFoc *ctl, const int32_t error[2], int32_t limit,
                     const MiniFocInput *in, MiniFocOutput *out)
{
  const int32_t vd_ff_mv=in->vd_ff_mv;
  int32_t integral[2], v[2];
  for (unsigned i = 0; i < 2; ++i)
  {
    integral[i] = clamp(ctl->integral_q12[i] + error[i] * ctl->cfg.ki_step_q12, limit * 4096);
    v[i] = rounded_shift(error[i] * ctl->cfg.kp_q12 + integral[i], 12);
  }
  const int32_t ff = clamp(vd_ff_mv, limit);
  v[0] += ff;
#ifdef FOCD_MOTION_RECITAL
  /* Apply both components before the existing circular limit and anti-windup. */
  v[1] += in->vq_ff_mv;
#elif defined(FOCD_MOTION_SERVO) && FOCD_SERVO_RIPPLE_MA
  v[1]+=clamp(in->vq_ff_mv,limit);
#endif
#ifdef FOCD_MOTION_SERVO
  /* Servo limits (200 mA per phase, 400 mV) bound both transformed
   * errors below 800 mA, |v| below 7201 mV, and both squares in int32. */
  const int32_t sq=v[0]*v[0]+v[1]*v[1];
  const bool scale=sq>limit*limit;
#else
  const int64_t sq = (int64_t)v[0] * v[0] + (int64_t)v[1] * v[1];
  const bool scale = sq > (int64_t)limit * limit;
#endif
  out->saturated = scale || ff != vd_ff_mv;
  const int32_t norm = scale ? norm_ceil((uint64_t)sq) : 1;
  for (unsigned i = 0; i < 2; ++i)
  {
    /* 电压饱和时仅允许积分回退；母线跌落时旧积分也必须受限。 */
#ifdef FOCD_MOTION_SERVO
    if (!out->saturated || error[i]*v[i]<=0)
#else
    if (!out->saturated || (int64_t)error[i] * v[i] <= 0)
#endif
      ctl->integral_q12[i] = integral[i];
    else
      ctl->integral_q12[i] = clamp(ctl->integral_q12[i], limit * 4096);
    /* Under Init bounds, |error| < 28000 mA, Kp <= 8 and limit < 8750 mV.
     * (28000 * 8 + 2 * 8750) * 8750 fits int32_t, including feedforward. */
    if (scale) v[i] = v[i] * limit / norm;
  }
  out->vd_mv = v[0];
  out->vq_mv = v[1];
}

/* Centered SVPWM via min/max common-mode injection. Preserve line voltages. */
static bool modulate(int32_t alpha, int32_t beta, int32_t bus, int32_t top,
                     uint16_t ccr[3])
{
  const int32_t root3_beta = rounded_shift(beta * 56756, 15);
  const int32_t v[3] = {alpha, rounded_shift(-alpha + root3_beta, 1),
                        rounded_shift(-alpha - root3_beta, 1)};
  int32_t high = v[0], low = v[0];
  for (unsigned i = 1; i < 3; ++i)
  {
    if (v[i] > high) high = v[i];
    if (v[i] < low) low = v[i];
  }
  for (unsigned i = 0; i < 3; ++i)
  {
    int32_t ticks = (int32_t)MINI_FOC_ARR/2 +
                    rounded((2*v[i] - high - low) * (int32_t)MINI_FOC_ARR, 2*bus);
    if (ticks < (int32_t)MINI_FOC_ARR - top || ticks > top) return false;
    ccr[i] = (uint16_t)ticks;
  }
  return true;
}

static MiniFocResult mode_check(MiniFoc *ctl, MiniFocInputMode mode)
{
  if (ctl->state != MINI_FOC_OK) return ctl->state;
  if (ctl->input_mode != MINI_FOC_INPUT_NONE && ctl->input_mode != mode)
    return trip(ctl, MINI_FOC_CONFIG);
  return MINI_FOC_OK;
}

static MOTION_FASTCODE MiniFocResult calculate(MiniFoc *ctl, const MiniFocInput *in,
                               MiniFocOutput *out, uint16_t phase,
                               bool mechanical, bool voltage, int32_t vd, int32_t vq)
{
  if (!ctl) return MINI_FOC_CONFIG;
  if (ctl->state != MINI_FOC_OK) return ctl->state;
  if (!out) return trip(ctl, MINI_FOC_FEEDBACK);
  MiniFocResult result = validate(ctl, in, mechanical, phase);
  if (result != MINI_FOC_OK) return trip(ctl, result);

  const MiniFocConfig *c = &ctl->cfg;
  MiniFocOutput *next=out;
  next->saturated=false; /* Wrappers clear the output on every error. */
  if (mechanical)
  {
    const int32_t angle = ((int32_t)in->angle_count - c->zero_count) * c->direction;
    phase = (uint16_t)(angle * c->pole_pairs * 4);
  }
  next->phase = phase;
  int32_t s,co;
#ifdef FOCD_MOTION_RECITAL
  if(ctl->started && next->phase==ctl->transform_phase)
#else
  if(ctl->started && next->phase==ctl->last_phase)
#endif
  {s=ctl->sine_q15;co=ctl->cosine_q15;}
  else
  {s=MiniFoc_SinQ15(next->phase);co=MiniFoc_SinQ15((uint16_t)(next->phase+16384U));}
  const int32_t *i = in->adc.ma;
  /* Amplitude-invariant Clarke, removing any residual zero-sequence current. */
  const int32_t alpha = rounded(2*i[0] - i[1] - i[2], 3);
  const int32_t beta = rounded_shift((i[1] - i[2]) * 18919, 15);
  next->id_ma = rounded_shift(alpha*co + beta*s, 15);
  next->iq_ma = rounded_shift(beta*co - alpha*s, 15);

  /* 假定 CC4 在下数时触发，保留三通道采样、转换及额外保护时间。 */
  const int32_t bus = (int32_t)in->adc.bus_mv;
  const int32_t top=ctl->pwm_top;
  int32_t limit=c->max_voltage_mv;
  if(!ctl->fixed_voltage_limit)
  {
    const int32_t span=2*top-(int32_t)MINI_FOC_ARR-2;
    const int32_t linear_mv=(bus*span/(int32_t)MINI_FOC_ARR)*18918/32768;
    if(linear_mv<limit)limit=linear_mv;
  }
  if (voltage)
  {
    if (vd > c->max_voltage_mv || vd < -(int32_t)c->max_voltage_mv ||
        vq > c->max_voltage_mv || vq < -(int32_t)c->max_voltage_mv)
      return trip(ctl, MINI_FOC_REFERENCE);
    /* Init bounds voltage to 35000 mV. Each square fits int32 and their
     * unsigned sum fits uint32, preserving exact validation on Cortex-M3. */
    const uint32_t voltage_squared=(uint32_t)(vd*vd)+(uint32_t)(vq*vq);
    if (voltage_squared>(uint32_t)c->max_voltage_mv*c->max_voltage_mv)
      return trip(ctl, MINI_FOC_REFERENCE);
    if (voltage_squared>(uint32_t)limit*(uint32_t)limit)
      return trip(ctl, MINI_FOC_WINDOW);
    ctl->integral_q12[0] = ctl->integral_q12[1] = 0;
    next->vd_mv = vd;
    next->vq_mv = vq;
  }
  else
  {
    const int32_t error[2] = {in->id_ref_ma - next->id_ma, in->iq_ref_ma - next->iq_ma};
    regulate(ctl, error, limit, in, next);
  }
  const int32_t va = rounded_shift(next->vd_mv*co - next->vq_mv*s, 15);
  const int32_t vb = rounded_shift(next->vd_mv*s + next->vq_mv*co, 15);
  if (!modulate(va, vb, bus, top, next->ccr)) return trip(ctl, MINI_FOC_WINDOW);
  ctl->last_seq = in->seq;
  ctl->last_count = in->angle_count;
  ctl->last_phase = next->phase;
#ifdef FOCD_MOTION_RECITAL
  ctl->transform_phase=next->phase;
#endif
  ctl->sine_q15=(int16_t)s;ctl->cosine_q15=(int16_t)co;
  ctl->started = true;
  ctl->input_mode = mechanical ? MINI_FOC_INPUT_MECHANICAL :
                    (voltage ? MINI_FOC_INPUT_VOLTAGE : MINI_FOC_INPUT_ELECTRICAL);
  return MINI_FOC_OK;
}

MiniFocResult MiniFoc_Step(MiniFoc *ctl, const MiniFocInput *in, MiniFocOutput *out)
{
  MiniFocResult rc = ctl ? mode_check(ctl, MINI_FOC_INPUT_MECHANICAL) : MINI_FOC_CONFIG;
  if (rc == MINI_FOC_OK) rc = calculate(ctl, in, out, 0, true, false, 0, 0);
  if (rc != MINI_FOC_OK && out) *out = (MiniFocOutput){0};
  return rc;
}

MiniFocResult MiniFoc_StepElectrical(MiniFoc *ctl, const MiniFocInput *in,
                                     uint16_t phase, MiniFocOutput *out)
{
  MiniFocResult rc = ctl ? mode_check(ctl, MINI_FOC_INPUT_ELECTRICAL) : MINI_FOC_CONFIG;
  if (rc == MINI_FOC_OK) rc = calculate(ctl, in, out, phase, false, false, 0, 0);
  if (rc != MINI_FOC_OK && out) *out = (MiniFocOutput){0};
  return rc;
}

MiniFocResult MiniFoc_VoltageElectrical(MiniFoc *ctl, const MiniFocInput *in,
                                        uint16_t phase, int32_t vd, int32_t vq,
                                        MiniFocOutput *out)
{
  MiniFocResult rc = ctl ? mode_check(ctl, MINI_FOC_INPUT_VOLTAGE) : MINI_FOC_CONFIG;
  if (rc == MINI_FOC_OK) rc = calculate(ctl, in, out, phase, false, true, vd, vq);
  if (rc != MINI_FOC_OK && out) *out = (MiniFocOutput){0};
  return rc;
}
