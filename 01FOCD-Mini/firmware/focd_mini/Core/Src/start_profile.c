#include "start_profile.h"

#include <string.h>

static bool prerequisites_ok(const StartProfilePrerequisites *r)
{
  return r && r->calibration_valid && r->feedback_valid && r->direction_valid &&
         r->fault_clear && r->initial_phase_known;
}

static void latch(StartProfile *p, StartProfileResult result)
{
  p->fault_latched = true;
  p->state = START_PROFILE_FAULT;
  p->result = result;
  p->started = false;
  p->done = false;
}

static uint32_t isqrt_u64(uint64_t n)
{
  uint64_t bit = (uint64_t)1U << 62;
  uint64_t root = 0;
  while (bit > n) bit >>= 2;
  while (bit)
  {
    if (n >= root + bit)
    {
      n -= root + bit;
      root = (root >> 1) + bit;
    }
    else root >>= 1;
    bit >>= 2;
  }
  return (uint32_t)root;
}

StartProfileResult StartProfile_Init(StartProfile *p, const StartProfileConfig *cfg)
{
  if (!p) return START_PROFILE_BAD_CONFIG;
  StartProfileConfig requested = cfg ? *cfg : (StartProfileConfig){0};
  memset(p, 0, sizeof(*p));
  cfg = &requested;
  if (cfg->align_ms == 0 || cfg->exit_ms == 0 || cfg->travel_counts == 0 ||
      cfg->max_speed_counts_s == 0 || cfg->accel_counts_s2 == 0 || cfg->max_gap_ms == 0 ||
      cfg->travel_counts > 16U*65536U || (cfg->direction != 1 && cfg->direction != -1) ||
      !cfg->max_error || cfg->max_error >= 16384U ||
      (uint64_t)cfg->max_speed_counts_s * cfg->max_gap_ms >= 16384000U)
  {
    p->state = START_PROFILE_FAULT;
    p->result = START_PROFILE_BAD_CONFIG;
    p->fault_latched = true;
    return p->result;
  }
  /* q(s) = 3s^2-2s^3. Max |q'|=1.5 and max |q''|=6. Size the
   * motion once so both limits hold, using milliseconds and electrical counts.
   * Computing absolute position avoids per-tick truncation or forced steps. */
  uint64_t speed_ms = (1500ULL*cfg->travel_counts + cfg->max_speed_counts_s-1) /
                      cfg->max_speed_counts_s;
  uint64_t ms2 = (6000000ULL*cfg->travel_counts + cfg->accel_counts_s2-1) / cfg->accel_counts_s2;
  uint64_t accel_ms = isqrt_u64(ms2);
  if (accel_ms * accel_ms < ms2) ++accel_ms;
  uint64_t duration = speed_ms > accel_ms ? speed_ms : accel_ms;
  if (duration > 60000U || duration < 2U)
  { latch(p, START_PROFILE_BAD_CONFIG); return p->result; }
  p->run_ms = (uint32_t)duration;
  p->cfg = *cfg;
  p->state = START_PROFILE_IDLE;
  p->result = START_PROFILE_OK;
  p->initialized = true;
  return p->result;
}

StartProfileResult StartProfile_Start(StartProfile *p, uint32_t now_ms,
                                      uint16_t calibrated_phase,
                                      const StartProfilePrerequisites *ready)
{
  if (!p || !p->initialized || p->fault_latched) return START_PROFILE_PRECONDITION;
  if (p->started || p->done || !prerequisites_ok(ready))
  {
    latch(p, START_PROFILE_PRECONDITION);
    return p->result;
  }
  p->initial_phase = calibrated_phase;
  p->last_ms = now_ms;
  p->state_since_ms = now_ms;
  p->traveled_counts = 0;
  p->done = false;
  p->started = true;
  p->state = START_PROFILE_ALIGN;
  p->result = START_PROFILE_OK;
  return p->result;
}

StartProfileResult StartProfile_Step(StartProfile *p, uint32_t now_ms,
                                     const StartProfilePrerequisites *ready,
                                     StartProfileOutput *out)
{
  if (!out) return START_PROFILE_PRECONDITION;
  memset(out, 0, sizeof(*out));
  if (!p) return out->result = START_PROFILE_PRECONDITION;
  out->state = p->state;
  out->result = p->result;
  if (!p->initialized || p->fault_latched || !p->started)
  {
    out->valid = false;
    out->done = p->done;
    if (!p->initialized || (!p->started && !p->done && !p->fault_latched))
      return out->result = START_PROFILE_PRECONDITION;
    return p->result;
  }
  if (!prerequisites_ok(ready))
  {
    latch(p, START_PROFILE_PRECONDITION);
    out->state = p->state;
    out->result = p->result;
    return p->result;
  }

  uint32_t dt = now_ms - p->last_ms; /* unsigned subtraction handles ms wrap */
  if (dt == 0 || dt > p->cfg.max_gap_ms)
  {
    latch(p, START_PROFILE_BAD_TIME);
    out->state = p->state;
    out->result = p->result;
    return p->result;
  }
  p->last_ms = now_ms;

  if (p->state == START_PROFILE_ALIGN)
  {
    if ((uint32_t)(now_ms - p->state_since_ms) >= p->cfg.align_ms)
    {
      p->state = START_PROFILE_RUN;
      p->state_since_ms = now_ms;
    }
  }
  else if (p->state == START_PROFILE_RUN)
  {
    uint32_t t = now_ms - p->state_since_ms;
    if (t >= p->run_ms)
    {
      p->traveled_counts = p->cfg.travel_counts;
      p->state = START_PROFILE_EXIT;
      p->state_since_ms = now_ms;
    }
    else
    {
      const uint64_t one = 1ULL << 30;
      uint64_t x = ((uint64_t)t << 30) / p->run_ms;
      uint64_t q = (((x*x) >> 30) * (3*one-2*x)) >> 30;
      p->traveled_counts = (uint32_t)((q*p->cfg.travel_counts + one/2) >> 30);
    }
  }
  else if (p->state == START_PROFILE_EXIT &&
           (uint32_t)(now_ms - p->state_since_ms) >= p->cfg.exit_ms)
  {
    p->done = true;
    p->started = false;
  }

  int32_t offset = (int32_t)p->traveled_counts * p->cfg.direction;
  out->phase_cmd = (uint16_t)(p->initial_phase + offset);
  uint32_t err = (uint16_t)(out->phase_cmd - ready->measured_phase);
  if (err > 32768U) err = 65536U-err;
  if (err > p->cfg.max_error)
  {
    latch(p, START_PROFILE_TRACKING);
    out->phase_cmd = 0;
    out->state = p->state;
    return out->result = p->result;
  }
  out->state = p->state;
  out->result = p->result;
  out->valid = !p->done;
  out->done = p->done;
  return p->result;
}

void StartProfile_Stop(StartProfile *p)
{
  if (p && p->initialized) latch(p, START_PROFILE_STOPPED);
}
