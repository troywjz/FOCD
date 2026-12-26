#include "rl_plant.h"

#include <math.h>
#include <string.h>

static const uint16_t bias[3] = {2046, 2051, 2049};
static const double adc_full_scale = 4095.0;
static const double vdda_mv = 3300.0;
static const double current_gain_mv_per_ma = 0.300;
static const double bus_divider = 13.0;

static bool finite_state(const RlPlant *p)
{
  if (!isfinite(p->decay) || !isfinite(p->r_ohm) || p->r_ohm <= 0.0 ||
      p->decay < 0.0 || p->decay > 1.0)
    return false;
  for (unsigned k = 0; k < 3; ++k)
    if (!isfinite(p->ma[k]) || !isfinite(p->pending_mv[k])) return false;
  return true;
}

/* Quantize a sensor voltage; a value beyond either ADC rail is a fault. */
static bool quantize(double count, uint16_t *out)
{
  if (!isfinite(count) || count < -0.5 || count > adc_full_scale + 0.5)
    return false;
  long rounded = lround(count);
  if (rounded < 0 || rounded > 4095) return false;
  *out = (uint16_t)rounded;
  return true;
}

bool RlPlant_Init(RlPlant *p, double ohm, double henry, uint32_t bus_mv)
{
  if (!p || !isfinite(ohm) || !isfinite(henry) || ohm <= 0.0 || henry <= 0.0 ||
      bus_mv == 0)
    return false;

  double decay = exp(-ohm / (MINI_FOC_HZ * henry));
  if (!isfinite(decay) || decay < 0.0 || decay > 1.0 ||
      !isfinite(bus_mv * adc_full_scale / (vdda_mv * bus_divider)) ||
      bus_mv * adc_full_scale / (vdda_mv * bus_divider) > adc_full_scale + 0.5)
    return false;

  RlPlant initialized = {0};
  initialized.decay = decay;
  initialized.r_ohm = ohm;
  initialized.bus_mv = bus_mv;
  *p = initialized;
  return true;
}

bool RlPlant_Sample(const RlPlant *p, uint16_t adc[4])
{
  if (!p || !adc || !finite_state(p)) return false;

  uint16_t raw[4];
  for (unsigned k = 0; k < 3; ++k) {
    /* Keep the legacy 0.300 V/A, 3.3 V, 12-bit conversion expression. */
    double count = bias[k] + p->ma[k] * current_gain_mv_per_ma * adc_full_scale / vdda_mv;
    if (!quantize(count, &raw[k])) return false;
  }
  if (!quantize(p->bus_mv * adc_full_scale / (vdda_mv * bus_divider), &raw[3]))
    return false;

  memcpy(adc, raw, sizeof raw);
  return true;
}

bool RlPlant_Advance(RlPlant *p, const uint16_t ccr[3])
{
  if (!p || !ccr || !finite_state(p)) return false;
  for (unsigned k = 0; k < 3; ++k)
    if (ccr[k] > MINI_FOC_ARR) return false;

  const double mean = (ccr[0] + ccr[1] + ccr[2]) / 3.0;
  double next_ma[3], next_pending_mv[3];
  for (unsigned k = 0; k < 3; ++k) {
    /* Apply prior-period voltage, then queue this period's centered PWM. */
    next_ma[k] = p->decay*p->ma[k] + (1.0-p->decay)*p->pending_mv[k]/p->r_ohm;
    next_pending_mv[k] = (ccr[k]-mean)*p->bus_mv/MINI_FOC_ARR;
    if (!isfinite(next_ma[k]) || !isfinite(next_pending_mv[k])) return false;
  }
  memcpy(p->ma, next_ma, sizeof next_ma);
  memcpy(p->pending_mv, next_pending_mv, sizeof next_pending_mv);
  return true;
}
