/* Offline only. R, L, KV and pole count come from the motor description.
 * Inertia, friction, KV convention and gains are illustrative hypotheses.
 * No fitted parameters are transferred to the board. */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "start_profile.h"
#include "mini_foc.h"
#include "mini_recital.h"
#include "rl_plant.h"

static const double tau = 6.283185307179586;
static const double rate = MINI_FOC_HZ;

static int error_counts(uint16_t target, uint16_t measured)
{
  int diff = (uint16_t)(target-measured);
  return diff >= 32768 ? diff-65536 : diff;
}

static void run(double inertia, double friction, int direction, bool locked)
{
  const double pairs = RECITAL_POLE_PAIRS;
  const double ke = 60.0/(tau*320.0*sqrt(3.0)); /* assume line-to-line peak */
  const double kt = 1.5*ke;
  const MiniFocConfig profile = {
    .pole_pairs = RECITAL_POLE_PAIRS, .direction = 1, .max_delta_count = 16,
    .min_bus_mv = 6900, .max_bus_mv = 8400, .max_current_ma = 120,
    .max_residual_ma = 30, .max_voltage_mv = 300, .guard_ticks = 90,
    .kp_q12 = 2458, .ki_step_q12 = 512
  };
  const MiniAdcConfig sensor = {.vdda_mv=3300, .gain_mv_per_a=300,
                               .zero={2046,2051,2049}, .polarity=1};
  StartProfileConfig plan = {100, 250, 131072, 163840, 546134, 2, direction, 8192};
  StartProfile p;
  MiniFoc foc;
  RlPlant load;
  assert(MiniFoc_Init(&foc,&profile) == MINI_FOC_OK);
  assert(RlPlant_Init(&load,2.5,280e-6,7580));
  assert(StartProfile_Init(&p,&plan) == START_PROFILE_OK);
  const double origin = tau*0.97;
  double q = origin, omega = 0;
  uint16_t enc = (uint16_t)lround(q*16384/tau) & 0x3fff;
  uint16_t initial = (uint16_t)(enc*4U*RECITAL_POLE_PAIRS);
  StartProfilePrerequisites ok = {true,true,true,true,true,initial};
  assert(StartProfile_Start(&p,0,initial,&ok)==START_PROFILE_OK);
  int iq = 0, peak = 0, max_error = 0;
  double filtered_speed = 0;
  uint16_t last_enc = enc;
  for (unsigned n = 0; n < 3U*MINI_FOC_HZ; ++n)
  {
    enc = (uint16_t)lround(q*16384/tau) & 0x3fff;
    if (n%20U == 0 && n)
    {
      ok.measured_phase = (uint16_t)(enc*4U*RECITAL_POLE_PAIRS);
      StartProfileOutput request;
      StartProfileResult status = StartProfile_Step(&p,n/20U,&ok,&request);
      if (status != START_PROFILE_OK)
      {
        assert(locked && status==START_PROFILE_TRACKING && !request.valid);
        printf("locked: tracking stop at %u ms\n",n/20U);
        return;
      }
      if (request.done) break;
      assert(request.valid);
      int e = error_counts(request.phase_cmd,ok.measured_phase);
      if (abs(e)>max_error) max_error=abs(e);
      double dpos = error_counts((uint16_t)(enc*4U),(uint16_t)(last_enc*4U))*tau/65536;
      filtered_speed += 0.12*(dpos*1000-filtered_speed);
      last_enc = enc;
      iq = (int)lround(800*e*tau/(65536*pairs) - 22*filtered_speed);
      if (iq>60) iq=60;
      if (iq< -60) iq=-60;
    }
    uint16_t adc[4];
    assert(RlPlant_Sample(&load,adc));
    MiniFocInput in = {.seq=n,.valid=true,.angle_count=enc,.iq_ref_ma=iq};
    assert(MiniAdc_Convert(&sensor,adc,&in.adc)==MINI_ADC_OK);
    MiniFocOutput out;
    assert(MiniFoc_Step(&foc,&in,&out)==MINI_FOC_OK);
    if (abs(out.iq_ma)>peak) peak=abs(out.iq_ma);
    double angle = pairs*q;
    for (unsigned k=0; k<3; ++k)
      load.pending_mv[k] += 1000*ke*omega*sin(angle - k*tau/3);
    assert(RlPlant_Advance(&load,out.ccr));
    double i_q = (-load.ma[0]*sin(angle) +
                  (load.ma[1]-load.ma[2])*cos(angle)/sqrt(3.0))/1000;
    if (!locked)
    {
      double free_speed = omega + (kt*i_q - 0.00002*omega)/(rate*inertia);
      double loss = friction/(rate*inertia);
      omega = copysign(fmax(0.0,fabs(free_speed)-loss),free_speed);
      q += omega/rate;
    }
  }
  double degrees = (q-origin)*360/tau;
  printf("assumed J=%.2g, friction=%.2g: travel %.3f deg, peak iq %d mA, max electrical error %.2f deg\n",
         inertia,friction,degrees,peak,max_error*360.0/65536);
  assert(!locked && p.done && peak <= 75 && fabs(degrees-direction*720/pairs) < 3.0);
}

int main(void)
{
  run(5e-6,1e-4,1,false);
  run(1.5e-5,3e-4,-1,false);
  run(5e-6,1e-4,1,true);
}
