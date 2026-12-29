#undef NDEBUG
#include <assert.h>
#include <stdint.h>
#include "motion_commission.h"

static MotionCommission fixture(void)
{
  MotionCommission p={.version=1,.verified=127,.vdda_mv=3250,.gain_mv_a=300,
    .zero_u=2073,.zero_v=2071,.zero_w=2074,.pole_pairs=7,.electrical_zero=222,
    .encoder_direction=1,.current_direction=1,.bus_min_mv=6900,.bus_max_mv=8400,
    .phase_limit_ma=120,.residual_limit_ma=30,.voltage_limit_mv=300,.max_delta=16,
    .guard_ticks=90,.kp_q12=2458,.ki_q12=512,
    .outer={100,10000,10000,20000,10000,-100000,100000,100,3000,4096,512,4}};
  return p;
}
int main(void)
{
  RuntimeConfig out;
  MotionCommission p=fixture();
  assert(MotionCommission_Config(&p,&out));
  assert(out.calibration_valid && out.adc.zero[0]==2073 && out.foc.zero_count==222);
  const uint16_t gains[]={150,300,600,1200};
  for(unsigned i=0;i<4;i++)
  {p=fixture();p.gain_mv_a=gains[i];assert(MotionCommission_Config(&p,&out)&&out.adc.gain_mv_per_a==gains[i]);}
  for(unsigned bit=1;bit<=64;bit<<=1)
  {p=fixture();p.verified^=bit;assert(!MotionCommission_Config(&p,&out)&&!out.calibration_valid);}
  p=fixture();p.encoder_direction=p.current_direction=2;
  assert(MotionCommission_Config(&p,&out) && out.adc.polarity==-1 && out.foc.direction==-1);
  for(unsigned i=0;i<7;i++)
  {
    p=fixture();
    if(i==0)p.phase_limit_ma=65536+100;
    if(i==1)p.gain_mv_a=301;
    if(i==2)p.electrical_zero=16384;
    if(i==3)p.outer.max_current=121;
    if(i==4)p.pole_pairs=0;
    if(i==5)p.zero_v=4095;
    if(i==6)p.bus_max_mv=13001;
    assert(!MotionCommission_Config(&p,&out) && !out.calibration_valid);
  }
  assert(!MotionCommission_Config(0,&out));
  p=fixture();p.bus_max_mv=13000;
  assert(MotionCommission_Config(&p,&out)&&out.foc.max_bus_mv==13000);
  p.bus_min_mv=10350;p.bus_max_mv=12800;
  assert(MotionCommission_Config(&p,&out)&&out.foc.min_bus_mv==10350);
  assert(!MotionCommission_Config(&p,0));
}
