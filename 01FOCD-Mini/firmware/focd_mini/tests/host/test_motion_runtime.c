#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "motion_runtime.h"
#include "rl_plant.h"
#include "model_config.h"

static RuntimeConfig config(void)
{
  RuntimeConfig c={.calibration_valid=true,.foc=model_config,
    .adc={3300,300,{2046,2051,2049},1},
    .motion={100,10000,10000,20000,10000,-100000,100000,100,3000,4096,512,4}};
  return c;
}
int main(void)
{
  for(unsigned fault=0;fault<7;fault++)
  {
    RuntimeConfig c=config(); MotionRuntime r; RuntimeOutput out; RlPlant plant;
    volatile MotionUpload u={0};
    assert(MotionRuntime_Init(&r,&c)==RUN_OK && !r.motor.running);
    assert(RlPlant_Init(&plant,2.5,280e-6,12000));
    RuntimeInput in={.fresh=true,.driver_ok=true,.calibration_valid=true,.ssi={0x48,0xd0,0x12}};
    for(unsigned i=0;i<2000;i++)
    {
      assert(RlPlant_Sample(&plant,in.adc));
      in.seq=i;in.time_us=UINT32_MAX-1000U+50*i;
      if(i==100)
      {
        MotionUpload p={MOTION_COMMIT,17,1,MOT_CURRENT,50,80,0,0};
        p.check=MotionMailbox_Check(&p);u=p;
      }
      if(i==500)
      {
        if(fault==1)in.fresh=false;
        if(fault==2)in.ssi[2]^=1;
        if(fault==3)in.adc[0]=4095;
        if(fault==4)in.driver_ok=false;
        if(fault==5)in.seq++;
        if(fault==6)u.commit=MOTION_STOP;
      }
      RuntimeFault rc=MotionRuntime_Step(&r,&in,&u,&out);
      if(fault>=1 && fault<=5 && i==500)
      {
        assert(rc!=RUN_OK && !out.valid && !r.motor.running);
        assert(!r.foc.integral_q12[0] && !r.foc.integral_q12[1]);
        in.fresh=in.driver_ok=true;
        assert(MotionRuntime_Step(&r,&in,&u,&out)==rc && !out.valid);break;
      }
      assert(rc==RUN_OK);
      if(i<119 || i>=1719 || (fault==6 && i>=500))assert(!out.valid);
      if(out.valid)
      {
        assert(out.iq_ref_ma>=0 && out.iq_ref_ma<=50);
        assert(RlPlant_Advance(&plant,out.foc.ccr));
        if(i>1000)assert(out.foc.iq_ma>40 && out.foc.iq_ma<60);
      }
      else if(i>500 && fault==6)assert(!u.commit && !r.motor.running);
    }
  }
  puts("PASS: mailbox to motion/ADC/CRC/FOC/SVPWM, actual RL load, timestamp wrap, stop and faults");
}
