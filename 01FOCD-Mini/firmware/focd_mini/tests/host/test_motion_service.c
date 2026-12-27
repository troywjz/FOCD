#undef NDEBUG
#include <assert.h>
#include "motion_service.h"
#include "model_config.h"
int main(void)
{
  RuntimeConfig cfg={.calibration_valid=true,.foc=model_config,
     .adc={3300,300,{2046,2051,2049},1},
     .motion={100,10000,10000,20000,10000,-100000,100000,100,3000,4096,512,4}};
  for(unsigned power=0;power<2;power++)
  {
    MotionService s;RuntimeOutput out;
    assert(!MotionService_Init(&s,&cfg,power,!power));
    assert(!s.report.capabilities);
    RuntimeInput in={.fresh=true,.driver_ok=true,.calibration_valid=true,
      .adc={2046,2051,2049,1145},.ssi={0x48,0xd0,0x12}};
    for(unsigned n=0;n<100;n++)
    {
      in.seq=n;in.time_us=n*50;
      if(n==20)
      {
        MotionUpload u={MOTION_COMMIT,2,1,MOT_CURRENT,10,10,0,0};
        u.check=MotionMailbox_Check(&u);s.upload=u;
      }
      assert(!MotionService_Step(&s,&in,&out));
      assert(s.report.capabilities==(power ? MOTION_CAP_POWER : MOTION_CAP_COMPUTE));
      assert(s.report.generation%2==0 && s.report.magic==MOTION_REPORT_MAGIC && s.report.abi==1);
      if(n==39)assert(!out.valid); /* New command admission precedes actuation. */
      if(n>=40)assert(out.valid==(power!=0));
    }
    MotionService_Stop(&s);
    assert(!s.runtime.motor.running && !s.report.iq && !s.report.mode);
    in.seq=100;in.time_us=5000;in.driver_ok=false;
    assert(MotionService_Step(&s,&in,&out)==RUN_FRAME && !out.valid && !s.report.capabilities);
    assert(s.report.runtime_fault==RUN_FRAME);
  }
  MotionService s;
  assert(MotionService_Init(&s,&cfg,true,true)==RUN_CONFIG);
  assert(!s.report.capabilities);
  cfg.calibration_valid=false;
  assert(MotionService_Init(&s,&cfg,true,false)==RUN_CONFIG && !s.report.capabilities);
}
