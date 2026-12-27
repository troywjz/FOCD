#undef NDEBUG
#include <assert.h>
#include "motion_endpoint.h"
#include "model_config.h"
static unsigned arms,writes,shutdowns;
static int injected;
static bool enabled;
static bool arm(void){++arms;enabled=true;if(injected==4)MotionEndpoint_Stop();return injected!=1;}
static bool ready(void){if(injected==5)MotionEndpoint_Stop();return enabled && injected!=2;}
static bool apply(const uint16_t x[3])
{assert(enabled);for(unsigned i=0;i<3;i++)assert(x[i]>=600 && x[i]<=1200);++writes;
 if(injected==6){MotionEndpoint_Stop();}
 return injected!=3;}
static void shutdown(void){++shutdowns;enabled=false;}
static bool quiesce(void)
{enabled=false;if(injected==8)MotionEndpoint_Stop();return injected!=7;}
static void step_snapshot(const RuntimeInput *input)
{++motion_snapshot.request;MotionEndpoint_Step(input);}
int main(void)
{
  RuntimeConfig c={.calibration_valid=true,.foc=model_config,.adc={3300,300,{2046,2051,2049},1},
    .motion={100,10000,10000,20000,10000,-100000,100000,100,3000,4096,512,4}};
  MotionActuator callbacks={arm,ready,apply,shutdown,quiesce};
  assert(!MotionEndpoint_Init(&c,0,true) && !motion_report.capabilities);
  assert(!MotionEndpoint_Init(&c,&callbacks,false) && !enabled && !arms);
  for(injected=0;injected<9;injected++)
  {
    arms=writes=shutdowns=0;
    assert(MotionEndpoint_Init(&c,&callbacks,true) && shutdowns>=1);
    RuntimeInput in={.fresh=true,.driver_ok=true,.calibration_valid=true,
      .adc={2046,2051,2049,1145},.ssi={0x48,0xd0,0x12}};
    for(unsigned i=0;i<100;i++)
    {
      in.seq=i;in.time_us=i*50;
      if(i==20)
      {MotionUpload u={MOTION_COMMIT,42,1,MOT_CURRENT,10,20,0,0};u.check=MotionMailbox_Check(&u);motion_upload=u;}
      step_snapshot(&in);
      assert(!(motion_report.generation&1U));
      if(i<39)assert(!arms);
    }
    if(!injected || injected>=7)
    {
      assert(writes>0 && arms==1 && enabled);
      motion_upload.commit=MOTION_STOP;
      in.seq=100;in.time_us=5000;
      step_snapshot(&in);
      assert(!enabled && !motion_report.mode && !motion_report.iq);
      if(injected>=7)
        assert(motion_endpoint_report.state==ENDPOINT_FAULT && !motion_report.capabilities);
      else
      {
        assert(motion_endpoint_report.state==ENDPOINT_READY && motion_report.capabilities==MOTION_CAP_POWER);
        MotionUpload u={MOTION_COMMIT,42,2,MOT_CURRENT,-10,20,0,0};
        u.check=MotionMailbox_Check(&u);motion_upload=u;
        for(unsigned i=101;i<140;i++)
        {in.seq=i;in.time_us=i*50;step_snapshot(&in);}
        assert(arms==2 && enabled && motion_report.seq==2);
      }
    }
    else
    {
      assert(!enabled && motion_endpoint_report.state==ENDPOINT_FAULT && !motion_report.capabilities);
      assert(motion_report.runtime_fault==RUN_ACTUATOR);
      assert(arms==1 && writes<=1);
    }
    unsigned previous=writes;
    MotionEndpoint_Stop();
    assert(!enabled && motion_endpoint_report.state==ENDPOINT_FAULT);
    step_snapshot(&in);assert(writes==previous);
  }
}
