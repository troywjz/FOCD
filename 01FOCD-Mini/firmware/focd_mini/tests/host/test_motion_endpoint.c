#undef NDEBUG
#include <assert.h>
#include "motion_endpoint.h"
#include "model_config.h"
static unsigned arms,writes,shutdowns;
static unsigned writes_at_arm[8];
static int injected;
static bool enabled;
static bool arm(void){if(arms<8U)writes_at_arm[arms]=writes;++arms;enabled=true;if(injected==4)MotionEndpoint_Stop();return injected!=1;}
static bool ready(void){if(injected==5)MotionEndpoint_Stop();return enabled && injected!=2;}
static bool apply(const uint16_t x[3])
{if(!ready())return false;assert(enabled);for(unsigned i=0;i<3;i++)assert(x[i]>=600 && x[i]<=1200);++writes;
 if(injected==6){MotionEndpoint_Stop();}
 return injected!=3;}
static void shutdown(void){++shutdowns;enabled=false;}
static bool quiesce(void)
{enabled=false;if(injected==8)MotionEndpoint_Stop();return injected!=7;}
static void step_snapshot(const RuntimeInput *input)
{
  ++motion_snapshot.request;
  MotionEndpoint_Step(input);
  for(unsigned group=0;group<4;group++)MotionEndpoint_Publish();
}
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
  /* A probe separates admission, initialization, neutral arm and compares.
   * An asynchronous STOP before neutral priming must never arm the bridge. */
  c.encoderless=true;injected=0;
  for(unsigned cancel=0;cancel<2;cancel++)
  {
    arms=writes=0;assert(MotionEndpoint_Init(&c,&callbacks,true));
    RuntimeInput in={.fresh=true,.driver_ok=true,.calibration_valid=true,
      .adc={2046,2051,2049,1145}};
    MotionUpload u={MOTION_COMMIT,73,1,MOT_CURRENT_PROBE,150,200,1,0};
    u.check=MotionMailbox_Check(&u);motion_upload=u;
    for(unsigned i=0;i<20;i++){in.seq=i;in.time_us=i*50;step_snapshot(&in);}
    assert(!arms && !writes);
    if(cancel)motion_upload.commit=MOTION_STOP;
    in.seq=20;in.time_us=1000;step_snapshot(&in);
    assert(!arms && !writes && !enabled); /* Initialization remains Hi-Z. */
    in.seq=21;in.time_us=1050;step_snapshot(&in);
    assert(arms==!cancel && writes==0 && enabled==!cancel);
    in.seq=22;in.time_us=1100;step_snapshot(&in);
    assert(writes==!cancel);
    if(!cancel)
    {
      /* The next probe vector follows a 200-frame Hi-Z gap. Its first frame
       * must re-arm neutral without applying numerical compares. */
      unsigned t=23;
      while(arms==1U&&t<600U){in.seq=t;in.time_us=t*50U;step_snapshot(&in);++t;}
      assert(arms==2U&&enabled&&motion_endpoint_report.state==ENDPOINT_ACTIVE);
      unsigned writes_at_rearm=writes;
      assert(writes_at_rearm==writes_at_arm[1]);
      assert(writes_at_rearm>0U);
      in.seq=t;in.time_us=t*50U;step_snapshot(&in);
      assert(arms==2U&&writes==writes_at_rearm+1U&&enabled);
    }
    MotionEndpoint_Stop();assert(!enabled);
  }

  /* Revocation inside a later neutral arm prevents a numerical apply on that
   * same re-arm frame and latches the endpoint fault. */
  injected=0;arms=writes=0;
  assert(MotionEndpoint_Init(&c,&callbacks,true));
  RuntimeInput probe_in={.fresh=true,.driver_ok=true,.calibration_valid=true,
    .adc={2046,2051,2049,1145}};
  MotionUpload probe={MOTION_COMMIT,74,1,MOT_CURRENT_PROBE,150,200,1,0};
  probe.check=MotionMailbox_Check(&probe);motion_upload=probe;
  unsigned tick=0;
  for(;tick<600U&&arms<1U;tick++)
  {probe_in.seq=tick;probe_in.time_us=tick*50U;step_snapshot(&probe_in);}
  assert(arms==1U&&writes==0U);
  for(;tick<600U&&arms<2U;tick++)
  {probe_in.seq=tick;probe_in.time_us=tick*50U;step_snapshot(&probe_in);}
  assert(arms==2U&&writes>0U);
  injected=4; /* arm() calls MotionEndpoint_Stop() during this invocation. */
  for(;tick<700U&&motion_endpoint_report.state!=ENDPOINT_FAULT;tick++)
  {probe_in.seq=tick;probe_in.time_us=tick*50U;step_snapshot(&probe_in);}
  assert(motion_endpoint_report.state==ENDPOINT_FAULT&&arms==3U);
  assert(writes==writes_at_arm[2]&&!enabled);

  /* A host sees no ACK until all four main-loop groups commit. A control
   * frame between groups leaves the captured core+sensor pair frozen while
   * auxiliary groups are allowed to reflect the later completed frame. */
  injected=0;arms=writes=0;
  assert(MotionEndpoint_Init(&c,&callbacks,true));
  RuntimeInput in={.fresh=true,.driver_ok=true,.calibration_valid=true,
    .adc={2046,2051,2049,1145},.ssi={0x48,0xd0,0x12},.seq=200,.time_us=10000};
  uint32_t old_ack=motion_snapshot.ack;
  uint32_t request=old_ack+1U;
  motion_snapshot.request=request;
  MotionEndpoint_Step(&in);
  MotionEndpoint_Publish(); /* group 0: core + sensor */
  assert(motion_snapshot.ack==old_ack && (motion_report.generation&1U));
  int32_t frozen_position=motion_report.position;
  uint32_t frozen_sensor_frame=motion_sensor_report.frame_seq;
  ++in.seq;in.time_us+=50U;
  MotionEndpoint_Step(&in);
  assert(motion_snapshot.ack==old_ack);
  MotionEndpoint_Publish(); /* group 1: music */
  assert(motion_snapshot.ack==old_ack);
  MotionEndpoint_Publish(); /* group 2: encoder metadata */
  assert(motion_snapshot.ack==old_ack);
  MotionEndpoint_Publish(); /* group 3: matrix + atomic batch commit */
  assert(motion_snapshot.ack==request);
  assert(motion_report.position==frozen_position);
  assert(motion_sensor_report.frame_seq==frozen_sensor_frame);
  assert(!(motion_report.generation&1U));
  assert(motion_report.generation==motion_sensor_report.generation);
  assert(motion_report.generation==motion_music_report.generation);
  assert(motion_report.generation==encoderless_report.generation);
}
