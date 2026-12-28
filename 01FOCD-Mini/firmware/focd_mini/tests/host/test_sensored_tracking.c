#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "motion_runtime.h"

static RuntimeConfig config(void)
{
  RuntimeConfig c={0};c.calibration_valid=true;c.encoderless=true;c.sensor_tracking=true;
  c.adc=(MiniAdcConfig){3300,300,{2048,2048,2048},1};
  c.foc=(MiniFocConfig){.pole_pairs=1,.direction=1,.max_delta_count=128,
    .min_bus_mv=6900,.max_bus_mv=8400,.max_current_ma=150,.max_residual_ma=30,
    .max_voltage_mv=400,.guard_ticks=90,.kp_q12=2458,.ki_step_q12=512};
  c.motion=(MotionConfig){100,3000,10000,12000,10000,-100000,100000,100,3000,4096,512,4};
  return c;
}
static uint8_t crc6(uint32_t v)
{
  uint8_t c=0;
  for(int b=17;b>=0;b--){unsigned bit=(v>>(unsigned)b)&1U;unsigned top=(c>>5)&1U;c=(uint8_t)((c<<1)&63U);if(top^bit)c^=3U;}
  return c;
}
static void put_angle(RuntimeInput *in,uint16_t angle,uint8_t mg)
{
  uint32_t payload=((uint32_t)angle<<4)|(mg&15U),frame=(payload<<6)|crc6(payload);
  in->ssi[0]=(uint8_t)(frame>>16);in->ssi[1]=(uint8_t)(frame>>8);in->ssi[2]=(uint8_t)frame;
}
static RuntimeFault step(MotionRuntime *r,RuntimeInput *in,volatile MotionUpload *u,RuntimeOutput *out,
                         uint32_t n,uint16_t angle,uint8_t mg)
{
  in->seq=n;in->time_us=n*50U;in->fresh=true;in->driver_ok=true;in->calibration_valid=true;
  in->adc[0]=in->adc[1]=in->adc[2]=2048;in->adc[3]=(uint16_t)(7600U*4095U/(3300U*13U));
  in->ssi_idle_high=true;put_angle(in,angle,mg);return MotionRuntime_Step(r,in,u,out);
}
static void tracking(void)
{
  RuntimeConfig c=config();MotionRuntime r;RuntimeInput in={0};RuntimeOutput out;volatile MotionUpload u={0};
  assert(MotionRuntime_Init(&r,&c)==RUN_OK);
  for(uint32_t n=0;n<=400;n++)assert(step(&r,&in,&u,&out,n,(uint16_t)((16380U+n)&16383U),0)==RUN_OK);
  assert(r.feedback.position==16780);assert(r.feedback.speed>18000);assert(!r.feedback.encoder_ok);
  assert(step(&r,&in,&u,&out,401,401,0)==RUN_OK);
  u.commit=MOTION_STOP;assert(step(&r,&in,&u,&out,402,402,0)==RUN_OK);
  assert(!out.valid&&!r.motor.running&&!r.feedback.encoder_ok);
  assert(step(&r,&in,&u,&out,403,403,1)==RUN_ENCODER);assert(!out.valid);
  assert(MotionRuntime_Init(&r,&c)==RUN_OK);
  assert(step(&r,&in,&u,&out,1,100,0)==RUN_OK);
  in.seq=2;in.time_us=100;put_angle(&in,101,0);in.ssi[2]^=1U;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ENCODER&&!out.valid);
  assert(MotionRuntime_Init(&r,&c)==RUN_OK);
  assert(step(&r,&in,&u,&out,1,100,8)==RUN_ENCODER&&!out.valid);
}
static void align(void)
{
  Encoderless e;EncoderlessCommand out;Encoderless_Init(&e);e.qualified=true;e.state=ENCODERLESS_QUALIFIED;
  assert(Encoderless_StartAlign(&e,65535,100,500));
  assert(Encoderless_AlignStep(&e,&out)&&out.active&&out.id_ref_ma==0&&out.phase==65535);
  for(unsigned i=1;i<5000;i++)assert(Encoderless_AlignStep(&e,&out)&&out.active);
  assert(out.id_ref_ma==99);assert(Encoderless_AlignStep(&e,&out)&&out.id_ref_ma==100);
  for(unsigned i=0;i<2999;i++)assert(Encoderless_AlignStep(&e,&out)&&out.id_ref_ma==100);
  assert(Encoderless_AlignStep(&e,&out)&&out.id_ref_ma==100);
  assert(Encoderless_AlignStep(&e,&out)&&out.id_ref_ma==99);
  for(unsigned i=0;i<1997;i++)assert(Encoderless_AlignStep(&e,&out)&&out.active);
  assert(Encoderless_AlignStep(&e,&out)&&out.done&&!out.active);
  Encoderless_Init(&e);assert(!Encoderless_StartAlign(&e,0,100,500));
  Encoderless_Init(&e);e.qualified=true;assert(!Encoderless_StartAlign(&e,0,101,500));
  Encoderless_Init(&e);e.qualified=true;assert(!Encoderless_StartAlign(&e,0,100,499));
  MotionConfig mc={100,3000,10000,12000,10000,-100000,100000,100,3000,4096,512,4};
  MotionFeedback f={.calibrated=true,.driver_ok=true,.current_ok=true};MotorMotion m;
  MotionCommand cmd={1,MOT_ALIGN,(50<<16)|1234,500};assert(MotorMotion_Init(&m,&mc)==MOT_OK);
  assert(MotorMotion_Command(&m,0,&cmd,&f)==MOT_FEEDBACK);
  cmd.target=(101<<16)|1234;
  assert(MotorMotion_Init(&m,&mc)==MOT_OK);m.electrical_qualified=true;
  assert(MotorMotion_Command(&m,0,&cmd,&f)==MOT_RANGE);
  cmd.target=(100<<16)|65535;cmd.duration_ms=3000;
  assert(MotorMotion_Init(&m,&mc)==MOT_OK);m.electrical_qualified=true;
  assert(MotorMotion_Command(&m,0,&cmd,&f)==MOT_OK);
}
static void speed_filter_reference(void)
{
  for(unsigned wide=0;wide<2;wide++){
    RuntimeConfig c=config();c.foc.max_delta_count=wide?512:128;
    c.motion.min_position=-16000000;c.motion.max_position=16000000;
    MotionRuntime r;RuntimeInput in={0};RuntimeOutput out;volatile MotionUpload u={0};
    assert(MotionRuntime_Init(&r,&c)==RUN_OK);
    int32_t angle=4000;
    for(uint32_t n=0;n<16000;n++){
      if(n)angle+=((n/4000U)&1U)?-(int)c.foc.max_delta_count:(int)c.foc.max_delta_count;
      uint16_t raw=(uint16_t)angle&16383U,previous=r.speed_angle;
      int32_t q8=r.speed_q8;
      assert(step(&r,&in,&u,&out,n,raw,0)==RUN_OK);
      if(r.slow_started && r.frames==1U){
        int d=(int)raw-previous;if(d>8192)d-=16384;if(d< -8192)d+=16384;
        int32_t expected=q8+(int32_t)(((int64_t)d*1000*256-q8)/8);
        assert(r.speed_q8==expected);
      }
    }
  }
}
int main(void){tracking();align();speed_filter_reference();puts("PASS: sensor-tracking CRC, wrap direction, raw feedback, faults, stop and alignment ramp");}
