#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>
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
static void angle_conventions(void)
{
  RuntimeConfig c=config();MotionRuntime r;RuntimeInput in={0};RuntimeOutput out;
  volatile MotionUpload u={0};

  /* Mechanical mode follows direction and keeps its signed wrap continuous. */
  c.encoderless=false;c.sensor_tracking=false;c.foc.direction=1;
  assert(MotionRuntime_Init(&r,&c)==RUN_OK);
  assert(step(&r,&in,&u,&out,0,100,0)==RUN_OK);
  assert(r.previous_angle==100&&r.speed_angle==100&&r.feedback.position==100);

  c.foc.direction=-1;
  assert(MotionRuntime_Init(&r,&c)==RUN_OK);
  assert(step(&r,&in,&u,&out,0,0,4)==RUN_OK);
  assert(r.previous_angle==0&&r.speed_angle==0&&r.feedback.position==0);
  assert(step(&r,&in,&u,&out,1,16383,0)==RUN_OK);
  assert(r.previous_angle==1&&r.feedback.position==1);
  assert(step(&r,&in,&u,&out,2,1,0)==RUN_OK);
  assert(r.previous_angle==16383&&r.feedback.position==-1);
  assert(step(&r,&in,&u,&out,3,129,0)==RUN_OK);
  assert(r.previous_angle==16255&&r.feedback.position==-129);
  assert(step(&r,&in,&u,&out,4,258,0)==RUN_ENCODER&&!out.valid);
  assert(r.fault==RUN_ENCODER&&r.previous_angle==16255&&
         r.speed_angle==0&&r.feedback.position==-129);

  /* Encoderless tracking keeps raw angle even when direction is reversed. */
  c=config();c.foc.direction=-1;
  assert(MotionRuntime_Init(&r,&c)==RUN_OK);
  assert(step(&r,&in,&u,&out,0,16383,0)==RUN_OK);
  assert(r.previous_angle==16383&&r.speed_angle==16383&&
         r.feedback.position==16383);
  assert(step(&r,&in,&u,&out,1,0,4)==RUN_OK);
  assert(r.previous_angle==0&&r.feedback.position==16384);

  /* Encoderless operation without tracking preserves zero angle state. */
  c.encoderless=true;c.sensor_tracking=false;
  assert(MotionRuntime_Init(&r,&c)==RUN_OK);
  assert(step(&r,&in,&u,&out,0,16383,0)==RUN_OK);
  assert(r.previous_angle==0&&r.speed_angle==0&&r.feedback.position==0&&
         r.feedback.speed==0&&r.sensor_fault==MINI_SPI_UNSAFE);
  assert(step(&r,&in,&u,&out,1,0,0)==RUN_OK);
  assert(r.previous_angle==0&&r.speed_angle==0&&r.feedback.position==0);

  /* Init continues to reject tracking without encoderless mode. */
  c.encoderless=false;c.sensor_tracking=true;
  assert(MotionRuntime_Init(&r,&c)==RUN_CONFIG&&r.fault==RUN_CONFIG);
}
static void position_sum_reference(void)
{
  static const int32_t positions[]={INT32_MIN,INT32_MIN+127,-16777217,
    -16777216,-16777215,-1,0,1,16777215,16777216,16777217,INT32_MAX-127,INT32_MAX};
  static const int delta_count[]={-128,-1,0,1,128};
  for(unsigned tracking=0;tracking<2;tracking++)
    for(int direction=-1;direction<=1;direction+=2)
      for(unsigned p=0;p<sizeof(positions)/sizeof(positions[0]);p++)
        for(unsigned k=0;k<sizeof(delta_count)/sizeof(delta_count[0]);k++)
        {
          RuntimeConfig c=config();c.encoderless=c.sensor_tracking=tracking!=0U;
          c.foc.direction=(int8_t)direction;
          c.motion.min_position=-16777216;c.motion.max_position=16777216;
          MotionRuntime r;RuntimeInput in={0};RuntimeOutput out;volatile MotionUpload u={0};
          assert(MotionRuntime_Init(&r,&c)==RUN_OK);
          assert(step(&r,&in,&u,&out,0,1000,0)==RUN_OK);
          const uint16_t previous=r.previous_angle;
          r.feedback.position=positions[p];
          const int d=delta_count[k];
          const int64_t expected=(int64_t)positions[p]+d;
          const bool accepted=expected>=c.motion.min_position&&expected<=c.motion.max_position;
          const uint16_t raw=(uint16_t)(1000+(tracking?d:d*direction));
          const RuntimeFault rc=step(&r,&in,&u,&out,1,raw,0);
          assert(rc==(accepted?RUN_OK:RUN_FRAME)&&!out.valid);
          if(accepted)
          {
            assert(r.feedback.position==expected&&out.position==expected);
            assert(r.previous_seq==1U);
          }
          else
          {
            assert(r.feedback.position==positions[p]&&r.previous_angle==previous);
            assert(r.previous_seq==0U&&out.position==0&&r.fault==RUN_FRAME);
          }
        }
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
  Encoderless_Init(&e);e.qualified=true;assert(!Encoderless_StartAlign(&e,0,ENCODERLESS_MAX_ALIGN_MA+1U,500));
  Encoderless_Init(&e);e.qualified=true;assert(Encoderless_StartAlign(&e,0,ENCODERLESS_MAX_ALIGN_MA,500));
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
static void probe_startup_slots(void)
{
  for(unsigned cancel=0;cancel<2;cancel++)
  {
    RuntimeConfig c=config();MotionRuntime r;RuntimeInput in={0};RuntimeOutput out;
    volatile MotionUpload u={MOTION_COMMIT,991,1,MOT_CURRENT_PROBE,150,200,1,0};
    u.check=MotionMailbox_Check((const MotionUpload *)&u);
    assert(MotionRuntime_Init(&r,&c)==RUN_OK);
    for(unsigned n=0;n<20;n++)
    {assert(step(&r,&in,&u,&out,n,100,0)==RUN_OK);assert(!out.valid);}
    assert(r.prime_pending&&!r.electrical_started);
    assert(step(&r,&in,&u,&out,20,100,0)==RUN_OK&&!out.valid);
    assert(r.prime_pending&&r.electrical_started&&r.electrical.counter==0);
    if(cancel)u.commit=MOTION_STOP;
    assert(step(&r,&in,&u,&out,21,100,0)==RUN_OK);
    if(cancel){assert(!out.valid&&!r.motor.running);continue;}
    assert(out.valid&&out.prime&&r.electrical.counter==0);
    assert(out.foc.ccr[0]==900&&out.foc.ccr[1]==900&&out.foc.ccr[2]==900);
    assert(step(&r,&in,&u,&out,22,100,0)==RUN_OK&&out.valid&&!out.prime);
    assert(r.electrical.counter==1);
  }
}
static void voltage_rotation_runtime(void)
{
  /* A host model of the qualified boundary; this does not qualify hardware. */
  for(unsigned scenario=0;scenario<5;scenario++)
  {
    RuntimeConfig c=config();c.sensor_tracking=false;
    MotionRuntime r;RuntimeInput in={0};RuntimeOutput out;
    volatile MotionUpload u={MOTION_COMMIT,992,1,MOT_VOLTAGE_OPENLOOP,(150<<16)|1000,1000,1,0};
    u.check=MotionMailbox_Check((const MotionUpload *)&u);
    assert(MotionRuntime_Init(&r,&c)==RUN_OK);
    if(scenario!=3)
    {
      r.electrical.qualified=true;r.electrical.state=ENCODERLESS_QUALIFIED;
      for(unsigned k=0;k<3;k++){r.electrical.order[k]=(uint8_t)k;r.electrical.polarity[k]=1;}
    }
    unsigned valid=0;bool moved_phase=false,stopped=false;
    for(unsigned n=0;n<22000;n++)
    {
      if(scenario!=4 && n && n%400U==0U)++u.heartbeat;
      if(scenario==1 && n==1000)u.commit=MOTION_STOP;
      in.seq=n;in.time_us=n*50U;in.fresh=in.driver_ok=in.calibration_valid=in.ssi_idle_high=true;
      in.adc[0]=in.adc[1]=in.adc[2]=2048;in.adc[3]=725;
      if(scenario==2 && n==1000)in.adc[0]=4095;
      RuntimeFault result=MotionRuntime_Step(&r,&in,&u,&out);
      if(scenario==3 && n==19){assert(result==RUN_MOTION&&!out.valid);break;}
      if(scenario==2 && n==1000){assert(result==RUN_ADC&&!out.valid);break;}
      if(scenario==4 && result!=RUN_OK)
      {
        assert(result==RUN_MOTION&&r.motor.fault==MOT_EXPIRED&&!out.valid);
        assert(n>=2000U&&n<2100U);
        break;
      }
      assert(result==RUN_OK);
      if(out.valid)
      {
        assert(!stopped);++valid;
        assert(out.foc.vd_mv>=0&&out.foc.vd_mv<=150&&out.foc.vq_mv==0);
        assert(r.foc.integral_q12[0]==0&&r.foc.integral_q12[1]==0);
        if(out.foc.phase)moved_phase=true;
        for(unsigned k=0;k<3;k++)assert(out.foc.ccr[k]>=600&&out.foc.ccr[k]<=1200);
      }
      if(n>1000&&!r.motor.running)stopped=true;
    }
    if(scenario==0)assert(valid>19000&&moved_phase&&stopped&&!r.motor.running&&r.motor.mode==MOT_DISABLED);
    if(scenario==1)assert(stopped&&valid>0&&!r.motor.running);
    if(scenario==4)assert(r.fault==RUN_MOTION&&!r.motor.running);
    assert(r.electrical.target_ma==0U);
  }
}
static void split_init(MotionRuntime *r,RuntimeInput *in,volatile MotionUpload *u)
{
  RuntimeConfig c=config();c.encoderless=false;c.sensor_tracking=false;c.control_divider=2U;
  assert(MotionRuntime_Init(r,&c)==RUN_OK);*in=(RuntimeInput){0};
  *u=(MotionUpload){.commit=MOTION_COMMIT,.session=1,.seq=1,.mode=MOT_CURRENT,
    .target=40,.duration_ms=500,.heartbeat=1};
  u->check=MotionMailbox_Check((const MotionUpload *)u);
}
static RuntimeFault split_step(MotionRuntime *r,RuntimeInput *in,volatile MotionUpload *u,
                               RuntimeOutput *out,uint32_t n)
{
  in->ssi_updated=(n&1U)!=0U;in->pwm_active=r->foc_active;
  return step(r,in,u,out,n,100,0);
}
static void split_trajectory(void)
{
  for(unsigned mode=0;mode<2;mode++)
  {
    RuntimeConfig c=config();c.control_divider=2;
    MotionRuntime r;RuntimeInput in={0};RuntimeOutput out;Encoderless reference;
    volatile MotionUpload u={MOTION_COMMIT,1,1,mode?MOT_VOLTAGE_OPENLOOP:MOT_OPENLOOP,
      mode?-((150<<16)|1000):((80<<16)|2000),1000,1,0};
    u.check=MotionMailbox_Check((const MotionUpload *)&u);
    assert(MotionRuntime_Init(&r,&c)==RUN_OK);
    r.electrical.qualified=true;r.electrical.state=ENCODERLESS_QUALIFIED;
    r.electrical.phase_accum=32768U<<16;
    for(unsigned k=0;k<3;k++){r.electrical.order[k]=(uint8_t)k;r.electrical.polarity[k]=1;}
    bool primed=false;unsigned checked=0;
    for(unsigned n=1;n<=10000;n++)
    {
      if(n%400==0)++u.heartbeat;
      assert(split_step(&r,&in,&u,&out,n)==RUN_OK);
      if(out.prime){reference=r.electrical;primed=true;}
      else if(primed)
      {
        EncoderlessCommand expected;assert(Encoderless_RotateStep(&reference,&expected));
        if(!(n&1U)&&out.valid)
        {assert(out.foc.phase==expected.phase&&r.electrical.phase_accum==reference.phase_accum);++checked;}
      }
    }
    assert(checked>4900U);
    u.commit=MOTION_STOP;assert(split_step(&r,&in,&u,&out,10001)==RUN_OK&&!out.valid);
  }
}
static void split_control(void)
{
  MotionRuntime r;RuntimeInput in;RuntimeOutput out;volatile MotionUpload u={0};
  split_init(&r,&in,&u);
  for(uint32_t n=1;n<=80;n++)
  {
    uint32_t previous=r.control_seq;MiniFocOutput held=r.held_output;
    bool valid=r.held_valid,active=r.foc_active,priming=r.prime_pending;
    assert(split_step(&r,&in,&u,&out,n)==RUN_OK);
    if(out.prime)assert(!(n&1U));
    if(n&1U)
    {
      assert(r.control_seq==previous);
      if(active&&valid&&!priming){assert(out.valid&&!out.prime);assert(memcmp(out.foc.ccr,held.ccr,sizeof held.ccr)==0);}
    }
  }
  assert(r.control_seq>20&&r.motor.running);
  u.commit=MOTION_STOP;
  assert(split_step(&r,&in,&u,&out,81)==RUN_OK&&!out.valid&&!r.held_valid&&!r.motor.running);
  assert(split_step(&r,&in,&u,&out,82)==RUN_OK&&!out.valid&&!r.held_valid);

  /* First cached frame and a wrong new-transfer marker fail closed. */
  split_init(&r,&in,&u);assert(split_step(&r,&in,&u,&out,2)==RUN_FRAME&&!out.valid);
  split_init(&r,&in,&u);in.ssi_updated=false;
  assert(step(&r,&in,&u,&out,1,100,0)==RUN_FRAME&&!out.valid);
  split_init(&r,&in,&u);assert(split_step(&r,&in,&u,&out,1)==RUN_OK);
  in.ssi_updated=true;assert(step(&r,&in,&u,&out,2,100,0)==RUN_FRAME&&!out.valid);

  /* ADC clipping on either half cannot be hidden by the held-vector branch. */
  for(unsigned parity=0;parity<2;parity++)
  {
    split_init(&r,&in,&u);
    for(uint32_t n=1;n<=80+parity;n++)assert(split_step(&r,&in,&u,&out,n)==RUN_OK);
    uint32_t n=81+parity;in.seq=n;in.time_us=n*50;in.ssi_updated=(n&1U)!=0;
    in.adc[0]=4095;assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ADC&&!out.valid&&!r.held_valid);
  }
  split_init(&r,&in,&u);
  RuntimeFault result=RUN_OK;
  for(uint32_t n=1;n<=2300&&result==RUN_OK;n++)result=split_step(&r,&in,&u,&out,n);
  assert(result==RUN_MOTION&&!out.valid&&!r.motor.running&&!r.held_valid);
  split_init(&r,&in,&u);
  for(uint32_t n=1;n<=10100;n++)
  {if(n%100==0)++u.heartbeat;assert(split_step(&r,&in,&u,&out,n)==RUN_OK);}
  assert(!r.motor.running&&!out.valid&&!r.held_valid&&r.elapsed_ms==505);
  /* The same bounded rejection applies during observed D-axis calibration. */
  RuntimeConfig c=config();c.control_divider=2;c.foc.max_current_ma=200;c.motion.max_current=180;
  assert(MotionRuntime_Init(&r,&c)==RUN_OK);in=(RuntimeInput){0};
  r.electrical.qualified=true;r.electrical.state=ENCODERLESS_QUALIFIED;
  for(unsigned k=0;k<3;k++){r.electrical.order[k]=(uint8_t)k;r.electrical.polarity[k]=1;}
  u=(MotionUpload){.commit=MOTION_COMMIT,.session=1,.seq=1,.mode=MOT_ALIGN,
    .target=(180<<16)|5461,.duration_ms=1000,.heartbeat=1};u.check=MotionMailbox_Check((const MotionUpload *)&u);
  for(uint32_t n=1;n<=80;n++)assert(split_step(&r,&in,&u,&out,n)==RUN_OK);
  in.seq=81;in.time_us=4050;in.ssi_updated=true;in.pwm_active=true;in.adc[0]=2063;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_OK&&out.valid&&!out.prime);
  assert(out.foc.ccr[0]==900&&out.foc.ccr[1]==900&&out.foc.ccr[2]==900);
  in.seq=82;in.time_us=4100;in.ssi_updated=false;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ADC&&!out.valid&&!r.held_valid);
}
static void weak_field_control(void)
{
  RuntimeConfig c=config();c.control_divider=2;c.allow_weak_magnet=true;
  MotionRuntime r;RuntimeInput in={0};RuntimeOutput out;volatile MotionUpload u={0};
  assert(MotionRuntime_Init(&r,&c)==RUN_OK);
  in.ssi_updated=true;assert(step(&r,&in,&u,&out,1,100,2)==RUN_OK);
  assert(r.sensor_fault==MINI_SPI_MAGNET&&r.last_sensor_mg==2&&r.previous_raw_angle==100);
  assert(motion_weak_magnet_frames==1);
  in.ssi_updated=false;assert(step(&r,&in,&u,&out,2,8000,2)==RUN_OK&&r.previous_raw_angle==100);
  in.ssi_updated=true;assert(step(&r,&in,&u,&out,3,102,2)==RUN_OK&&r.previous_raw_angle==102);
  in.ssi_updated=false;assert(step(&r,&in,&u,&out,4,102,2)==RUN_OK);
  in.ssi_updated=true;assert(step(&r,&in,&u,&out,5,202,2)==RUN_ENCODER&&!out.valid);
  for(unsigned mg=1;mg<=10;mg++)if(mg!=2&&mg!=4&&mg!=6)
  {
    assert(MotionRuntime_Init(&r,&c)==RUN_OK);in.ssi_updated=true;
    assert(step(&r,&in,&u,&out,1,100,(uint8_t)mg)==RUN_ENCODER&&!out.valid);
  }
  assert(MotionRuntime_Init(&r,&c)==RUN_OK);in.ssi_updated=true;
  assert(step(&r,&in,&u,&out,1,100,2)==RUN_OK);
  in.seq=2;in.time_us=100;in.ssi_updated=false;assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_OK);
  in.seq=3;in.time_us=150;in.ssi_updated=true;put_angle(&in,100,2);in.ssi[2]^=1U;
  assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ENCODER&&r.sensor_fault==MINI_SPI_CRC);
  c.allow_weak_magnet=false;assert(MotionRuntime_Init(&r,&c)==RUN_OK);in.ssi_updated=true;
  assert(step(&r,&in,&u,&out,1,100,2)==RUN_ENCODER);
  c.allow_weak_magnet=true;c.control_divider=1;assert(MotionRuntime_Init(&r,&c)==RUN_CONFIG);
  c.control_divider=2;c.foc.max_current_ma=201;assert(MotionRuntime_Init(&r,&c)==RUN_CONFIG);
  c.foc.max_current_ma=150;c.foc.max_voltage_mv=401;assert(MotionRuntime_Init(&r,&c)==RUN_CONFIG);
}
int main(void){tracking();angle_conventions();position_sum_reference();align();speed_filter_reference();probe_startup_slots();voltage_rotation_runtime();split_control();split_trajectory();weak_field_control();puts("PASS: sensor tracking, bounded weak field, split control, ADC guards, stop and lease");}
