#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "motion_runtime.h"
#include "rl_plant.h"

/* Offline mechanics are explicit hypotheses: 7 pole pairs, 2.5 ohm,
 * 280 uH, 320 KV, J=1e-4 kg m^2 and viscous friction=2e-3 N m s/rad. */
static const double tau = 6.28318530717958647692;
static const double inertia = 1e-4;
static const double friction = 2e-3;
static const double ke = 60.0/(6.28318530717958647692*320.0*sqrt(3.0));
static const double kt = 1.5*60.0/(6.28318530717958647692*320.0*sqrt(3.0));

static RuntimeConfig fixture(void)
{
  RuntimeConfig c={0};
  c.calibration_valid=true;
  c.adc=(MiniAdcConfig){3300,300,{2046,2051,2049},1};
  c.foc=(MiniFocConfig){.zero_count=0,.pole_pairs=7,.direction=1,
    .max_delta_count=16,.min_bus_mv=6900,.max_bus_mv=14000,
    .max_current_ma=120,.max_residual_ma=30,.max_voltage_mv=300,
    .guard_ticks=90,.kp_q12=2458,.ki_step_q12=512};
  /* These gains tune this synthetic fixture only; production config is untouched. */
  c.motion=(MotionConfig){.lease_ms=100,.max_duration_ms=8000,.max_speed=2000,
    .accel=12000,.current_slew=20000,.min_position=-100000,.max_position=100000,
    .max_current=100,.max_error=3000,.position_kp_q12=4096,
    .speed_kp_q12=1024,.speed_ki_q12=12};
#ifdef FOCD_MOTION_SERVO
  c.control_divider=2;
  c.foc.ki_step_q12*=2;
#endif
  return c;
}

static uint8_t crc6(uint32_t payload)
{
  uint32_t rem=payload<<6;
  for(int bit=23;bit>=6;--bit)
    if(rem & (1U<<bit)) rem ^= 0x43U << (bit-6);
  return (uint8_t)(rem & 0x3fU);
}

static void encoder_frame(uint16_t angle,uint8_t frame[3])
{
  uint32_t payload=((uint32_t)(angle&0x3fffU)<<4); /* normal field, no push bit */
  uint32_t raw=(payload<<6)|crc6(payload);
  frame[0]=(uint8_t)(raw>>16); frame[1]=(uint8_t)(raw>>8); frame[2]=(uint8_t)raw;
}

typedef struct {
  MotionRuntime r;
  RuntimeConfig cfg;
  RuntimeInput in;
  RuntimeOutput out;
  volatile MotionUpload upload;
  RlPlant electrical;
  double position, omega;
  int peak_phase_ma;
  unsigned valid_frames;
} Sim;

static void init(Sim *s)
{
  *s=(Sim){0}; s->cfg=fixture();
  assert(MotionRuntime_Init(&s->r,&s->cfg)==RUN_OK);
  assert(RlPlant_Init(&s->electrical,2.5,280e-6,7600));
  s->position=7000.0;
  s->in=(RuntimeInput){.fresh=true,.driver_ok=true,.calibration_valid=true,.ssi_idle_high=true};
}

static void command(Sim *s,uint32_t seq,MotionMode mode,int32_t target,uint32_t duration)
{
  MotionUpload p={.commit=MOTION_COMMIT,.session=1,.seq=seq,.mode=mode,
    .target=target,.duration_ms=duration,.heartbeat=1};
  p.check=MotionMailbox_Check(&p); s->upload=p;
}

static RuntimeFault tick(Sim *s,uint32_t n)
{
  uint16_t angle=(uint16_t)lround(s->position*s->cfg.foc.direction)&0x3fffU;
  s->in.seq=n; s->in.time_us=n*50U;
#ifdef FOCD_MOTION_SERVO
  s->in.seq=n+1U;s->in.ssi_updated=(n&1U)==0U;s->in.pwm_active=s->out.valid;
#endif
  encoder_frame(angle,s->in.ssi);
  assert(RlPlant_Sample(&s->electrical,s->in.adc));
  RuntimeFault rc=MotionRuntime_Step(&s->r,&s->in,&s->upload,&s->out);
  if(rc!=RUN_OK) fprintf(stderr,"runtime fault %d motion fault %d at frame %u (ms %u), pos %ld speed %ld velocity %ld lease_at %u heartbeat %u/%u\n",rc,s->r.motor.fault,n,n/20U,(long)s->r.feedback.position,(long)s->r.feedback.speed,(long)s->r.motor.velocity,s->r.motor.lease_at,s->upload.heartbeat,s->r.mailbox.last_heartbeat);
  if(rc!=RUN_OK)return rc;
  if(s->out.valid)
  {
    ++s->valid_frames;
    for(unsigned k=0;k<3;k++)
    {
      int a=(int)lround(fabs(s->electrical.ma[k])); if(a>s->peak_phase_ma)s->peak_phase_ma=a;
      assert(a<=s->cfg.foc.max_current_ma);
    }
    assert(abs(s->out.iq_ref_ma)<=s->cfg.motion.max_current);
    double electrical_angle=7.0*s->position*tau/16384.0;
    for(unsigned k=0;k<3;k++)
      s->electrical.pending_mv[k]+=1000.0*ke*s->omega*sin(electrical_angle-k*tau/3.0);
    assert(RlPlant_Advance(&s->electrical,s->out.foc.ccr));
  }
  else
  {
    /* Approximate passive winding discharge. An inhibited controller does
     * not freeze the shaft. Mechanical inertia and friction keep evolving. */
    for(unsigned k=0;k<3;k++)
    {
      s->electrical.ma[k]*=exp(-2.5/(20000.0*280e-6));
      s->electrical.pending_mv[k]=0;
    }
  }
  double electrical_angle=7.0*s->position*tau/16384.0;
  double iq=(-s->electrical.ma[0]*sin(electrical_angle)+
    (s->electrical.ma[1]-s->electrical.ma[2])*cos(electrical_angle)/sqrt(3.0))/1000.0;
  double alpha=(kt*iq-friction*s->omega)/inertia;
  s->omega+=alpha/20000.0;
  s->position+=s->omega*16384.0/(tau*20000.0);
  return RUN_OK;
}

static void run_velocity(int target,uint32_t seq,int direction)
{
  Sim s; init(&s); double start=s.position;
  s.cfg.foc.direction=(int8_t)direction;
  assert(MotionRuntime_Init(&s.r,&s.cfg)==RUN_OK);
  command(&s,seq,MOT_VELOCITY,target,3000);
  for(uint32_t n=0;n<40000;n++)
  {
    if(n && n%400U==380U) s.upload.heartbeat=n/400U+2U;
    assert(tick(&s,n)==RUN_OK);
  }
  double travel=s.position-start;
  printf("encoder %+d velocity %d: travel %.1f counts, speed %d counts/s, phase peak %d mA\n",
    direction,target,travel,s.r.feedback.speed,s.peak_phase_ma);
  assert(travel*target>0 && fabs(travel)>250.0);
  assert(abs(s.r.feedback.speed-target)<180);
  assert(s.peak_phase_ma<=s.cfg.foc.max_current_ma);
}

static void run_position(MotionMode mode,int32_t target,uint32_t seq,int direction)
{
  Sim s; init(&s); int32_t origin=(int32_t)lround(s.position);
  s.cfg.foc.direction=(int8_t)direction;
  assert(MotionRuntime_Init(&s.r,&s.cfg)==RUN_OK);
  command(&s,seq,mode,target,5000);
  for(uint32_t n=0;n<100000;n++)
  {
    if(n && n%400U==380U) s.upload.heartbeat=n/400U+2U;
    assert(tick(&s,n)==RUN_OK);
  }
  int32_t goal=mode==MOT_RELATIVE?origin+target:target;
  int error=s.r.feedback.position-goal;
  printf("%s target %d: position %d, error %+d counts, phase peak %d mA\n",
    mode==MOT_RELATIVE?"relative":"absolute",goal,s.r.feedback.position,error,s.peak_phase_ma);
  assert(abs(error)<=24);
  assert(s.peak_phase_ma<=s.cfg.foc.max_current_ma);
}

static void run_full_turns(int direction,int encoder_direction)
{
  Sim s;init(&s);
  s.cfg.motion.max_duration_ms=60000;s.cfg.motion.max_speed=4000;
  s.cfg.foc.direction=(int8_t)encoder_direction;
  assert(MotionRuntime_Init(&s.r,&s.cfg)==RUN_OK);
  double initial=s.position;
  command(&s,1,MOT_VELOCITY,1000*direction,45000);
  for(uint32_t n=0;n<800000;n++)
  {
    if(n && n%400U==380U)s.upload.heartbeat=n/400U+2U;
    assert(tick(&s,n)==RUN_OK);
  }
  double travel=s.position-initial;
  assert(travel*direction>2.0*16384.0);
  assert(fabs(s.r.feedback.position-s.position)<2);
  printf("full turns: encoder %+d command %+d travel %.1f counts, peak %d mA\n",
         encoder_direction,direction,travel,s.peak_phase_ma);
}

#ifdef FOCD_MOTION_SERVO
/* A synthetic SSI input checks phase timing and fault handling independently
 * of mechanical travel. The field build also runs a blocked-rotor case. */
static void electrical_3s(int sign,int ma)
{
  Sim s={0};
  RuntimeConfig c=fixture();
  c.encoderless=c.sensor_tracking=c.operating_zero_valid=true;
  c.adc=(MiniAdcConfig){3256,1200,{2072,2071,2074},1};
  c.foc.min_bus_mv=10350;c.foc.max_bus_mv=12800;
  c.foc.max_voltage_mv=400;c.foc.max_current_ma=150;
  c.motion.max_current=125;
#ifdef FOCD_SERVO_FIELD
  c.motion.max_speed=40000; /* same as 3S MOL3, 2 eHz requires 4681 counts/s */
#endif
  for(unsigned i=0;i<3;i++)c.operating_zero[i]=c.adc.zero[i];
  assert(MotionRuntime_Init(&s.r,&c)==RUN_OK && s.r.electrical.soft_start);
  s.r.electrical.qualified=s.r.electrical.identity_map=true;
  s.r.electrical.state=ENCODERLESS_QUALIFIED;
#ifdef FOCD_SERVO_FIELD
  s.r.field.anchored=true;
#endif
  s.in=(RuntimeInput){.fresh=true,.driver_ok=true,.calibration_valid=true,.ssi_idle_high=true,
                        .adc={2072,2071,2074,1165}};
  encoder_frame(6785,s.in.ssi);
  command(&s,1,MOT_OPENLOOP,sign*((ma<<16)|2000),3000);
  int64_t travel=0;
  uint16_t previous=0;
  unsigned stages=0;
  for(uint32_t n=1;n<=60001;n++){
#ifdef FOCD_SERVO_FIELD
    /* Synthetic follower crosses electrical and mechanical wrap in both directions. */
    encoder_frame((uint16_t)(SERVO_RIPPLE_ZERO_COUNT+travel/28),s.in.ssi);
#endif
    s.in.seq=n;s.in.time_us=n*50U;s.in.ssi_updated=(n&1U)!=0;s.in.pwm_active=s.out.valid;
    if(n%400U==0U)++s.upload.heartbeat;
    if(n==101 || n==6801 || n==30001 || n==59001){
      assert(s.out.valid);
      ++stages;
#ifdef FOCD_SERVO_PAIRED_ADC
      /* Compare both polarities with the signed reference conversion.
       * Include balanced +/-150 mA, single +/-30 mA and the first code over. */
      if(n==6801){
        for(int dx=-255;dx<=255;dx++)for(int balanced=0;balanced<=1;balanced++){
          MotionRuntime r=s.r;RuntimeInput in=s.in;RuntimeOutput out;MotionUpload u=s.upload;
          in.adc[0]+=dx;if(balanced)in.adc[1]-=dx;
          MiniAdcSample measured;
          assert(MiniAdc_ConvertPrepared(&r.operating_adc_prepared,in.adc,&measured)==MINI_ADC_OK);
          motion_adc_trip.magic=0U;
          const int sum=measured.ma[0]+measured.ma[1]+measured.ma[2];
          RuntimeFault result=MotionRuntime_Step(&r,&in,&u,&out);
          if(abs(measured.ma[0])>150){
            assert(result==RUN_ADC && !out.valid && motion_adc_trip.reason==MOTION_ADC_TRIP_PHASE);
          }else{
            assert(result==RUN_OK && out.valid && r.voltage_residual_streak==(abs(sum)>30));
            if(abs(sum)>30){
              assert(out.foc.ccr[0]==900 && out.foc.ccr[1]==900 && out.foc.ccr[2]==900);
              ++in.seq;in.time_us+=50U;in.ssi_updated=false;
              assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ADC && !out.valid);
              assert(motion_adc_trip.reason==MOTION_ADC_TRIP_RESIDUAL && motion_adc_trip.residual_ma==sum);
            }
          }
        }
        motion_adc_trip.magic=0U;
      }
#endif
      /* #51: reproduce the observed +6/-1/+27 mA frame. The unknown
       * preceding fault is synthesized by duplicating it, not inferred. */
      if(n==30001){
        MotionRuntime r=s.r;RuntimeInput in=s.in;RuntimeOutput out;MotionUpload u=s.upload;
        MiniAdcConfig adc={3254,1200,{2074,2064,2060},1};
        assert(MiniAdc_Prepare(&adc,&r.operating_adc_prepared)==MINI_ADC_OK);
        in.adc[0]=2083;in.adc[1]=2062;in.adc[2]=2101;in.adc[3]=1134;
        assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_OK && out.valid && r.voltage_residual_streak);
        assert(out.foc.ccr[0]==900 && out.foc.ccr[1]==900 && out.foc.ccr[2]==900);
        ++in.seq;in.time_us+=50U;in.ssi_updated=false;
        assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ADC && !out.valid && !r.motor.running);
        assert(motion_adc_trip.reason==MOTION_ADC_TRIP_RESIDUAL && motion_adc_trip.residual_ma==32);
      }
      if(n==59001){
        /* #51, ADC1 UVW, measured frames 126793 and 126794. Replay the
         * two raw samples in order with a fresh first-fault latch. */
        MotionRuntime r=s.r;RuntimeInput in=s.in;RuntimeOutput out;MotionUpload u=s.upload;
        MiniAdcConfig adc={3254,1200,{2074,2061,2061},1};
        assert(MiniAdc_Prepare(&adc,&r.operating_adc_prepared)==MINI_ADC_OK);
        motion_adc_trip.magic=0U;
        in.adc[0]=2082;in.adc[1]=2058;in.adc[2]=2113;in.adc[3]=1099;
        assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_OK && out.valid && r.voltage_residual_streak);
        assert(out.foc.ccr[0]==900 && out.foc.ccr[1]==900 && out.foc.ccr[2]==900);
        ++in.seq;in.time_us+=50U;in.ssi_updated=false;
        in.adc[0]=2181;in.adc[1]=2076;in.adc[2]=2053;
        assert(MotionRuntime_Step(&r,&in,&u,&out)==RUN_ADC && !out.valid && !r.motor.running);
        assert(motion_adc_trip.reason==MOTION_ADC_TRIP_RESIDUAL && motion_adc_trip.residual_ma==76);
        assert(motion_adc_trip.current_ma[0]==71 && motion_adc_trip.current_ma[1]==10 &&
               motion_adc_trip.current_ma[2]==-5 && motion_adc_trip.seq==in.seq);
      }
      const unsigned cases[]={0,2,8,10}; /* STOP, weak, lost track, both */
      for(unsigned i=0;i<sizeof cases/sizeof cases[0];i++){
        const unsigned mg=cases[i];
        MotionRuntime r=s.r;
        RuntimeInput in=s.in;RuntimeOutput out;
        MotionUpload stop=s.upload;
        if(!mg)stop.commit=MOTION_STOP;
        else {
          uint32_t payload=(6785U<<4)|mg,raw=(payload<<6)|crc6(payload);
          in.ssi[0]=(uint8_t)(raw>>16);in.ssi[1]=(uint8_t)(raw>>8);in.ssi[2]=(uint8_t)raw;
        }
        assert(MotionRuntime_Step(&r,&in,&stop,&out)==(mg?RUN_ENCODER:RUN_OK));
        assert(!out.valid && !r.held_valid && !r.motor.running);
        if(mg)assert(r.last_sensor_mg==mg && r.sensor_fault==MINI_SPI_MAGNET);
      }
    }
    assert(MotionRuntime_Step(&s.r,&s.in,&s.upload,&s.out)==RUN_OK);
    if(s.out.valid){
#ifdef FOCD_SERVO_FIELD
      assert(s.r.field.active);
      assert(s.r.field.d*s.r.field.d+s.r.field.q*s.r.field.q<=ma*ma);
#endif
      int16_t delta=(int16_t)(s.out.foc.phase-previous);
      assert(sign*delta>=0 && sign*delta<=14);
      travel+=delta;
      previous=s.out.foc.phase;
    }
  }
  /* 2 Hz * (3 - 0.25 - 0.75/2 - 0.1) = 4.55 electrical turns. */
  assert(stages==4 && !s.out.valid && !s.r.motor.running);
  assert(sign*travel>=298188 && sign*travel<=298189);
}
#ifdef FOCD_SERVO_FIELD
static void blocked_field(int sign,unsigned angle,unsigned invalid)
{
  Sim s={0};RuntimeConfig c=fixture();
  c.encoderless=c.sensor_tracking=c.operating_zero_valid=true;
  c.adc=(MiniAdcConfig){3256,1200,{2072,2071,2074},1};
  c.foc.min_bus_mv=10350;c.foc.max_bus_mv=12800;
  c.foc.max_voltage_mv=400;c.foc.max_current_ma=150;
  c.motion.max_speed=40000;c.motion.max_current=125;
  for(unsigned i=0;i<3;i++)c.operating_zero[i]=c.adc.zero[i];
  assert(MotionRuntime_Init(&s.r,&c)==RUN_OK);
  s.r.electrical.qualified=true;s.r.electrical.identity_map=invalid!=1;
  s.r.electrical.state=ENCODERLESS_QUALIFIED;
  s.in=(RuntimeInput){.fresh=true,.driver_ok=true,.calibration_valid=true,.ssi_idle_high=true,
                        .adc={2072,2071,2074,1165}};
  encoder_frame((uint16_t)angle,s.in.ssi);
  uint16_t phase=(uint16_t)((angle-SERVO_RIPPLE_ZERO_COUNT)*FIELD_PHASE_PER_COUNT);
  if(invalid==2)phase+=2048U;
  if(invalid==3)command(&s,1,MOT_OPENLOOP,sign*((125<<16)|2000),3000);
  else command(&s,1,MOT_ALIGN,(125<<16)|phase,500);
  for(uint32_t n=1;n<=32000;n++){
    if(n==10101){
      assert(!s.r.motor.running && !s.out.valid && s.r.field.anchored);
      command(&s,2,MOT_OPENLOOP,sign*((125<<16)|2000),3000);
    }
    s.in.seq=n;s.in.time_us=n*50U;s.in.ssi_updated=(n&1U)!=0;s.in.pwm_active=s.out.valid;
    if(n%400U==0U)++s.upload.heartbeat;
    RuntimeFault f=MotionRuntime_Step(&s.r,&s.in,&s.upload,&s.out);
    if(f){
      assert(!s.out.valid && !s.r.held_valid && !s.r.motor.running);
      if(invalid)assert(f==RUN_ENCODERLESS && n<=4U);
      else assert(f==RUN_MOTION && s.r.motor.fault==MOT_TRACKING && n>23000 && n<25000);
      return;
    }
    assert(!invalid || !s.out.valid);
  }
  assert(0 && "blocked field not stopped");
}
#endif
#endif

#ifdef FOCD_SERVO_PAIRED_ADC
/* Board register replay is tested by servo_paired_adc. This fixture
 * supplies fused samples at the runtime boundary only. */
ResidualLog *servo_residual_log;
void MotionBoard_RecordPair(unsigned slot){(void)slot;assert(0);}
#endif
int main(void)
{
#ifdef FOCD_MOTION_SERVO
  for(int sign=-1;sign<=1;sign+=2){
    electrical_3s(sign,120);
    electrical_3s(sign,125);
#ifdef FOCD_SERVO_FIELD
    for(unsigned bad=0;bad<=3;bad++)blocked_field(sign,16382,bad);
    blocked_field(sign,1090,0);
    blocked_field(sign,6523,0);
#ifdef FOCD_SERVO_PAIRED_ADC
    blocked_field(sign,15197,0);
    blocked_field(sign,15206,0);
#endif
#endif
  }
#ifdef FOCD_SERVO_PAIRED_ADC
  RuntimeConfig unsupported=fixture();MotionRuntime runtime;
  assert(MotionRuntime_Init(&runtime,&unsupported)==RUN_CONFIG);
  return 0; /* MOL3 only. Mechanical installation profiles are rejected. */
#endif
  /* Both offset sets share the same gain and VDDA. Check every LUT entry
   * against the original converter, including exact half-code rounding. */
  for(unsigned mv=2400;mv<=3600;mv++){
    RuntimeConfig c=fixture();MotionRuntime r;
    c.adc.gain_mv_per_a=1200;c.adc.vdda_mv=(uint16_t)mv;
    c.operating_zero_valid=true;
    for(unsigned i=0;i<3;i++)c.operating_zero[i]=c.adc.zero[i]+7;
    assert(MotionRuntime_Init(&r,&c)==RUN_OK && r.adc_lut_ready);
    for(unsigned n=0;n<256;n++){
      uint16_t counts[4]={c.adc.zero[0]+n,c.adc.zero[1]-n,c.adc.zero[2],1120};
      MiniAdcSample a;
      assert(MiniAdc_ConvertPrepared(&r.adc_prepared,counts,&a)==MINI_ADC_OK);
      assert(a.ma[0]==r.adc_magnitude[n] && a.ma[1]==-r.adc_magnitude[n]);
    }
  }
#endif
#if defined(FOCD_MOTION_SERVO) && FOCD_SERVO_RIPPLE_MA
  /* Full-turn calibration is direction-specific. Opposite halves have
   * independently identified peaks, with different preview magnitudes. */
  static const int cases[][3]={
    {15827,-1,3600},{7635,-1,3350},{837,-1,3300},{10461,1,3300},
    {15827,1,0},{7635,1,0},{837,1,0},{10461,-1,0},{837+8192,-1,0}
  };
  for(unsigned i=0;i<sizeof cases/sizeof cases[0];i++){
    Sim s;init(&s);
    s.position=cases[i][0];
    s.cfg.motion.max_speed=8000;
    s.cfg.foc.zero_count=SERVO_RIPPLE_ZERO_COUNT;s.cfg.foc.min_bus_mv=10350;
    assert(RlPlant_Init(&s.electrical,2.5,280e-6,12200));
    assert(MotionRuntime_Init(&s.r,&s.cfg)==RUN_OK);
    int sign=cases[i][1],peak=cases[i][2];
    command(&s,1,MOT_VELOCITY,sign*1500,1000);
    assert(tick(&s,0)==RUN_OK);
    s.r.motor.velocity=sign*1500;
    for(unsigned n=1;n<=25;n++)assert(tick(&s,n)==RUN_OK);
    if(peak)assert(sign*s.r.motor.ripple_ma==125);
    else assert(abs(s.r.motor.ripple_ma)<=FOCD_SERVO_RIPPLE_MA);
    assert(s.r.motor.crest_cps==(peak?sign*(peak-1500):0));
    assert(abs(s.r.motor.iq)<=s.cfg.motion.max_current);
    s.upload.commit=MOTION_STOP;
    assert(tick(&s,26)==RUN_OK && !s.out.valid && !s.r.motor.crest_cps);
  }
  /* Fixed positions on opposite map lobes, after the phase trim. */
  for(int i=0;i<=125;i++){
    assert(Servo_QFeedforward(i)==-Servo_QFeedforward(-i));
    assert(Servo_QFeedforward(i)<=233);
    if(i)assert(Servo_QFeedforward(i)>Servo_QFeedforward(i-1));
  }
  for(unsigned j=0;j<8;j++){
    Sim s;init(&s);
    s.position=j==1?5808:4162;
    s.cfg.foc.zero_count=SERVO_RIPPLE_ZERO_COUNT+(j==6);
    if(j!=2){
      s.cfg.foc.min_bus_mv=10350;
      assert(RlPlant_Init(&s.electrical,2.5,280e-6,12300));
    }
    if(j==3)s.cfg.foc.direction=-1;
    s.cfg.motion.max_current=9;
    s.cfg.motion.current_slew=5000;
    assert(MotionRuntime_Init(&s.r,&s.cfg)==RUN_OK);
    command(&s,1,j==4?MOT_HAPTIC:j==5?MOT_POSITION:MOT_VELOCITY,
            j<4 || j==6?1500:j==5?4162:0,1000);
    for(unsigned n=0;n<23;n++)assert(tick(&s,n)==RUN_OK);
    assert(s.r.motor.ripple_ma==0);
    if(j<4 || j==6){s.r.motor.velocity=1100;s.r.motor.target=1100;}
    for(unsigned n=23;n<43;n++){
      assert(tick(&s,n)==RUN_OK);
      assert(abs(s.r.motor.iq)<=9);
    }
    assert(s.r.motor.ripple_ready==(j<2));
    assert(s.r.motor.ripple_ma==(j==0?-52:j==1?58:0));
    s.upload.commit=MOTION_STOP;
    assert(tick(&s,43)==RUN_OK && !s.out.valid && !s.r.motor.ripple_ma);
  }
#endif
#ifdef FOCD_MOTION_SERVO
  for(int sign=-1;sign<=1;sign+=2){
    Sim s;init(&s);
    assert(RlPlant_Init(&s.electrical,2.5,280e-6,11700));
    command(&s,1,MOT_CURRENT,sign*40,500);
    for(unsigned n=0;n<1000;n++)assert(tick(&s,n)==RUN_OK);
    assert(s.out.valid && abs(s.out.foc.iq_ma-sign*40)<10);
    s.upload.commit=MOTION_STOP;assert(tick(&s,1000)==RUN_OK && !s.out.valid);
    init(&s);
    assert(RlPlant_Init(&s.electrical,2.5,280e-6,11700));
    command(&s,1,MOT_HAPTIC,0,5000);
    for(unsigned n=0;n<80000;n++){
      if(n && n%400U==380U)s.upload.heartbeat=n/400U+2U;
      if(n>=1000 && n<21000)s.position+=sign*0.05;
      assert(tick(&s,n)==RUN_OK && abs(s.r.motor.iq)<=50);
      if(n==21000)assert(s.r.motor.iq*sign<0);
    }
    printf("spring: imposed %+d counts, end error %.1f counts\n",sign*1000,s.position-7000);
    assert(fabs(s.position-7000)<70);
    s.upload.commit=MOTION_STOP;assert(tick(&s,80000)==RUN_OK && !s.out.valid);
  }
#endif
  for(int encoder=-1;encoder<=1;encoder+=2)
    for(int direction=-1;direction<=1;direction+=2)run_full_turns(direction,encoder);
  for(int direction=-1;direction<=1;direction+=2)
  {
    run_velocity(500,1,direction); run_velocity(-500,1,direction);
    run_position(MOT_POSITION,8200,1,direction);
    run_position(MOT_RELATIVE,-600,1,direction);
  }
  {
    Sim s; init(&s); command(&s,1,MOT_VELOCITY,400,3000);
    for(uint32_t n=0;n<8000;n++)
    {
      if(n && n%400U==380U) s.upload.heartbeat=n/400U+2U;
      assert(tick(&s,n)==RUN_OK);
    }
    assert(s.r.motor.running && s.out.valid);
    s.upload.commit=MOTION_STOP;
    assert(tick(&s,8000)==RUN_OK);
    assert(!s.r.motor.running && !s.out.valid && !s.r.motor.iq && !s.upload.commit);
    double stopped=s.position;
    double initial_speed=fabs(s.omega);
    for(uint32_t n=8001;n<8400;n++)assert(tick(&s,n)==RUN_OK);
    assert(fabs(s.position-stopped)>1.0 && fabs(s.position-stopped)<20.0);
    assert(fabs(s.omega)<initial_speed);
    printf("stop: output disabled; residual travel %.2f counts\n",s.position-stopped);
  }
  {
    Sim s; init(&s); command(&s,1,MOT_VELOCITY,400,3000);
    RuntimeFault rc=RUN_OK;
    for(uint32_t n=0;n<2400 && rc==RUN_OK;n++)rc=tick(&s,n); /* 120 ms, no heartbeat refresh */
    assert(rc==RUN_MOTION);
    assert(!s.r.motor.running && !s.out.valid && s.r.motor.fault==MOT_EXPIRED);
    printf("lease loss: stopped at %u ms with MOT_EXPIRED\n",s.r.elapsed_ms);
  }
  puts("PASS: pure simulation, MotionRuntime + mailbox + MiniFoc + encoder/ADC + R-L mechanics");
}
