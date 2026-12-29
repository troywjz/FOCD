#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "motion_runtime.h"
#include "rl_plant.h"

static void set_sensor(RuntimeInput *in,uint32_t counts,uint8_t mg)
{
  uint32_t data=((counts&16383U)<<4)|mg,crc=0;
  for(int i=17;i>=0;i--) {
    unsigned x=((data>>i)^(crc>>5))&1U;
    crc=((crc<<1)&63U)^(x?3U:0U);
  }
  data=(data<<6)|crc;
  in->ssi[0]=data>>16;in->ssi[1]=data>>8;in->ssi[2]=data;
}

static void test_stream(unsigned scenario)
{
  RuntimeConfig c={.encoderless=true,.sensor_tracking=true,.control_divider=2,
    .calibration_valid=true,.operating_zero_valid=true,.operating_zero={2048,2048,2048},
    .adc={3300,1200,{2048,2048,2048},1},
    .foc={.pole_pairs=1,.direction=1,.max_delta_count=128,.min_bus_mv=10350,
      .max_bus_mv=12800,.max_current_ma=200,.max_residual_ma=30,
      .max_voltage_mv=400,.guard_ticks=90,.kp_q12=2458,.ki_step_q12=1024},
    .motion={100,3000,10000,12000,10000,-100000,100000,100,3000,4096,512,4}};
  MotionRuntime r;
  const bool spin=scenario>=5;
  RlPlant plant;
  if(spin) {
    c.motion.max_position=RECITAL_POSITION_MAX;
    c.motion.max_speed=40000;
    if(scenario==8){c.foc.min_bus_mv=6900;c.foc.max_bus_mv=8500;}
    assert(RlPlant_Init(&plant,2.0,280e-6,scenario==8?8000:12100));
    c.adc.gain_mv_per_a=300;
    c.operating_zero[0]=2046;c.operating_zero[1]=2051;c.operating_zero[2]=2049;
  }
  c.allow_weak_magnet=scenario==10;
  assert(MotionRuntime_Init(&r,&c)==RUN_OK);
  if(scenario==10){
    RuntimeInput in={.fresh=true,.driver_ok=true,.calibration_valid=true,.ssi_idle_high=true,
      .adc={2048,2048,2048,1160}};
    RuntimeOutput out;
    MotionUpload idle={0};
    for(uint32_t n=1;n<=12001;n++){
      /* Idle SSI jitter, then a real 1000 counts/s drift, then loss of track. */
      in.seq=n;in.time_us=n*50U;in.ssi_updated=n%2;
      uint32_t angle=7900U+(n/20U%2U)*20U+(n>6000U?(n-6000U)/20U:0U);
      set_sensor(&in,angle,n==12001U?10U:2U);
      assert(MotionRuntime_Step(&r,&in,&idle,&out)==(n==12001U?RUN_ENCODER:RUN_OK));
      assert(!out.valid);
      if(n>4000U&&n<6000U)assert(r.feedback.speed>=-128&&r.feedback.speed<=128);
      if(n>10000U&&n<12000U)assert(r.feedback.speed>800);
    }
    return;
  }
  r.music_prepare_in_main=true;
  r.electrical.qualified=true;r.electrical.identity_map=true;
  MotionMusic *m=&r.music;
  MotionMusicUpload packet={.session=1,.seq=1,.op=1,.total=4,.end_tick=1199,.budget=400};
  if(spin)packet.end_tick=200000;
  packet.check=MotionMusic_Check(&packet);packet.commit=MOTION_MUSIC_COMMIT;
  assert(MotionMusic_Poll(m,&packet,true));
  packet.seq=2;packet.op=2;packet.count=4;
  for(unsigned i=0;i<4;i++)
    packet.events[i]=(MotionMusicEventWord){0,packet.end_tick,400000+i*50000,100};
  if(scenario==4)packet.events[1].freq_mhz=5000000;
  packet.check=MotionMusic_Check(&packet);packet.commit=MOTION_MUSIC_COMMIT;
  if(scenario==4){
    assert(!MotionMusic_Poll(m,&packet,true));
    assert(!m->queue.loaded && m->state==MOTION_MUSIC_FAULT);
    return;
  }
  assert(MotionMusic_Poll(m,&packet,true));
  assert(m->queue.slots[0].freq_mhz==800000U);
  assert(m->queue.slots[0].duration_ticks==(packet.end_tick+1U)/2U);
  MotionUpload cmd={MOTION_COMMIT,1,1,MOT_STATOR_MUSIC,40,95,1,0};
  if(spin){cmd.mode=MOT_ROTATING_MUSIC;cmd.duration_ms=10030;cmd.target=100;}
  cmd.check=MotionMailbox_Check(&cmd);
  RuntimeInput in={.fresh=true,.driver_ok=true,.calibration_valid=true,.ssi_idle_high=true,
                   .ssi={6,56,5}, /* stationary count 398 + CRC */
                   .adc={2048,2048,2048,1160}};
  RuntimeOutput out;
  unsigned active=0;
  for(unsigned n=1;n<=(spin?200450U:1650U);n++){
    in.seq=n;in.time_us=n*50;in.ssi_updated=n%2;
    if(spin) {
      double t=(double)n/20000.0-0.25;
      double distance=t<=0?0:t<0.75?t*t/1.5:t<8.75?t-0.375:
        t<9.5?8.75-(9.5-t)*(9.5-t)/1.5:8.75;
      set_sensor(&in,16000+(scenario==6?0:(unsigned)(distance*RECITAL_FIELD_HZ*16384.0/7)),0);
      assert(RlPlant_Sample(&plant,in.adc));
      if(scenario==9 && n>=50000 && n<=50001)in.adc[0]+=17;
      if((n==40000 || n==40009 || n==40017) && scenario==5)in.adc[0]+=17;
      if(n%400==0)++cmd.heartbeat;
      if(scenario==7 && n==21000)cmd.commit=MOTION_STOP;
    }
    if(scenario==1 && n==300)cmd.commit=MOTION_STOP;
    if(scenario==2 && n>300)in.adc[0]=2600;
    if(scenario!=3 || n<100)MotionRuntime_PrepareMusic(&r);
    RuntimeFault f=MotionRuntime_Step(&r,&in,&cmd,&out);
    if(f){
      fprintf(stderr,"case=%u frame=%u runtime=%u motor=%u music=%u state=%u adc=%u foc=%u sensor=%u\n",
              scenario,n,f,r.motor.fault,m->fault,m->state,r.adc_fault,r.foc_fault,r.sensor_fault);
      assert(!out.valid&&!r.motor.running);
      assert((scenario==2&&f==RUN_ADC)||(scenario==3&&f==RUN_MUSIC)||
             (scenario==6&&f==RUN_MUSIC&&n>9500&&n<11000)||
             (scenario==8&&f==RUN_MUSIC&&active==0&&r.foc.cfg.max_voltage_mv==400)||
             (scenario==9&&f==RUN_ADC&&n==50001));
      return;
    }
    if(n>=300&&scenario==1)assert(!out.valid);
    if((n==40000 || n==40009 || n==40017) && scenario==5) {
      assert(motion_voltage_residual_events==(n==40000?1U:n==40009?2U:3U) && out.valid);
      for(unsigned i=0;i<3;i++)assert(out.foc.ccr[i]==900);
    }
    in.pwm_active=out.valid;
    if(out.valid)assert(r.foc.cfg.max_voltage_mv==(spin?RECITAL_ROTATE_MV:400));
    if(spin){
      const uint16_t neutral[]={900,900,900};
      assert(RlPlant_Advance(&plant,out.valid?out.foc.ccr:neutral));
      if(scenario==7 && n==21000){
        assert(!out.valid && !r.motor.running && m->state==MOTION_MUSIC_STOPPED);
        return;
      }
    }
    if(out.valid)active++;
  }
  assert(active>100);
  if(spin)assert(scenario==5 && m->played==200000 && m->state==MOTION_MUSIC_DONE &&
                 r.feedback.position>18000 && !out.valid);
  else if(scenario==1)assert(m->state==MOTION_MUSIC_STOPPED);
  else assert(!scenario && m->state==MOTION_MUSIC_DONE && m->played==1199 &&
              m->queue.consumed==4 && !m->tail_ticks && !out.valid);
}
static void compare_mixer(void)
{
  /* Stagger starts and releases across group boundaries and ring wraps. */
  MotionMusic m;
  MotionMusic_Init(&m);
  MotionMusicUpload u={.session=1,.seq=1,.op=1,.total=4,.end_tick=8001,.budget=400};
  u.check=MotionMusic_Check(&u);u.commit=MOTION_MUSIC_COMMIT;
  assert(MotionMusic_Poll(&m,&u,true));
  u.seq=2;u.op=2;u.count=4;
  for(unsigned i=0;i<4;i++){
    unsigned start=19*i;
    u.events[i]=(MotionMusicEventWord){start,8001-start-i*91,300000+50000*i,100};
  }
  u.check=MotionMusic_Check(&u);u.commit=MOTION_MUSIC_COMMIT;
  assert(MotionMusic_Poll(&m,&u,true));
  m.rotating=true;
  assert(MotionMusic_Start(&m,1,100));
  MiniScore scalar=m.score;
  MiniEventQueue queue=m.queue;
  scalar.queue=&queue;
  for(unsigned i=0;i<4001;i++){
    if(i%11==0)MotionMusic_Render(&m);
    int32_t expected=Recital_Level(MiniScore_Next(&scalar),400,100);
    assert(MotionMusic_Next(&m)==expected);
  }
  assert(m.state==MOTION_MUSIC_DONE && m.tick==8001 && m.queue.consumed==4);
}
int main(void){
  compare_mixer();
  for(int v=-100;v<=100;v++){
    assert(Recital_Level(v,192,100)==v);
    assert(Recital_Level(v,384,100)==(v>50?100:v< -50?-100:2*v));
    for(int b=127;b<=508;b++){
      int a=Recital_Level(v,b,100);
      assert(a>=-100 && a<=100 && a==-Recital_Level(-v,b,100));
    }
  }
  /* Transform back to stator coordinates over every electrical phase. */
  for(unsigned p=0;p<65536;p++){
    int32_t s=MiniFoc_SinQ15(p),c=MiniFoc_SinQ15((uint16_t)(p+16384U));
    for(int a=-RECITAL_AUDIO_MA;a<=RECITAL_AUDIO_MA;a++) {
      int32_t d=Recital_Project(a,c),q=Recital_Project(a,-s);
      int32_t alpha=d*c-q*s-32768*a,beta=d*s+q*c;
      assert(alpha>-32768 && alpha<32768 && beta>-32768 && beta<32768);
      assert(q>=-RECITAL_AUDIO_MA && q<=RECITAL_AUDIO_MA);
    }
  }
  const uint32_t ends[]={20000,30003,40000,5613333,5700000};
  for(unsigned i=0;i<sizeof ends/sizeof *ends;i++){
    uint32_t end=ends[i],last=0;
    for(uint32_t t=0;t<=end;t++){
      uint32_t phase=Recital_Advance(t,end);
      assert(phase>=last && phase-last<=24U);
      last=phase;
    }
    assert(last/(4*RECITAL_PAIRS)+16383+RECITAL_MAX_TRACK_ERROR<=RECITAL_POSITION_MAX);
    if(end>=40000)assert(last==(uint64_t)(end-25000)*65536*RECITAL_FIELD_HZ/20000);
  }
  for(unsigned i=0;i<11;i++)test_stream(i);
  return 0;
}
