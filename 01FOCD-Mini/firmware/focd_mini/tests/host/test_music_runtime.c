#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "motion_runtime.h"
#include "rl_plant.h"

typedef struct {
  MotionRuntime runtime;
  RuntimeInput input;
  RuntimeOutput output;
  RlPlant plant;
  volatile MotionUpload motion;
  volatile MotionMusicUpload music;
  uint32_t frame;
} Fixture;

static RuntimeConfig config(void)
{
  RuntimeConfig c={.calibration_valid=true,
    .foc={.zero_count=211,.pole_pairs=7,.direction=1,.max_delta_count=128,
          .min_bus_mv=6900,.max_bus_mv=8400,.max_current_ma=120,.max_residual_ma=30,
          .max_voltage_mv=300,.guard_ticks=90,.kp_q12=2458,.ki_step_q12=512},
    .adc={3300,300,{2046,2051,2049},1},
    .motion={100,10000,10000,20000,10000,-100000,100000,100,3000,4096,512,4}};
  return c;
}

static void fixture_init(Fixture *f)
{
  *f=(Fixture){0};
  RuntimeConfig c=config();
  assert(MotionRuntime_Init(&f->runtime,&c)==RUN_OK);
  assert(RlPlant_Init(&f->plant,2.5,280e-6,7600));
  f->runtime.music_upload=&f->music;
  f->input=(RuntimeInput){.fresh=true,.driver_ok=true,.calibration_valid=true,
                          .ssi={0x48,0xd0,0x12}};
}

static RuntimeFault step(Fixture *f)
{
  f->input.seq=f->frame;
  f->input.time_us=f->frame*50U;
  assert(RlPlant_Sample(&f->plant,f->input.adc));
  RuntimeFault rc=MotionRuntime_Step(&f->runtime,&f->input,&f->motion,&f->output);
  const uint16_t neutral[3]={MINI_FOC_ARR/2U,MINI_FOC_ARR/2U,MINI_FOC_ARR/2U};
  assert(RlPlant_Advance(&f->plant,f->output.valid?f->output.foc.ccr:neutral));
  ++f->frame;
  return rc;
}

static void frames(Fixture *f,unsigned count,RuntimeFault expected)
{
  for(unsigned i=0;i<count;i++) assert(step(f)==expected);
}

static void music_seal(MotionMusicUpload *p)
{
  p->commit=0U;
  p->check=MotionMusic_Check(p);
  p->commit=MOTION_MUSIC_COMMIT;
}

static void write_music(Fixture *f,MotionMusicUpload p)
{
  f->music=p;
  /* Drive to the next actual 1 ms runtime mailbox poll. */
  unsigned remain=(23U-f->runtime.frames)%20U;
  if(!remain)remain=20U;
  if(!f->runtime.slow_started)remain+=20U;
  frames(f,remain,RUN_OK);
  assert(f->music.commit==0U);
}

static MotionMusicUpload init_music(uint32_t session,uint32_t total,uint32_t end)
{
  MotionMusicUpload p={0};
  p.session=session;p.seq=1U;p.op=1U;p.total=total;p.end_tick=end;p.budget=127U;
  music_seal(&p);return p;
}

static MotionMusicUpload append_music(uint32_t session,uint32_t seq,uint32_t first,
                                      uint32_t count,uint32_t total,uint32_t end,
                                      const MotionMusicEventWord *events)
{
  MotionMusicUpload p={0};
  p.session=session;p.seq=seq;p.op=2U;p.first=first;p.count=count;
  p.total=total;p.end_tick=end;p.budget=127U;
  for(uint32_t i=0;i<count;i++)p.events[i]=events[i];
  music_seal(&p);return p;
}

static void start_command(Fixture *f,uint32_t session,uint32_t seq,int32_t peak,uint32_t duration)
{
  MotionUpload p={MOTION_COMMIT,session,seq,MOT_MUSIC,peak,duration,0U,0U};
  p.check=MotionMailbox_Check(&p);
  f->motion=p;
  unsigned remain=20U-f->runtime.frames;
  if(!remain)remain=20U;
  frames(f,remain,RUN_OK);
  assert(f->motion.commit==0U && f->runtime.motor.running && f->runtime.motor.mode==MOT_MUSIC);
  if(!f->runtime.music_started)assert(step(f)==RUN_OK);
  assert(f->runtime.music_started);
}

static void heartbeat_if_polling(Fixture *f)
{
  if(f->runtime.frames==19U && f->runtime.motor.running)
    ++f->motion.heartbeat;
}

static void happy_stream(void)
{
  Fixture f;fixture_init(&f);
  const uint32_t session=0x5101U,total=24U,end=14200U;
  write_music(&f,init_music(session,total,end));
  /* Isolated synthetic pitches and evenly spaced note events. */
  for(uint32_t first=0;first<16U;first+=4U)
  {
    MotionMusicEventWord ev[4];
    for(uint32_t i=0;i<4U;i++)
      ev[i]=(MotionMusicEventWord){(first+i)*600U,400U,
                                   ((first+i)&1U)?660000U:440000U,100U};
    write_music(&f,append_music(session,2U+first/4U,first,4U,total,end,ev));
  }
  start_command(&f,session,1U,20,800U);
  bool positive=false,negative=false;
  double sumsq=0.0;unsigned measured=0;
  uint32_t next_event=16U,next_seq=6U;
  while(f.runtime.motor.running && f.frame<16000U)
  {
    if(f.runtime.frames==19U && next_event<total &&
       f.runtime.music.queue.loaded-f.runtime.music.queue.consumed<=12U)
    {
      MotionMusicEventWord ev[4];
      uint32_t count=total-next_event;
      if(count>MOTION_MUSIC_MAX_BATCH)count=MOTION_MUSIC_MAX_BATCH;
      for(uint32_t i=0;i<count;i++)
        ev[i]=(MotionMusicEventWord){(next_event+i)*600U,400U,
                                     ((next_event+i)&1U)?660000U:440000U,100U};
      f.music=append_music(session,next_seq++,next_event,count,total,end,ev);
      next_event+=count;
    }
    heartbeat_if_polling(&f);
    assert(step(&f)==RUN_OK);
    if(f.output.valid)
    {
      assert(f.output.iq_ref_ma==0);
      int32_t id=f.output.foc.id_ma;
      positive|=id>3;negative|=id< -3;
      sumsq+=(double)id*id;++measured;
    }
  }
  assert(!f.runtime.motor.running && f.runtime.motor.mode==MOT_DISABLED);
  assert(f.runtime.music.state==MOTION_MUSIC_DONE && f.runtime.music.queue.consumed==total);
  assert(next_event==total && measured>10000U && positive && negative);
  assert(sqrt(sumsq/measured)<30.0);
  assert(!f.output.valid && !f.runtime.foc.integral_q12[0] && !f.runtime.foc.integral_q12[1]);
}

static void missing_score_is_rejected(void)
{
  Fixture f;fixture_init(&f);
  MotionUpload p={MOTION_COMMIT,0x5201U,1U,MOT_MUSIC,20,100U,0U,0U};
  p.check=MotionMailbox_Check(&p);
  f.motion=p;
  unsigned remain=20U-f.runtime.frames;
  assert(remain==20U);
  frames(&f,remain-1U,RUN_OK);
  assert(step(&f)==RUN_OK && !f.output.valid); /* Admission slot stays Hi-Z. */
  assert(step(&f)==RUN_MUSIC);
  assert(!f.runtime.motor.running && !f.output.valid);
}

static void corrupt_append_faults_running_music(void)
{
  Fixture f;fixture_init(&f);
  const uint32_t session=0x5301U,end=1000U;
  write_music(&f,init_music(session,2U,end));
  const MotionMusicEventWord ev[2]={{0U,500U,440000U,90U},{500U,500U,660000U,90U}};
  write_music(&f,append_music(session,2U,0U,2U,2U,end,ev));
  start_command(&f,session,1U,20,100U);
  MotionMusicUpload bad=append_music(session,3U,2U,1U,2U,end,ev);
  bad.check^=1U;
  f.music=bad;
  unsigned remain=(23U-f.runtime.frames)%20U;
  if(!remain)remain=20U;
  if(!f.runtime.slow_started)remain+=20U;
  frames(&f,remain-1U,RUN_OK);
  assert(step(&f)==RUN_MUSIC);
  assert(!f.output.valid && !f.runtime.motor.running && f.runtime.music.fault==MOTION_MUSIC_FAULT_PACKET);
}

static void ordinary_stop_is_fast_and_clears_music(void)
{
  Fixture f;fixture_init(&f);
  const uint32_t session=0x5401U,end=2000U;
  write_music(&f,init_music(session,2U,end));
  const MotionMusicEventWord ev[2]={{0U,1000U,440000U,90U},{1000U,1000U,660000U,90U}};
  write_music(&f,append_music(session,2U,0U,2U,2U,end,ev));
  start_command(&f,session,1U,20,150U);
  frames(&f,10U,RUN_OK);
  f.motion.commit=MOTION_STOP;
  assert(step(&f)==RUN_OK);
  assert(!f.motion.commit && !f.runtime.motor.running && !f.output.valid);
  assert(f.runtime.music.state==MOTION_MUSIC_STOPPED && !f.runtime.music.score.queue);
}

static void common_protection_paths(void)
{
  for(unsigned fault=0;fault<4;fault++)
  {
    Fixture f;fixture_init(&f);
    uint32_t session=0x6000+fault;
    write_music(&f,init_music(session,1,8000));
    const MotionMusicEventWord note={0,8000,440000,96};
    write_music(&f,append_music(session,2,0,1,1,8000,&note));
    start_command(&f,session,1,20,450);
    if(fault==0)
    {
      RuntimeFault rc=RUN_OK;
      for(unsigned i=0;i<2200 && !rc;i++)rc=step(&f);
      assert(rc==RUN_MOTION && f.runtime.motor.fault==MOT_EXPIRED);
    }
    if(fault==1)
    {
      f.input.ssi[2]^=1;
      assert(step(&f)==RUN_ENCODER);
    }
    if(fault==2)
    {
      /* A valid, continuous angle update can still exceed the sound anchor. */
      uint32_t payload=((4660U+65U)<<4),rem=payload<<6;
      for(int i=23;i>=6;i--)if(rem&(1U<<i))rem^=0x43U<<(i-6);
      uint32_t raw=(payload<<6)|(rem&63U);
      f.input.ssi[0]=(uint8_t)(raw>>16);f.input.ssi[1]=(uint8_t)(raw>>8);f.input.ssi[2]=(uint8_t)raw;
      assert(step(&f)==RUN_MUSIC);
    }
    if(fault==3)
    {
      MotionUpload p={MOTION_COMMIT,session,2,MOT_VELOCITY,0,100,1,0};
      p.check=MotionMailbox_Check(&p);f.motion=p;
      unsigned remain=20U-f.runtime.frames;
      frames(&f,remain-1,RUN_OK);
      assert(step(&f)==RUN_MOTION && f.runtime.motor.fault==MOT_ORDER);
    }
    assert(!f.output.valid && !f.runtime.motor.running);
  }
}

int main(void)
{
  happy_stream();
  corrupt_append_faults_running_music();
  ordinary_stop_is_fast_and_clears_music();
  missing_score_is_rejected();
  common_protection_paths();
  puts("PASS: runtime music upload, streaming, real MiniFoc/RL feedback, STOP and fault paths");
  return 0;
}
