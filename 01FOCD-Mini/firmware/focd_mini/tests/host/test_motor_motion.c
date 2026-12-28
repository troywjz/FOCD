#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "motor_motion.h"
static const MotionConfig config={100,10000,10000,20000,10000,-100000,100000,100,3000,4096,512,4};
static MotionFeedback feedback={0,0,true,true,true,true};
static MotionFault checked_step(MotorMotion *m,uint32_t now,const MotionFeedback *f,MotionOutput *out)
{
  if(!m || !out)return MotorMotion_Step(m,now,f,out);
  MotorMotion copy=*m;
  MotionFault a=MotorMotion_Step(m,now,f,out),b=MotorMotion_Update(&copy,now,f);
  assert(a==b && m->mode==copy.mode && m->fault==copy.fault && m->running==copy.running);
  assert(m->iq==copy.iq && m->velocity==copy.velocity && m->target==copy.target);
  assert(m->integral_q12==copy.integral_q12 && m->speed_fraction==copy.speed_fraction &&
         m->current_fraction==copy.current_fraction && m->last_at==copy.last_at);
  assert(m->seq==copy.seq && m->lease_at==copy.lease_at && m->started_at==copy.started_at &&
         m->duration==copy.duration && m->seen==copy.seen && m->electrical_qualified==copy.electrical_qualified);
  return a;
}
#define MotorMotion_Step checked_step
static void plant(MotionMode mode,int target)
{
  MotorMotion m; MotionOutput out;
  feedback.position=feedback.speed=0;
  assert(!MotorMotion_Init(&m,&config));
  MotionCommand cmd={UINT32_MAX,mode,target,8000};
  assert(!MotorMotion_Command(&m,UINT32_MAX-10,&cmd,&feedback));
  double speed=0,position=0;
  int previous=0;
  for(unsigned t=1;t<=8000;t++)
  {
    uint32_t now=UINT32_MAX-10+t;
    if(t%25==0)assert(!MotorMotion_Heartbeat(&m,now,cmd.seq));
    assert(!MotorMotion_Step(&m,now,&feedback,&out));
    if(t==8000){assert(!out.valid && !m.iq);break;}
    assert(out.valid && abs(out.iq_ma)<=100 && abs(out.iq_ma-previous)<=10);
    previous=out.iq_ma;
    speed+=(out.iq_ma*20-speed)*0.02;
    position+=speed/1000;
    feedback.speed=(int)speed;feedback.position=(int)position;
  }
  printf("mode %u target %d simulated position %d speed %d\n",mode,target,feedback.position,feedback.speed);
  if(mode==MOT_VELOCITY)assert(abs(feedback.speed-target)<5);
  if(mode>=MOT_POSITION)assert(abs(feedback.position-target)<8);
}
int main(void)
{
  plant(MOT_VELOCITY,1000);plant(MOT_VELOCITY,-1000);
  plant(MOT_POSITION,2000);plant(MOT_RELATIVE,-2000);
  {
    MotorMotion m;MotionOutput o;
    feedback=(MotionFeedback){1200,0,true,true,true,true};
    assert(!MotorMotion_Init(&m,&config));
    MotionCommand c={17,MOT_CURRENT,80,50};
    assert(!MotorMotion_Command(&m,0,&c,&feedback));
    for(unsigned t=1;t<=10;t++)assert(!MotorMotion_Step(&m,t,&feedback,&o));
    assert(o.valid && o.iq_ma==80);
    c=(MotionCommand){18,MOT_RELATIVE,-200,50};
    assert(!MotorMotion_Command(&m,10,&c,&feedback));
    assert(m.target==1000 && m.integral_q12==0);
    assert(!MotorMotion_Step(&m,11,&feedback,&o));
    assert(o.iq_ma>=70); /* mode change retains the current slew bound */
    c=(MotionCommand){19,MOT_DISABLED,0,0};
    assert(!MotorMotion_Command(&m,11,&c,NULL));
    assert(!MotorMotion_Step(&m,12,&feedback,&o) && !o.valid && !o.iq_ma);
    c=(MotionCommand){19,MOT_CURRENT,-100,1};
    assert(!MotorMotion_Command(&m,12,&c,&feedback));
    assert(!MotorMotion_Step(&m,13,&feedback,&o) && !o.valid);
    assert(!m.running);
  }
  for(unsigned i=0;i<7;i++)
  {
    MotorMotion m;MotionOutput out;
    feedback=(MotionFeedback){0,0,true,true,true,true};
    assert(!MotorMotion_Init(&m,&config));MotionCommand c={0,MOT_CURRENT,50,500};
    assert(!MotorMotion_Command(&m,0,&c,&feedback));
    if(i==0)feedback.encoder_ok=false;
    if(i==1)feedback.calibrated=false;
    if(i==2)feedback.current_ok=false;
    if(i==3)feedback.position=100001;
    if(i<4)assert(MotorMotion_Step(&m,1,&feedback,&out)!=MOT_OK);
    if(i==4)assert(MotorMotion_Step(&m,2,&feedback,&out)==MOT_TIMING);
    if(i==5)assert(MotorMotion_Heartbeat(&m,100,0)==MOT_EXPIRED);
    if(i==6)assert(MotorMotion_Command(&m,1,&c,&feedback)==MOT_ORDER);
    assert(!m.running && !m.iq && m.fault);
    assert(MotorMotion_Step(&m,3,&feedback,&out)!=MOT_OK && !out.valid && !out.iq_ma);
    MotorMotion_Stop(&m);assert(m.fault);
  }
  puts("PASS: mode loops, ramps, limits, clock wrap and latched failures");
}
