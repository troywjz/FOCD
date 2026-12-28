#undef NDEBUG
#include "motion_music.h"
#include <assert.h>
static unsigned inject;
static volatile MotionMusicUpload *upload;
static void before_publish(MotionMusic *m)
{
  if(inject==1U){inject=0;MotionMusic_Stop(m);}
  if(inject==4U){
    inject=0;assert(m->queue.loaded==8U);
    (void)MotionMusic_Next(m);
    assert(m->queue.consumed==4U && m->queue.loaded==8U);
  }
}
static void after_snapshot(MotionMusic *m)
{
  if(inject==2U){inject=0;MotionMusic_Stop(m);upload->commit=0;}
}
static void before_claim(MotionMusic *m)
{
  if(inject==3U){inject=0;MotionMusic_Stop(m);}
}
static void before_fault(MotionMusic *m)
{if(inject==5U){inject=0;MotionMusic_Stop(m);upload->commit=0;}}
#define MOTION_MUSIC_BEFORE_PUBLISH(m) before_publish(m)
#define MOTION_MUSIC_AFTER_SNAPSHOT(m) after_snapshot(m)
#define MOTION_MUSIC_BEFORE_INIT_CLAIM(m) before_claim(m)
#define MOTION_MUSIC_BEFORE_FAULT(m) before_fault(m)
#include "../../Core/Src/motion_music.c"
static void seal(MotionMusicUpload *p)
{p->commit=MOTION_MUSIC_COMMIT;p->check=MotionMusic_Check(p);}
int main(void)
{
  MotionMusic m;MotionMusic_Init(&m);
  volatile MotionMusicUpload u={0};upload=&u;
  MotionMusicUpload p={.session=1,.seq=1,.op=1,.total=4,.end_tick=1000,.budget=508};seal(&p);
  u=p;inject=1;
  assert(MotionMusic_Poll(&m,&u,true));
  assert(m.state==MOTION_MUSIC_STOPPED && m.seq==0);
  u=p;assert(MotionMusic_Poll(&m,&u,true));
  assert(m.state==MOTION_MUSIC_BUFFERING && m.seq==1);
  p.op=2;p.seq=2;p.count=4;
  for(unsigned i=0;i<4;i++)p.events[i]=(MotionMusicEventWord){0,1000,440000+i*1000,100};
  seal(&p);u=p;inject=1;
  assert(MotionMusic_Poll(&m,&u,true));
  assert(m.state==MOTION_MUSIC_STOPPED && m.seq==1 && m.queue.loaded==0);
  p.op=1;p.count=0;p.seq=2;seal(&p);u=p;
  assert(MotionMusic_Poll(&m,&u,true));assert(m.seq==2 && m.queue.loaded==0);
  p.seq=3;seal(&p);u=p;inject=2;
  assert(MotionMusic_Poll(&m,&u,true));
  assert(m.state==MOTION_MUSIC_STOPPED && m.fault==0 && m.seq==2);
  MotionMusic_Init(&m);p.op=1;p.seq=1;p.count=0;seal(&p);u=p;
  assert(MotionMusic_Poll(&m,&u,true));
  p.op=2;p.seq=2;p.count=4;seal(&p);u=p;
  assert(MotionMusic_Poll(&m,&u,true));
  MotionMusic_Stop(&m);
  p.op=1;p.seq=3;p.count=0;seal(&p);u=p;inject=3;
  assert(MotionMusic_Poll(&m,&u,true));
  assert(m.state==MOTION_MUSIC_STOPPED && m.seq==2 && m.queue.loaded==4);
  MotionMusic_Init(&m);
  p=(MotionMusicUpload){.session=1,.seq=1,.op=1,.total=12,.end_tick=3000,.budget=508};
  seal(&p);u=p;assert(MotionMusic_Poll(&m,&u,true));
  for(unsigned batch=0;batch<3;batch++){
    p.op=2;p.seq=batch+2;p.first=batch*4;p.count=4;
    for(unsigned i=0;i<4;i++)p.events[i]=(MotionMusicEventWord){batch*1000,batch==2?1000:500,440000+i*1000,100};
    if(batch==2){assert(MotionMusic_Start(&m,1,30));inject=4;}
    seal(&p);u=p;assert(MotionMusic_Poll(&m,&u,batch<2));
  }
  assert(m.state==MOTION_MUSIC_PLAYING && m.queue.loaded==12 && m.queue.consumed==4);
  MotionMusic_Init(&m);
  p=(MotionMusicUpload){.session=1,.seq=1,.op=1,.total=4,.end_tick=1000,.budget=508};
  seal(&p);p.check^=1;u=p;inject=5;
  assert(MotionMusic_Poll(&m,&u,true));
  assert(m.state==MOTION_MUSIC_STOPPED && m.fault==0 && m.seq==0);
  seal(&p);u=p;assert(MotionMusic_Poll(&m,&u,true));
  p.op=2;p.seq=2;p.count=4;
  for(unsigned i=0;i<4;i++)p.events[i]=(MotionMusicEventWord){0,1000,440000,0};
  seal(&p);u=p;inject=5;
  assert(MotionMusic_Poll(&m,&u,true));
  assert(m.state==MOTION_MUSIC_STOPPED && m.fault==0 && m.seq==1);
  return 0;
}
