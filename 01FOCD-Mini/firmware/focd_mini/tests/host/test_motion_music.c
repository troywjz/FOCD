#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "motion_music.h"

static void seal(MotionMusicUpload *p)
{
  p->commit=0U;
  p->check=MotionMusic_Check(p);
  p->commit=MOTION_MUSIC_COMMIT;
}

static void submit(MotionMusic *m,volatile MotionMusicUpload *u,MotionMusicUpload p,bool idle)
{
  *u=p;
  assert(MotionMusic_Poll(m,u,idle));
  assert(u->commit==0U);
}

static MotionMusicUpload init_packet(uint32_t session,uint32_t seq,uint32_t total,uint32_t end)
{
  MotionMusicUpload p={0};
  p.session=session; p.seq=seq; p.op=1U; p.total=total; p.end_tick=end; p.budget=508U;
  seal(&p); return p;
}

static MotionMusicUpload batch(uint32_t session,uint32_t seq,uint32_t first,uint32_t count,
                               uint32_t total,uint32_t end,const MotionMusicEventWord *events)
{
  MotionMusicUpload p={0};
  p.session=session; p.seq=seq; p.op=2U; p.first=first; p.count=count;
  p.total=total; p.end_tick=end; p.budget=508U;
  for (uint32_t i=0;i<count;i++) p.events[i]=events[i];
  seal(&p); return p;
}

int main(void)
{
  MotionMusic m; volatile MotionMusicUpload u={0}; volatile MotionMusicReport report={0};
  MotionMusic_Init(&m);
  /* Synthetic tones exercise four-voice signed mixing without a song melody. */
  submit(&m,&u,init_packet(0x1234U,1U,5U,500U),true);
  const MotionMusicEventWord first[4]={
    {0,400,440000,127},{100,300,523250,100},
    {200,200,659250,80},{300,100,392000,60}
  };
  submit(&m,&u,batch(0x1234U,2U,0U,4U,5U,500U,first),false);
  assert(m.queue.loaded==4U && m.state==MOTION_MUSIC_BUFFERING);
  const MotionMusicEventWord last[1]={{400,100,587330,80}};
  submit(&m,&u,batch(0x1234U,3U,4U,1U,5U,500U,last),false);
  assert(MotionMusic_Start(&m,0x1234U,100U));
  bool positive=false,negative=false;
  for(unsigned i=0;i<500;i++) {
    int32_t ref=MotionMusic_Next(&m);
    assert(ref>=-100 && ref<=100);
    positive|=ref>0; negative|=ref<0;
  }
  assert(positive && negative && m.state==MOTION_MUSIC_DONE && m.tail_ticks==200U);
  for(unsigned i=0;i<200;i++) assert(MotionMusic_Next(&m)==0);
  assert(m.tail_ticks==0U);
  MotionMusic_Publish(&m,&report);
  assert(report.magic==0x3153554dU && report.abi==1U && !(report.generation&1U));
  assert(report.loaded==5U && report.consumed==5U && report.peak_ma==100U);

  /* Stop preserves protocol evidence; INIT uses the same session's next seq. */
  MotionMusic_Stop(&m);
  assert(m.state==MOTION_MUSIC_STOPPED && m.seq==3U && m.queue.loaded==5U);
  submit(&m,&u,init_packet(0x1234U,4U,1U,300U),true);
  const MotionMusicEventWord one[1]={{100,200,330000,127}};
  submit(&m,&u,batch(0x1234U,5U,0U,1U,1U,300U,one),false);
  assert(MotionMusic_Start(&m,0x1234U,60U));
  MotionMusic_Stop(&m);
  assert(!m.score.queue && m.state==MOTION_MUSIC_STOPPED);

  /* Partial transport writes stay invisible until commit is published. */
  MotionMusic_Init(&m);
  MotionMusicUpload partial=init_packet(7U,1U,1U,100U);
  partial.commit=0U; u=partial;
  assert(MotionMusic_Poll(&m,&u,true) && m.state==MOTION_MUSIC_IDLE);

  /* New sessions, duplicate sequences, corrupt checks and malformed bounds latch. */
  MotionMusic_Init(&m);
  MotionMusicUpload p=init_packet(8U,1U,1U,100U);
  submit(&m,&u,p,true);
  p=init_packet(9U,2U,1U,100U); u=p;
  assert(!MotionMusic_Poll(&m,&u,true) && m.state==MOTION_MUSIC_FAULT);
  MotionMusic_Init(&m);
  submit(&m,&u,init_packet(8U,1U,1U,100U),true);
  MotionMusicUpload bad=batch(8U,1U,0U,1U,1U,100U,one); u=bad;
  assert(!MotionMusic_Poll(&m,&u,false) && m.fault==MOTION_MUSIC_FAULT_ORDER);
  MotionMusic_Init(&m);
  p=init_packet(8U,1U,1U,100U); p.check^=1U; p.commit=MOTION_MUSIC_COMMIT; u=p;
  assert(!MotionMusic_Poll(&m,&u,true) && m.fault==MOTION_MUSIC_FAULT_PACKET);

  /* Last-event end mismatch is rejected before queue mutation. */
  MotionMusic_Init(&m);
  submit(&m,&u,init_packet(8U,1U,1U,100U),true);
  MotionMusicEventWord wrong[1]={{10,80,440000,127}};
  bad=batch(8U,2U,0U,1U,1U,100U,wrong); u=bad;
  assert(!MotionMusic_Poll(&m,&u,false) && m.queue.loaded==0U);

  /* An unloaded lookahead after a long rest faults instead of replaying a voice. */
  MotionMusic_Init(&m);
  submit(&m,&u,init_packet(8U,1U,2U,300U),true);
  MotionMusicEventWord restcase[1]={{0,10,440000,127}};
  submit(&m,&u,batch(8U,2U,0U,1U,2U,300U,restcase),false);
  assert(MotionMusic_Start(&m,8U,50U));
  (void)MotionMusic_Next(&m);
  assert(m.state==MOTION_MUSIC_FAULT && m.fault==MOTION_MUSIC_FAULT_SCORE);

  /* INIT and APPEND limits, including a frequency narrowing boundary. */
  MotionMusic_Init(&m);
  p=init_packet(8U,0U,1U,100U); u=p;
  assert(!MotionMusic_Poll(&m,&u,true));
  MotionMusic_Init(&m);
  p=init_packet(8U,1U,1U,100U); u=p;
  assert(!MotionMusic_Poll(&m,&u,false));

  /* Seventeen events exceed queue capacity without consuming any slots. */
  MotionMusic_Init(&m);
  submit(&m,&u,init_packet(8U,1U,17U,170U),true);
  MotionMusicEventWord many[4];
  for (uint32_t first_index=0U;first_index<16U;first_index+=4U) {
    for (uint32_t i=0U;i<4U;i++)
      many[i]=(MotionMusicEventWord){(first_index+i)*10U,10U,440000U,64U};
    submit(&m,&u,batch(8U,2U+first_index/4U,first_index,4U,17U,170U,many),false);
  }
  for (uint32_t i=0U;i<4U;i++) many[i]=(MotionMusicEventWord){160U+i*10U,10U,440000U,64U};
  bad=batch(8U,6U,16U,1U,17U,170U,many); u=bad;
  assert(!MotionMusic_Poll(&m,&u,false) && m.fault==MOTION_MUSIC_FAULT_CAPACITY);
  assert(m.queue.loaded==16U);

  /* Invalid velocity is rejected before narrowing or queue writes. */
  MotionMusic_Init(&m);
  submit(&m,&u,init_packet(8U,1U,1U,100U),true);
  MotionMusicEventWord invalid[1]={{0U,100U,440000U,128U}};
  bad=batch(8U,2U,0U,1U,1U,100U,invalid); u=bad;
  assert(!MotionMusic_Poll(&m,&u,false) && m.queue.loaded==0U);

  MotionMusic_Init(&m);
  submit(&m,&u,init_packet(8U,1U,1U,100U),true);
  MotionMusicEventWord too_high[1]={{0,100,MINI_FOC_HZ*500U,127}};
  bad=batch(8U,2U,0U,1U,1U,100U,too_high); u=bad;
  assert(!MotionMusic_Poll(&m,&u,false) && m.queue.loaded==0U);
  puts("PASS: motion music packet ABI, ordering, bounded append, signed polyphony, starvation, stop and tail");
  return 0;
}
