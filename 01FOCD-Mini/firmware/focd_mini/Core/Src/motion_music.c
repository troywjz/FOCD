#include "motion_export.h"
#include "motion_music.h"
#include "mini_memory.h"
#include <stddef.h>

MOTION_SWDEXPORT volatile MotionMusicUpload motion_music_upload;
MOTION_SWDEXPORT volatile MotionMusicReport motion_music_report;

uint32_t MotionMusic_Check(const MotionMusicUpload *p)
{
  if (!p) return 0U;
  const uint32_t words[24]={p->session,p->seq,p->op,p->first,p->count,p->total,
    p->end_tick,p->budget,
    p->events[0].start_tick,p->events[0].duration_ticks,p->events[0].freq_mhz,p->events[0].velocity,
    p->events[1].start_tick,p->events[1].duration_ticks,p->events[1].freq_mhz,p->events[1].velocity,
    p->events[2].start_tick,p->events[2].duration_ticks,p->events[2].freq_mhz,p->events[2].velocity,
    p->events[3].start_tick,p->events[3].duration_ticks,p->events[3].freq_mhz,p->events[3].velocity};
  uint32_t h=2166136261U;
  /* Hash payload words 1..25, skipping check at word 9. */
  for (unsigned i=0;i<24U;i++)
  {
    uint32_t w=words[i];
    for (unsigned b=0;b<4U;b++) h=(h^((w>>(8U*b))&255U))*16777619U;
  }
  return h;
}

void MotionMusic_Init(MotionMusic *m)
{
  if (m)
  {
    MiniMemory_Clear(m,sizeof(*m));
    m->state=MOTION_MUSIC_IDLE;
  }
}

static bool fail(MotionMusic *m, MotionMusicFault fault)
{
  m->fault=fault;
  m->state=MOTION_MUSIC_FAULT;
  MiniScore_Stop(&m->score);
  return false;
}

static bool event_valid(MotionMusicEventWord w,uint32_t end)
{
  return w.start_tick<end && w.duration_ticks>=2U &&
    w.duration_ticks<=end-w.start_tick && w.freq_mhz>0U &&
    w.freq_mhz<MINI_FOC_HZ*500U && w.velocity>=1U && w.velocity<=127U;
}

MOTION_OUTLINE bool MotionMusic_Poll(MotionMusic *m,volatile MotionMusicUpload *u,bool idle)
{
  if (!m || !u || m->state==MOTION_MUSIC_FAULT) return false;
  uint32_t key=u->commit;
  if (!key) return true; /* A partially written packet has no commit. */
  MotionMusicUpload p;
  p.commit=u->commit; p.session=u->session; p.seq=u->seq; p.op=u->op;
  p.first=u->first; p.count=u->count; p.total=u->total; p.end_tick=u->end_tick;
  p.budget=u->budget; p.check=u->check;
  for (unsigned i=0;i<MOTION_MUSIC_MAX_BATCH;i++) {
    p.events[i].start_tick=u->events[i].start_tick;
    p.events[i].duration_ticks=u->events[i].duration_ticks;
    p.events[i].freq_mhz=u->events[i].freq_mhz;
    p.events[i].velocity=u->events[i].velocity;
  }
  if (u->commit!=key || p.commit!=key) return fail(m,MOTION_MUSIC_FAULT_PACKET);
  u->commit=0U;
  if (key!=MOTION_MUSIC_COMMIT || !p.session || p.check!=MotionMusic_Check(&p))
    return fail(m,MOTION_MUSIC_FAULT_PACKET);
  if (p.op==1U)
  {
    if (!idle || (m->state!=MOTION_MUSIC_IDLE && m->state!=MOTION_MUSIC_STOPPED &&
                  m->state!=MOTION_MUSIC_DONE) || p.first || p.count || !p.total ||
        p.total>MINI_EVENT_LIMIT || p.end_tick<2U ||
        p.end_tick>MOTION_MUSIC_MAX_END_TICK ||
        p.budget<127U || p.budget>MINI_VOICES*127U ||
        (m->session && p.session!=m->session) ||
        (m->session ? p.seq!=m->seq+1U : p.seq!=1U))
      return fail(m,MOTION_MUSIC_FAULT_ORDER);
    MiniScore_Stop(&m->score);
    if (!MiniQueue_Init(&m->queue,p.total,p.end_tick,(uint16_t)p.budget))
      return fail(m,MOTION_MUSIC_FAULT_EVENT);
    m->session=p.session; m->seq=p.seq; m->total=p.total;
    m->end_tick=p.end_tick; m->budget=(uint16_t)p.budget;
    m->tick=0U; m->tail_ticks=0U; m->peak_ma=0U; m->fault=MOTION_MUSIC_FAULT_NONE;
    m->state=MOTION_MUSIC_BUFFERING;
    return true;
  }
  if (p.op!=2U || (m->state!=MOTION_MUSIC_BUFFERING && m->state!=MOTION_MUSIC_PLAYING) ||
      p.session!=m->session || p.seq!=m->seq+1U ||
      p.first!=m->queue.loaded || !p.count || p.count>MOTION_MUSIC_MAX_BATCH ||
      p.first>m->total || p.count>m->total-p.first ||
      p.total!=m->total || p.end_tick!=m->end_tick || p.budget!=m->budget)
    return fail(m,MOTION_MUSIC_FAULT_ORDER);
  if (p.count>MINI_QUEUE_CAPACITY-(m->queue.loaded-m->queue.consumed))
    return fail(m,MOTION_MUSIC_FAULT_CAPACITY);
  uint32_t latest=m->queue.latest_end, prev=m->queue.previous_start;
  for (uint32_t i=0;i<p.count;i++) {
    MotionMusicEventWord w=p.events[i];
    if (!event_valid(w,p.end_tick) || (m->queue.loaded+i && w.start_tick<prev))
      return fail(m,MOTION_MUSIC_FAULT_EVENT);
    if (w.start_tick+w.duration_ticks>latest) latest=w.start_tick+w.duration_ticks;
    prev=w.start_tick;
  }
  if (p.first+p.count==p.total && latest!=p.end_tick)
    return fail(m,MOTION_MUSIC_FAULT_EVENT);
  for (uint32_t i=0;i<p.count;i++) {
    MotionMusicEventWord w=p.events[i];
    MiniEvent e={w.start_tick,w.duration_ticks,w.freq_mhz,(uint8_t)w.velocity};
    if (!MiniQueue_Push(&m->queue,p.first+i,e))
      return fail(m,MOTION_MUSIC_FAULT_EVENT);
  }
  m->seq=p.seq;
  return true;
}

bool MotionMusic_Start(MotionMusic *m,uint32_t session,uint16_t peak_ma)
{
  if (!m || m->state!=MOTION_MUSIC_BUFFERING || session!=m->session ||
      !m->queue.loaded || !peak_ma || peak_ma>120U) return false;
  MiniScoreState s=MiniScore_StartQueue(&m->score,&m->queue,peak_ma);
  if (s!=SCORE_PLAYING) { (void)fail(m,MOTION_MUSIC_FAULT_SCORE); return false; }
  m->peak_ma=peak_ma; m->tick=0U; m->tail_ticks=0U;
  m->state=MOTION_MUSIC_PLAYING;
  return true;
}

MOTION_OUTLINE int32_t MotionMusic_Next(MotionMusic *m)
{
  if (!m) return 0;
  if (m->state==MOTION_MUSIC_DONE) {
    if (m->tail_ticks) --m->tail_ticks;
    return 0;
  }
  if (m->state!=MOTION_MUSIC_PLAYING) return 0;
  int32_t ref=MiniScore_Next(&m->score);
  m->tick=m->score.tick;
  if (m->score.state==SCORE_INVALID || m->score.state==SCORE_STARVED ||
      m->score.state==SCORE_OVERLAP) {
    (void)fail(m,MOTION_MUSIC_FAULT_SCORE); return 0;
  }
  if (m->score.state==SCORE_DONE) {
    m->state=MOTION_MUSIC_DONE; m->tail_ticks=MOTION_MUSIC_TAIL_TICKS;
    return 0;
  }
  return ref;
}

void MotionMusic_Stop(MotionMusic *m)
{
  if (!m) return;
  MiniScore_Stop(&m->score);
  if(m->fault || m->state==MOTION_MUSIC_FAULT)return;
  m->state=MOTION_MUSIC_STOPPED; m->peak_ma=0U; m->tail_ticks=0U;
}

void MotionMusic_Publish(const MotionMusic *m,volatile MotionMusicReport *r)
{
  if (!m || !r) return;
  uint32_t gen=r->generation;
  if (gen&1U) ++gen;
  r->generation=gen+1U;
  r->magic=0x3153554dU; r->abi=MOTION_MUSIC_ABI;
  r->state=(uint32_t)m->state; r->fault=(uint32_t)m->fault;
  r->session=m->session; r->seq=m->seq; r->loaded=m->queue.loaded;
  r->consumed=m->queue.consumed; r->total=m->total; r->end_tick=m->end_tick;
  r->tick=m->tick; r->budget=m->budget; r->capacity=MINI_QUEUE_CAPACITY;
  r->peak_ma=m->peak_ma; r->reserved=m->tail_ticks;
  r->generation=gen+2U;
}
