#include "motion_export.h"
#include "motion_cpu_profile.h"
#include "motion_critical.h"
#ifndef MOTION_MUSIC_BEFORE_PUBLISH
#define MOTION_MUSIC_BEFORE_PUBLISH(m) ((void)0)
#endif
#ifndef MOTION_MUSIC_AFTER_SNAPSHOT
#define MOTION_MUSIC_AFTER_SNAPSHOT(m) ((void)0)
#endif
#ifndef MOTION_MUSIC_BEFORE_INIT_CLAIM
#define MOTION_MUSIC_BEFORE_INIT_CLAIM(m) ((void)0)
#endif
#include "motion_music.h"
#include "mini_memory.h"
#include <stddef.h>

MOTION_SWDEXPORT volatile MotionMusicUpload motion_music_upload;
MOTION_SWDEXPORT volatile MotionMusicReport motion_music_report;

MOTION_OUTLINE uint32_t MotionMusic_Check(const MotionMusicUpload *p)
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

#ifndef MOTION_MUSIC_BEFORE_FAULT
#define MOTION_MUSIC_BEFORE_FAULT(m) ((void)0)
#endif
static bool fail_epoch(MotionMusic *m,MotionMusicFault fault,uint32_t epoch)
{
  MOTION_MUSIC_BEFORE_FAULT(m);
  uint32_t mask=MotionCritical_Enter();
  if(m->cancel_epoch!=epoch){MotionCritical_Exit(mask);return true;}
  ++m->cancel_epoch;m->fault=fault;m->state=MOTION_MUSIC_FAULT;
  MotionCritical_Exit(mask);
  MiniScore_Stop(&m->score);return false;
}
static bool fail(MotionMusic *m,MotionMusicFault fault)
{return fail_epoch(m,fault,m->cancel_epoch);}

static bool event_valid(MotionMusicEventWord w,uint32_t end)
{
  return w.start_tick<end && w.duration_ticks>=2U &&
    w.duration_ticks<=end-w.start_tick && w.freq_mhz>0U &&
    w.freq_mhz<MINI_FOC_HZ*500U && w.velocity>=1U && w.velocity<=127U;
}

static void snapshot_upload(MotionMusicUpload *p,volatile MotionMusicUpload *u)
{
  p->commit=u->commit; p->session=u->session; p->seq=u->seq; p->op=u->op;
  p->first=u->first; p->count=u->count; p->total=u->total; p->end_tick=u->end_tick;
  p->budget=u->budget; p->check=u->check;
  for (unsigned i=0;i<MOTION_MUSIC_MAX_BATCH;i++) {
    p->events[i].start_tick=u->events[i].start_tick;
    p->events[i].duration_ticks=u->events[i].duration_ticks;
    p->events[i].freq_mhz=u->events[i].freq_mhz;
    p->events[i].velocity=u->events[i].velocity;
  }
}
/* Production prepares uploads in main; reserve SRAM for the ADC/actuator ISR. */
static MOTION_OUTLINE bool apply_packet(MotionMusic *m,const MotionMusicUpload *p,bool idle,uint32_t epoch)
{
  if(m->cancel_epoch!=epoch)return true;
  if (p->op==1U)
  {
    if (!idle || (m->state!=MOTION_MUSIC_IDLE && m->state!=MOTION_MUSIC_STOPPED &&
                  m->state!=MOTION_MUSIC_DONE) || p->first || p->count || !p->total ||
        p->total>MINI_EVENT_LIMIT || p->end_tick<2U ||
        p->end_tick>MOTION_MUSIC_MAX_END_TICK ||
        p->budget<127U || p->budget>MINI_VOICES*127U ||
        (m->session && p->session!=m->session) ||
        (m->session ? p->seq!=m->seq+1U : p->seq!=1U))
      return fail_epoch(m,MOTION_MUSIC_FAULT_ORDER,epoch);
    MOTION_MUSIC_BEFORE_INIT_CLAIM(m);
    uint32_t claim=MotionCritical_Enter();
    if(m->cancel_epoch!=epoch){MotionCritical_Exit(claim);return true;}
    m->state=MOTION_MUSIC_IDLE;
    MotionCritical_Exit(claim);
    __asm volatile("" ::: "memory");
    MiniScore_Stop(&m->score);
    if (!MiniQueue_Init(&m->queue,p->total,p->end_tick,(uint16_t)p->budget))
      return fail_epoch(m,MOTION_MUSIC_FAULT_EVENT,epoch);
    MOTION_MUSIC_BEFORE_PUBLISH(m);
    uint32_t mask=MotionCritical_Enter();
    if(m->cancel_epoch!=epoch){MotionCritical_Exit(mask);return true;}
    m->session=p->session; m->seq=p->seq; m->total=p->total;
    m->end_tick=p->end_tick; m->budget=(uint16_t)p->budget;
    m->tick=0U; m->tail_ticks=0U; m->peak_ma=0U; m->fault=MOTION_MUSIC_FAULT_NONE;
    m->state=MOTION_MUSIC_BUFFERING;
    MotionCritical_Exit(mask);
    return true;
  }
  if (p->op!=2U || (m->state!=MOTION_MUSIC_BUFFERING && m->state!=MOTION_MUSIC_PLAYING) ||
      p->session!=m->session || p->seq!=m->seq+1U ||
      p->first!=m->queue.loaded || !p->count || p->count>MOTION_MUSIC_MAX_BATCH ||
      p->first>m->total || p->count>m->total-p->first ||
      p->total!=m->total || p->end_tick!=m->end_tick || p->budget!=m->budget)
    return fail_epoch(m,MOTION_MUSIC_FAULT_ORDER,epoch);
  if (p->count>MINI_QUEUE_CAPACITY-(m->queue.loaded-m->queue.consumed))
    return fail_epoch(m,MOTION_MUSIC_FAULT_CAPACITY,epoch);
  uint32_t latest=m->queue.latest_end, prev=m->queue.previous_start;
  for (uint32_t i=0;i<p->count;i++) {
    MotionMusicEventWord w=p->events[i];
    if (!event_valid(w,p->end_tick) || (m->queue.loaded+i && w.start_tick<prev))
      return fail_epoch(m,MOTION_MUSIC_FAULT_EVENT,epoch);
    if (w.start_tick+w.duration_ticks>latest) latest=w.start_tick+w.duration_ticks;
    prev=w.start_tick;
  }
  if (p->first+p->count==p->total && latest!=p->end_tick)
    return fail_epoch(m,MOTION_MUSIC_FAULT_EVENT,epoch);
  if(m->queue.invalid || m->queue.count!=m->total || m->queue.end_tick!=m->end_tick ||
     m->queue.velocity_budget!=m->budget)return fail_epoch(m,MOTION_MUSIC_FAULT_EVENT,epoch);
  const uint32_t base=m->queue.loaded;
  for(uint32_t i=0;i<p->count;i++) {
    MotionMusicEventWord w=p->events[i];
#ifdef FOCD_MOTION_RECITAL
    /* Keep the host ABI in 50 us ticks. Quantize both ends to the same
     * 100 us grid, so adjacent events stay adjacent. Double DDS phase. */
    uint32_t end=(w.start_tick+w.duration_ticks+1U)/2U;
    w.start_tick=(w.start_tick+1U)/2U;
    w.duration_ticks=end-w.start_tick;
    if(w.freq_mhz>=MINI_FOC_HZ*250U || w.duration_ticks<2U)
      return fail_epoch(m,MOTION_MUSIC_FAULT_EVENT,epoch);
    w.freq_mhz*=2U;
#endif
    m->queue.slots[(base+i)%MINI_QUEUE_CAPACITY]=
      (MiniEvent){w.start_tick,w.duration_ticks,w.freq_mhz,(uint8_t)w.velocity};
    m->queue.phase_steps[(base+i)%MINI_QUEUE_CAPACITY]=MiniTone_PhaseStep(w.freq_mhz);
  }
  MOTION_MUSIC_BEFORE_PUBLISH(m);
  uint32_t mask=MotionCritical_Enter();
  if(m->cancel_epoch!=epoch){MotionCritical_Exit(mask);return true;}
  m->queue.previous_start=prev;m->queue.latest_end=latest;
  __asm volatile("" ::: "memory");
  m->queue.loaded=base+p->count; /* Publish the entire batch at once. */
  m->seq=p->seq;
  MotionCritical_Exit(mask);
  return true;
}

MOTION_OUTLINE bool MotionMusic_Poll(MotionMusic *m,volatile MotionMusicUpload *u,bool idle)
{
  if(!m || !u || m->state==MOTION_MUSIC_FAULT)return false;
  const uint32_t epoch=m->cancel_epoch;
  uint32_t key=u->commit;if(!key)return true;
  MotionMusicUpload p;snapshot_upload(&p,u);
  MOTION_MUSIC_AFTER_SNAPSHOT(m);
  if(m->cancel_epoch!=epoch)return true;
  if(u->commit!=key || p.commit!=key)return fail_epoch(m,MOTION_MUSIC_FAULT_PACKET,epoch);
  u->commit=0U;
  if(m->cancel_epoch!=epoch)return true;
  bool valid=key==MOTION_MUSIC_COMMIT && p.session && p.check==MotionMusic_Check(&p);
  if(m->cancel_epoch!=epoch)return true;
  if(!valid)
    return fail_epoch(m,MOTION_MUSIC_FAULT_PACKET,epoch);
  return apply_packet(m,&p,idle,epoch);
}

MOTION_OUTLINE bool MotionMusic_Start(MotionMusic *m,uint32_t session,uint16_t peak_ma)
{
  CPU_TIME_START(start_time);
  if (!m || m->state!=MOTION_MUSIC_BUFFERING || session!=m->session ||
      !m->queue.loaded || !peak_ma || peak_ma>120U) return false;
  MiniScoreState s=MiniScore_StartQueue(&m->score,&m->queue,peak_ma);
  if (s!=SCORE_PLAYING) { (void)fail(m,MOTION_MUSIC_FAULT_SCORE); return false; }
  m->peak_ma=peak_ma; m->tick=0U; m->tail_ticks=0U;
#ifdef FOCD_MOTION_RECITAL
  m->rendered=m->played=0;
  m->audio_ma=0;
  m->score.end_tick=(m->end_tick+1U)/2U;
#endif
  m->state=MOTION_MUSIC_PLAYING;
  CPU_TIME_END(1,start_time);
  return true;
}

#ifdef FOCD_MOTION_RECITAL
/* A group may end at, but never cross, the next attack. The scalar
 * scheduler owns attack allocation, starvation, overlap and the last tick.
 * Sustained voices use the identical DDS with phase kept in a register. */
enum { MIX_GROUP=8 };
static bool render_group(MotionMusic *m,uint32_t w,uint32_t epoch)
{
  MiniScore *s=&m->score;
  if(s->state!=SCORE_PLAYING || s->queue!=&m->queue || m->queue.invalid ||
     s->tick+MIX_GROUP>=s->end_tick)return false;
  if(s->next<s->count) {
    if(s->next>=m->queue.loaded)return false;
    MotionDataBarrier();
    if(m->queue.slots[s->next%MINI_QUEUE_CAPACITY].start_tick<s->tick+MIX_GROUP)return false;
  }
  int32_t mix[MIX_GROUP]={0};
  for(unsigned v=0;v<MINI_VOICES;v++){
    MiniTone *voice=&s->voices[v];
    if(!voice->active)continue;
    if(voice->sample_index>=voice->envelope_samples &&
       voice->sample_index+MIX_GROUP+voice->envelope_samples<=voice->sample_count){
      uint32_t phase=voice->phase;
      for(unsigned i=0;i<MIX_GROUP;i++,phase+=voice->phase_step)
        mix[i]+=MiniFoc_SinQ15((uint16_t)(phase>>16))*voice->peak_ma/32767;
      voice->phase=phase;
      voice->sample_index+=MIX_GROUP;
    } else {
      for(unsigned i=0;i<MIX_GROUP && voice->active;i++)mix[i]+=MiniTone_Next(voice);
    }
  }
  if(m->cancel_epoch!=epoch)return true;
  for(unsigned i=0;i<MIX_GROUP;i++){
    int32_t value=mix[i];
    if(value>m->peak_ma || value<-(int32_t)m->peak_ma){
      (void)fail_epoch(m,MOTION_MUSIC_FAULT_SCORE,epoch);
      return true;
    }
    if(m->rotating)value=Recital_Level(value,m->budget,m->peak_ma);
    m->samples[(w/2U+i)%sizeof m->samples]=(int8_t)value;
  }
  s->tick+=MIX_GROUP;
  MotionDataBarrier();
  if(m->cancel_epoch==epoch)m->rendered=w+2U*MIX_GROUP;
  return true;
}
/* Main owns the mixer. Never render in the ADC IRQ. A stop invalidates
 * pending work without clearing a voice that main might still be using. */
void MotionMusic_Render(MotionMusic *m)
{
  const uint32_t epoch=m->cancel_epoch;
  for(unsigned n=0;n<2U*MIX_GROUP && m->state==MOTION_MUSIC_PLAYING;n++)
  {
    const uint32_t w=m->rendered;
    if(w>=m->end_tick || w-m->played>2U*sizeof m->samples-2U)return;
    if(n<=MIX_GROUP && w-m->played<=2U*(sizeof m->samples-MIX_GROUP) &&
       render_group(m,w,epoch)){
      n+=MIX_GROUP-1U;
      continue;
    }
    const int32_t value=MiniScore_Next(&m->score);
    if(m->cancel_epoch!=epoch)return;
    if(m->score.state!=(w+2U>=m->end_tick?SCORE_DONE:SCORE_PLAYING) ||
       value>m->peak_ma || value<-(int32_t)m->peak_ma)
    { (void)fail_epoch(m,MOTION_MUSIC_FAULT_SCORE,epoch);return; }
    int32_t sample=m->rotating?Recital_Level(value,m->budget,m->peak_ma):value;
    m->samples[(w/2U)%sizeof m->samples]=(int8_t)sample;
    MotionDataBarrier();
    m->rendered=w+2U;
  }
}
MOTION_OUTLINE
#elif defined(FOCD_MOTION_CONTROL_DIVIDER) && FOCD_MOTION_CONTROL_DIVIDER == 2
/* The interleaved motion build rejects music modes before this call. */
MOTION_OUTLINE
#else
MOTION_FASTCODE
#endif
int32_t MotionMusic_Next(MotionMusic *m)
{
  if (!m) return 0;
  if (m->state==MOTION_MUSIC_DONE) {
#ifdef FOCD_MOTION_RECITAL
    m->tail_ticks=m->tail_ticks>2U?m->tail_ticks-2U:0U;
#else
    if (m->tail_ticks) --m->tail_ticks;
#endif
    return 0;
  }
  if (m->state!=MOTION_MUSIC_PLAYING) return 0;
#ifdef FOCD_MOTION_RECITAL
  uint32_t pos=m->played;
  if(pos==m->rendered)
  {
    m->fault=MOTION_MUSIC_FAULT_SCORE;m->state=MOTION_MUSIC_FAULT;return 0;
  }
  MotionDataBarrier();
  int32_t ref=m->samples[(pos/2U)%sizeof m->samples];
  /* Consume one complete 100 us sample on the SSI slot. The control
   * frame uses the cached sample. Preserve an odd final 50 us tick. */
  m->tick=m->played=pos+2U>m->end_tick?m->end_tick:pos+2U;
  if(m->tick==m->end_tick) {
#else
  int32_t ref=MiniScore_Next(&m->score);
  m->tick=m->score.tick;
  if (m->score.state==SCORE_INVALID || m->score.state==SCORE_STARVED ||
      m->score.state==SCORE_OVERLAP) {
    (void)fail(m,MOTION_MUSIC_FAULT_SCORE); return 0;
  }
  if (m->score.state==SCORE_DONE) {
#endif
    m->state=MOTION_MUSIC_DONE; m->tail_ticks=MOTION_MUSIC_TAIL_TICKS;
    return 0;
  }
  return ref;
}

void MotionMusic_Stop(MotionMusic *m)
{
  if (!m) return;
  ++m->cancel_epoch;
#ifndef FOCD_MOTION_RECITAL
  MiniScore_Stop(&m->score);
#endif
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
