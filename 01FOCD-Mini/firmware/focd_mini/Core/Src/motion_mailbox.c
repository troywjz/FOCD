#include "motion_export.h"
#include "motion_mailbox.h"
#include <stddef.h>
_Static_assert(sizeof(MotionUpload)==32,"mailbox ABI");

uint32_t MotionMailbox_Check(const MotionUpload *p)
{
  if (!p) return 0;
  /* FNV-1a error detection over little-endian payload words, excluding
   * commit, the independently updated heartbeat, and this check word.
   * A local transport consistency check, not authentication. */
  const uint32_t words[]={p->session,p->seq,p->mode,(uint32_t)p->target,p->duration_ms};
  uint32_t h=2166136261U;
  for(unsigned i=0;i<5;i++)for(unsigned b=0;b<4;b++)h=(h^((words[i]>>(8*b))&255U))*16777619U;
  return h;
}
MOTION_OUTLINE MotionFault MotionMailbox_Poll(MotionMailbox *b,MotorMotion *m,uint32_t now,
                               volatile MotionUpload *u,const MotionFeedback *f)
{
  if(!b || !m || !u)return MOT_CONFIG;
  uint32_t key=u->commit;
  if(key==MOTION_STOP)
  {
    MotorMotion_Stop(m);u->commit=0;return b->fault=m->fault;
  }
  if(key)
  {
    MotionUpload snap=*u;
    if(u->commit!=key || snap.commit!=key)return MOT_ORDER;
    u->commit=0;
    if(key!=MOTION_COMMIT || !snap.session || (b->session && b->session!=snap.session) ||
       snap.check!=MotionMailbox_Check(&snap) || (snap.mode>MOT_CURRENT_PROBE && snap.mode!=MOT_ALIGN))
    {
      ++b->rejected; MotorMotion_Stop(m); m->fault=MOT_ORDER; return b->fault=MOT_ORDER;
    }
    b->session=snap.session;
    MotionCommand cmd={snap.seq,(MotionMode)snap.mode,snap.target,snap.duration_ms};
    b->fault=MotorMotion_Command(m,now,&cmd,f);
    if(b->fault)++b->rejected;else ++b->accepted;
    b->last_heartbeat=snap.heartbeat;
    return b->fault;
  }
  if(m->running && u->heartbeat!=b->last_heartbeat)
  {
    if(u->session!=b->session || u->seq!=m->seq)
    {
      MotorMotion_Stop(m);m->fault=MOT_ORDER;return b->fault=MOT_ORDER;
    }
    b->last_heartbeat=u->heartbeat;
    return b->fault=MotorMotion_Heartbeat(m,now,m->seq);
  }
  return b->fault=m->fault;
}
