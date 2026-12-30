#include "motion_service.h"
#include <stddef.h>
_Static_assert(sizeof(MotionReport)==64,"motion telemetry ABI");

void MotionService_Publish(MotionService *s)
{
  if(!s)return;
  volatile MotionReport *p=&s->report;
  ++p->generation;
  __asm volatile ("" ::: "memory");
  MotionRuntime *r=&s->runtime;
  p->mode=r->motor.mode;p->motion_fault=r->motor.fault;p->runtime_fault=r->fault;
  p->position=r->feedback.position;p->speed=r->feedback.speed;p->iq=r->motor.iq;
  p->target=r->motor.target;p->session=r->mailbox.session;p->seq=r->motor.seq;
  p->accepted=r->mailbox.accepted;p->rejected=r->mailbox.rejected;p->elapsed_ms=r->elapsed_ms;
  p->capabilities=s->initialized && r->seen && !r->fault && !r->motor.fault ? s->capability : 0;
  __asm volatile ("" ::: "memory");
  ++p->generation;
}
RuntimeFault MotionService_Init(MotionService *s,const RuntimeConfig *cfg,bool power,bool compute)
{
  if(!s)return RUN_CONFIG;
  RuntimeConfig c=cfg ? *cfg : (RuntimeConfig){0};
  *s=(MotionService){.report={.magic=MOTION_REPORT_MAGIC,.abi=MOTION_ABI}};
  s->capability=power && !compute ? (c.encoderless?(MOTION_CAP_ENCODERLESS|(c.sensor_tracking?MOTION_CAP_SENSOR_TRACK:0U)):MOTION_CAP_POWER) :
                compute && !power ? MOTION_CAP_COMPUTE : 0;
  RuntimeFault fault=MotionRuntime_Init(&s->runtime,&c);
  if(!s->capability){s->runtime.fault=fault=RUN_CONFIG;}
  s->initialized=fault==RUN_OK;
  MotionService_Publish(s);
  return fault;
}
RuntimeFault MotionService_Step(MotionService *s,const RuntimeInput *in,RuntimeOutput *out)
{
  return MotionService_StepMailbox(s,in,s ? &s->upload : NULL,out);
}
RuntimeFault MotionService_StepMailbox(MotionService *s,const RuntimeInput *in,
                                      volatile MotionUpload *upload,RuntimeOutput *out)
{
  if(!out)return RUN_CONFIG;
  RuntimeFault fault=MotionService_StepMailboxDeferred(s,in,upload,out);
  MotionService_Publish(s);
  return fault;
}
RuntimeFault MotionService_StepMailboxDeferred(MotionService *s,const RuntimeInput *in,
                                      volatile MotionUpload *upload,RuntimeOutput *out)
{
  if(!out)return RUN_CONFIG;
  if(!s){*out=(RuntimeOutput){0};return RUN_CONFIG;}
  if(!s->initialized){*out=(RuntimeOutput){0};return s->runtime.fault;}
  RuntimeFault rc=MotionRuntime_Step(&s->runtime,in,upload,out);
  if(!(s->capability&MOTION_CAP_POWER) && !(s->capability&MOTION_CAP_ENCODERLESS))out->valid=false;
  return rc;
}
void MotionService_StopDeferred(MotionService *s)
{
  if(!s)return;
  MotorMotion_Stop(&s->runtime.motor);
#ifndef FOCD_MOTION_SERVO
  MotionMusic_Stop(&s->runtime.music);s->runtime.music_started=false;
#endif
  Encoderless_Stop(&s->runtime.electrical);s->runtime.electrical_started=false;
  s->runtime.foc.integral_q12[0]=s->runtime.foc.integral_q12[1]=0;
  s->runtime.foc_active=false;s->upload.commit=0;
}
void MotionService_Stop(MotionService *s)
{
  if(!s)return;
  MotionService_StopDeferred(s);
  MotionService_Publish(s);
}
