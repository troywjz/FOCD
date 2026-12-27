#include "motion_endpoint.h"
#include <stddef.h>
#include <stdatomic.h>

volatile MotionUpload motion_upload;
volatile MotionReport motion_report={.magic=MOTION_REPORT_MAGIC,.abi=MOTION_ABI};
volatile MotionEndpointReport motion_endpoint_report;
volatile MotionSnapshot motion_snapshot;
static MotionService service={.report={.magic=MOTION_REPORT_MAGIC,.abi=MOTION_ABI}};
static MotionActuator board;
static bool active;
static volatile bool revoked;

static void snapshot(void)
{
  const uint32_t request=motion_snapshot.request;
  if(request==motion_snapshot.ack)return;
  uint32_t generation=motion_report.generation;
  motion_report.generation=generation+1U;
  __asm volatile("" ::: "memory");
  /* Do not copy the source generation over a write-in-progress marker. */
  motion_report.magic=service.report.magic; motion_report.abi=service.report.abi;
  motion_report.mode=service.report.mode;motion_report.motion_fault=service.report.motion_fault;
  motion_report.runtime_fault=service.report.runtime_fault;motion_report.position=service.report.position;
  motion_report.speed=service.report.speed;motion_report.iq=service.report.iq;
  motion_report.target=service.report.target;motion_report.session=service.report.session;
  motion_report.seq=service.report.seq;motion_report.accepted=service.report.accepted;
  motion_report.rejected=service.report.rejected;motion_report.elapsed_ms=service.report.elapsed_ms;
  motion_report.capabilities=motion_endpoint_report.state==ENDPOINT_FAULT ? 0 : service.report.capabilities;
  __asm volatile("" ::: "memory");
  motion_report.generation=generation+2U;
  motion_music_report.generation=generation;
  MotionMusic_Publish(&service.runtime.music,&motion_music_report);
  encoderless_report.generation=generation;
  Encoderless_Publish(&service.runtime.electrical,&encoderless_report,encoderless_matrix);
  atomic_thread_fence(memory_order_release);
  motion_snapshot.ack=request;
}
void MotionEndpoint_Publish(void){snapshot();}
static void off(void)
{
  if(board.off)board.off();
  active=false;
  ++motion_endpoint_report.shutdowns;
}
static void fail(void)
{
  revoked=true;
  off();
  if(!service.runtime.fault)service.runtime.fault=RUN_ACTUATOR;
  MotionService_Stop(&service);
  motion_endpoint_report.state=ENDPOINT_FAULT;
  snapshot();
}
bool MotionEndpoint_Init(const RuntimeConfig *config,const MotionActuator *actuator,bool commissioned)
{
  /* A rebind must first inhibit the old driver, as well as the new one. */
  if(board.off)board.off();
  board=actuator ? *actuator : (MotionActuator){0};
  motion_upload=(MotionUpload){0};
  motion_endpoint_report=(MotionEndpointReport){0};
  off();
  revoked=false;
  bool bound=board.arm && board.ready && board.apply && board.off && board.quiesce && commissioned;
  RuntimeFault r=MotionService_Init(&service,config,bound,false);
  service.runtime.music_upload=&motion_music_upload;
  motion_music_upload=(MotionMusicUpload){0};
  motion_endpoint_report.state=bound && !r ? ENDPOINT_READY : ENDPOINT_UNBOUND;
  snapshot();
  return motion_endpoint_report.state==ENDPOINT_READY;
}
void MotionEndpoint_Step(const RuntimeInput *input)
{
  if(revoked){fail();return;}
  if(motion_endpoint_report.state==ENDPOINT_FAULT || motion_endpoint_report.state==ENDPOINT_UNBOUND)
  { off();snapshot();return; }
  RuntimeOutput output;
  ++motion_endpoint_report.frames;
  if(MotionService_StepMailbox(&service,input,&motion_upload,&output)!=RUN_OK)
  { fail();return; }
  if(!output.valid)
  {
    if(active)
    {
      if(!board.quiesce() || revoked){fail();return;}
      active=false;
    }
    motion_endpoint_report.state=ENDPOINT_READY;
    snapshot();return;
  }
  if(!active)
  {
    if(!board.arm() || revoked){fail();return;}
    active=true;
  }
  if(!board.ready() || revoked){fail();return;}
  for(unsigned i=0;i<3;i++)
    if(output.foc.ccr[i]<600U || output.foc.ccr[i]>1200U){fail();return;}
  if(!board.apply(output.foc.ccr) || revoked){fail();return;}
  ++motion_endpoint_report.writes;
  motion_endpoint_report.state=ENDPOINT_ACTIVE;
  snapshot();
}
void MotionEndpoint_Stop(void)
{
  /* Called from the board fault/stop path. Remains latched until a fresh
   * commissioning cycle explicitly initializes the endpoint again. */
  revoked=true;
  off();
  motion_endpoint_report.state=ENDPOINT_FAULT;
  /* ISR-safe shutdown first. Full runtime/telemetry mutation is serialized
   * in the next control step, avoiding nested seqlock writers. */
}
