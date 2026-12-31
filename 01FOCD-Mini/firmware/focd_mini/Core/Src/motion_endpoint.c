#include "motion_export.h"
#include "motion_endpoint.h"
#include <stddef.h>
#include <stdatomic.h>

MOTION_SWDEXPORT volatile MotionUpload motion_upload;
MOTION_SWDEXPORT volatile MotionReport motion_report={.magic=MOTION_REPORT_MAGIC,.abi=MOTION_ABI};
MOTION_SWDEXPORT volatile MotionEndpointReport motion_endpoint_report;
MOTION_SWDEXPORT volatile MotionSnapshot motion_snapshot;
MOTION_SWDEXPORT volatile MotionSensorReport motion_sensor_report;
_Static_assert(sizeof(MotionSensorReport)==32,"sensor snapshot ABI");
static MotionService service={.report={.magic=MOTION_REPORT_MAGIC,.abi=MOTION_ABI}};
#ifdef FOCD_MOTION_SERVO
/* SWD reads only after the matching snapshot ACK. No ADC IRQ copy. */
MOTION_SWDEXPORT volatile int32_t servo_dq_snapshot[7];
#endif
static MotionActuator board;
static bool active;
static volatile bool revoked;

/* Main-loop telemetry copies can be interrupted by the 20 kHz control ISR.
 * An even value marks a quiescent control frame; every Step/Stop brackets all
 * shared-state writes with odd/even epoch increments. */
static volatile uint32_t control_epoch;
static uint32_t batch_request, batch_generation;
static uint8_t batch_group;
static bool batch_pending;

static void copy_motion_fields(void)
{
  motion_report.magic=service.report.magic; motion_report.abi=service.report.abi;
  motion_report.mode=service.report.mode;motion_report.motion_fault=service.report.motion_fault;
  motion_report.runtime_fault=service.report.runtime_fault;motion_report.position=service.report.position;
  motion_report.speed=service.report.speed;motion_report.iq=service.report.iq;
  motion_report.target=service.report.target;motion_report.session=service.report.session;
  motion_report.seq=service.report.seq;motion_report.accepted=service.report.accepted;
  motion_report.rejected=service.report.rejected;motion_report.elapsed_ms=service.report.elapsed_ms;
  motion_report.capabilities=motion_endpoint_report.state==ENDPOINT_FAULT ? 0 : service.report.capabilities;
}

static void begin_batch(uint32_t request)
{
  batch_request=request;
  batch_group=0;
  batch_generation=(motion_report.generation&~1U)+2U;
  batch_pending=true;
  motion_report.generation=batch_generation-1U;
  __asm volatile("" ::: "memory");
}

static bool group_stable(uint32_t epoch)
{
  __asm volatile("" ::: "memory");
  uint32_t after=control_epoch;
  return !(after&1U) && after==epoch;
}

#ifdef FOCD_MOTION_RECITAL
void MotionEndpoint_Refill(void)
{
  if(!revoked && service.runtime.music.state==MOTION_MUSIC_PLAYING)
    MotionMusic_Render(&service.runtime.music);
}
#endif
/* One bounded group per main-loop call. The host ACK remains unchanged until
 * all four groups are stable and their shared generation is made visible. */
#ifdef FOCD_MOTION_RECITAL
static MOTION_OUTLINE void publish_group(void);
void MotionEndpoint_Publish(void)
{
  if(!revoked)MotionRuntime_PrepareMusic(&service.runtime);
  uint8_t before=batch_group;
  publish_group();
  /* When ADC interrupts the copy, retry once in the time immediately
   * following that IRQ instead of waiting for another full mixer pass. */
  if(batch_pending && batch_group==before)publish_group();
}
static void publish_group(void)
{
#else
void MotionEndpoint_Publish(void)
{
#ifndef FOCD_MOTION_SERVO
  if(!revoked)MotionRuntime_PrepareMusic(&service.runtime);
#endif
#endif
  uint32_t request=motion_snapshot.request;
  if(request==motion_snapshot.ack)
  {
    batch_pending=false;
    batch_group=0;
    return;
  }
  if(!batch_pending || request!=batch_request)begin_batch(request);
  uint32_t epoch=control_epoch;
  if(epoch&1U)return;

  switch(batch_group)
  {
    case 0:
      motion_sensor_report.generation=batch_generation-1U;
      MotionService_Publish(&service);
#ifndef FOCD_MOTION_RECITAL
      copy_motion_fields();
#endif
      motion_sensor_report.magic=0x31534e45U;
      motion_sensor_report.abi=1U;
      motion_sensor_report.raw_angle=service.runtime.previous_raw_angle;
      motion_sensor_report.mg=service.runtime.last_sensor_mg;
      motion_sensor_report.status=service.runtime.sensor_fault;
      motion_sensor_report.phase16=service.runtime.foc.last_phase;
      motion_sensor_report.frame_seq=service.runtime.previous_seq;
#ifdef FOCD_MOTION_SERVO
      servo_dq_snapshot[0]=service.runtime.held_output.id_ma;
      servo_dq_snapshot[1]=service.runtime.held_output.iq_ma;
      servo_dq_snapshot[2]=service.runtime.held_valid;
      servo_dq_snapshot[3]=(int32_t)batch_generation;
      servo_dq_snapshot[4]=service.runtime.held_output.vd_mv;
      servo_dq_snapshot[5]=service.runtime.held_output.vq_mv;
      servo_dq_snapshot[6]=service.runtime.held_output.saturated;
#endif
      if(!group_stable(epoch))return;
#ifdef FOCD_MOTION_RECITAL
      /* service.report is a foreground-only copy. Once its epoch and
       * sensor frame agree, the SWD copy can safely span another IRQ. */
      copy_motion_fields();
#endif
      motion_sensor_report.generation=batch_generation;
      break;
    case 1:
#ifndef FOCD_MOTION_SERVO
      motion_music_report.generation=batch_generation-1U;
      MotionMusic_Publish(&service.runtime.music,&motion_music_report);
      if(!group_stable(epoch))
      { motion_music_report.generation=batch_generation-1U; return; }
      motion_music_report.generation=batch_generation;
#endif
      break;
    case 2:
      encoderless_report.generation=batch_generation-1U;
      Encoderless_PublishReport(&service.runtime.electrical,&encoderless_report);
      if(!group_stable(epoch))
      { encoderless_report.generation=batch_generation-1U; return; }
      encoderless_report.generation=batch_generation;
      break;
    case 3:
      for(unsigned i=0;i<ENCODERLESS_MATRIX_WORDS;i++)
        encoderless_matrix[i]=service.runtime.electrical.matrix[i];
      if(!group_stable(epoch))return;
      break;
    default:
      begin_batch(request);
      return;
  }

  if(motion_snapshot.request!=batch_request)
  {
    begin_batch(motion_snapshot.request);
    return;
  }
  if(batch_group<3U)
  {
    ++batch_group;
    return;
  }

  /* Group 3's matrix is now stable. Publish every matching generation, then
   * release the ACK last so SWD readers see one complete frozen batch. */
  uint32_t final_epoch=control_epoch;
  if((final_epoch&1U) || final_epoch!=epoch || motion_snapshot.request!=batch_request)
  {
    if(motion_snapshot.request!=batch_request)begin_batch(motion_snapshot.request);
    return;
  }
  motion_report.generation=batch_generation;
  motion_sensor_report.generation=batch_generation;
#ifndef FOCD_MOTION_SERVO
  motion_music_report.generation=batch_generation;
#endif
  encoderless_report.generation=batch_generation;
  atomic_thread_fence(memory_order_release);
  motion_snapshot.ack=batch_request;
  batch_pending=false;
  batch_group=0;
}

static void off(void)
{
  if(board.off)board.off();
  active=false;
  ++motion_endpoint_report.shutdowns;
}
static void fail(void)
{
  revoked=true;
  motion_endpoint_report.state=ENDPOINT_FAULT;
  off();
  if(!service.runtime.fault)service.runtime.fault=RUN_ACTUATOR;
  MotionService_StopDeferred(&service);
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
  batch_pending=false;batch_group=0;
  bool bound=board.arm && board.ready && board.apply && board.off && board.quiesce && commissioned;
  RuntimeFault r=MotionService_Init(&service,config,bound,false);
#ifndef FOCD_MOTION_SERVO
  service.runtime.music_upload=&motion_music_upload;
  service.runtime.music_prepare_in_main=true;
  motion_music_upload=(MotionMusicUpload){0};
#endif
  motion_endpoint_report.state=bound && !r ? ENDPOINT_READY : ENDPOINT_UNBOUND;
  return motion_endpoint_report.state==ENDPOINT_READY;
}
static void step_body(const RuntimeInput *input)
{
  if(revoked){fail();return;}
  if(motion_endpoint_report.state==ENDPOINT_FAULT || motion_endpoint_report.state==ENDPOINT_UNBOUND)
  { off();return; }
  RuntimeOutput output;
  ++motion_endpoint_report.frames;
  if(MotionService_StepMailboxDeferred(&service,input,&motion_upload,&output)!=RUN_OK)
  { fail();return; }
  if(!output.valid)
  {
    if(active)
    {
      if(!board.quiesce() || revoked){fail();return;}
      active=false;
    }
    motion_endpoint_report.state=ENDPOINT_READY;
    return;
  }
  if(output.prime)
  {
    /* arm() establishes equal-duty neutral preloads and validates its
     * postconditions. Numerical compare stores start on the next sample. */
    if(active || !board.arm() || revoked){fail();return;}
    active=true;motion_endpoint_report.state=ENDPOINT_ACTIVE;
    return;
  }
  if(!active)
  {
    if(!board.arm() || revoked){fail();return;}
    /* Every Hi-Z to active transition gets a neutral arm-only frame,
     * including later vectors of the six-direction qualification probe. */
    active=true;motion_endpoint_report.state=ENDPOINT_ACTIVE;
    return;
  }
  /* The actuator apply operation performs the authoritative readiness,
   * bounds and deadline checks immediately before hardware stores. */
  if(!board.apply(output.foc.ccr) || revoked){fail();return;}
  ++motion_endpoint_report.writes;
  motion_endpoint_report.state=ENDPOINT_ACTIVE;
}
MOTION_FASTCODE void MotionEndpoint_Step(const RuntimeInput *input)
{
  ++control_epoch;
  __asm volatile("" ::: "memory");
  step_body(input);
  __asm volatile("" ::: "memory");
  ++control_epoch;
}
void MotionEndpoint_Stop(void)
{
  /* Called from the board fault/stop path. Remains latched until a fresh
   * commissioning cycle explicitly initializes the endpoint again. */
  ++control_epoch;
  __asm volatile("" ::: "memory");
  revoked=true;
  motion_endpoint_report.state=ENDPOINT_FAULT;
  off();
  __asm volatile("" ::: "memory");
  ++control_epoch;
  /* Runtime mutation is deferred to Step; no telemetry work runs in IRQ. */
}
