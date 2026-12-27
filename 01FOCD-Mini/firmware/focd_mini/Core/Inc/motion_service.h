#ifndef MOTION_SERVICE_H
#define MOTION_SERVICE_H
#include "motion_runtime.h"

/* Stable 64-byte telemetry ABI. The reader accepts a snapshot only when
 * generation is even and unchanged before/after reading the structure. */
enum { MOTION_REPORT_MAGIC=0x314e544dU, MOTION_ABI=1,
       MOTION_CAP_POWER=1, MOTION_CAP_COMPUTE=2, MOTION_CAP_ENCODERLESS=4, MOTION_CAP_SENSOR_TRACK=8 };
typedef struct {
  uint32_t magic, abi, generation, mode, motion_fault, runtime_fault;
  int32_t position, speed, iq, target;
  uint32_t session, seq, accepted, rejected, elapsed_ms, capabilities;
} MotionReport;
typedef struct {
  MotionRuntime runtime;
  volatile MotionUpload upload;
  volatile MotionReport report;
  uint32_t capability;
  bool initialized;
} MotionService;
/* power_qualified is board-side commissioning state, never a host packet.
 * compute_only produces the same numerical result with physical valid=false.
 * No capability is granted until an actual valid input frame is consumed. */
RuntimeFault MotionService_Init(MotionService *s,const RuntimeConfig *cfg,bool power_qualified,bool compute_only);
RuntimeFault MotionService_Step(MotionService *s,const RuntimeInput *in,RuntimeOutput *out);
RuntimeFault MotionService_StepMailbox(MotionService *s,const RuntimeInput *in,
                                      volatile MotionUpload *upload,RuntimeOutput *out);
/* Endpoint request/ack exports only when requested, without a shadow-report
 * copy on every current-loop frame. Normal service callers retain publishing. */
RuntimeFault MotionService_StepMailboxDeferred(MotionService *s,const RuntimeInput *in,
                                      volatile MotionUpload *upload,RuntimeOutput *out);
void MotionService_Publish(MotionService *s);
/* Runtime shutdown without the compatibility API's report publication. */
void MotionService_StopDeferred(MotionService *s);
void MotionService_Stop(MotionService *s);
#endif
