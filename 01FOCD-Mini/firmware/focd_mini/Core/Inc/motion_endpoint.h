#ifndef MOTION_ENDPOINT_H
#define MOTION_ENDPOINT_H
#include "motion_service.h"

typedef struct {
  /* Board implementations own GPIO/timers. Callbacks execute synchronously
   * in the 20 kHz control context. off() must work even if arm() failed. */
  bool (*arm)(void);
  bool (*ready)(void);
  /* apply may update preloads but must never restore MOE/DRV_OFF or arm
   * the bridge. An asynchronous hardware fault must remain dominant. */
  bool (*apply)(const uint16_t compare[3]);
  void (*off)(void);
  /* Normal idle: all three phases Hi-Z, ADC/encoder timing stays continuous.
   * Failure escalates to off(). Required for consecutive motion commands. */
  bool (*quiesce)(void);
} MotionActuator;

enum { ENDPOINT_UNBOUND, ENDPOINT_READY, ENDPOINT_ACTIVE, ENDPOINT_FAULT };
typedef struct { uint32_t state, frames, writes, shutdowns; } MotionEndpointReport;
/* Request/ack freezes exported telemetry for slow SWD reads without pausing
 * the control task. One host owns this interface; ack is written last. */
typedef struct { uint32_t request,ack; } MotionSnapshot;
extern volatile MotionUpload motion_upload;
extern volatile MotionReport motion_report;
extern volatile MotionEndpointReport motion_endpoint_report;
extern volatile MotionSnapshot motion_snapshot;

/* Initialization always invokes board shutdown first. Commissioning can
 * only be supplied by board-side initialization. No input packet can arm an
 * unbound endpoint. No default hardware callbacks or calibration values. */
bool MotionEndpoint_Init(const RuntimeConfig *config,const MotionActuator *actuator,bool commissioned);
void MotionEndpoint_Step(const RuntimeInput *input);
void MotionEndpoint_Stop(void);
void MotionEndpoint_Publish(void);
#endif
