#ifndef MOTION_MAILBOX_H
#define MOTION_MAILBOX_H
#include "motor_motion.h"

/* ST-LINK writes the eight payload words with commit=0, reads them back,
 * then writes commit last. Target acknowledges by clearing commit.
 * This module only dispatches to the pure outer controller. No GPIO writes. */
enum { MOTION_COMMIT=0x314f544dU, MOTION_STOP=0x504f5453U };
typedef struct {
  uint32_t commit, session, seq, mode;
  int32_t target;
  uint32_t duration_ms, heartbeat, check;
} MotionUpload;
typedef struct {
  uint32_t session, last_heartbeat, accepted, rejected;
  MotionFault fault;
} MotionMailbox;
uint32_t MotionMailbox_Check(const MotionUpload *upload);
MotionFault MotionMailbox_Poll(MotionMailbox *box, MotorMotion *motor, uint32_t now,
                               volatile MotionUpload *upload, const MotionFeedback *feedback);
#endif
