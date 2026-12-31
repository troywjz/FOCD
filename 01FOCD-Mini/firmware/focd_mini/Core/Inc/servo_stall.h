#ifndef SERVO_STALL_H
#define SERVO_STALL_H
#include "motor_motion.h"

/* 1 kHz, independent of the host's sparse snapshots. A new observation
 * window starts on motion, loss of effort, STOP or a direction change.
 * 位置保持或弹簧回中本来就允许静止，只有速度模式检查停滞。 */
typedef struct {
  int32_t low, high;
  uint32_t since_ms;
  int8_t direction;
} ServoStall;

static inline bool ServoStall_Check(ServoStall *s,const MotorMotion *m,int32_t position,uint32_t now)
{
  int32_t sign=m->velocity<0?-1:1;
  if(!m->running || m->mode!=MOT_VELOCITY ||
     sign*m->velocity<SERVO_STALL_SPEED_CPS || sign*m->target<SERVO_STALL_SPEED_CPS ||
     sign*m->iq*100 < (int32_t)m->cfg.max_current*SERVO_STALL_CURRENT_PCT){
    s->direction=0;
    return false;
  }
  /* Approved installation bounds keep position differences within int32. */
  if(s->direction!=sign || position-s->low>SERVO_STALL_SPAN || s->high-position>SERVO_STALL_SPAN){
    s->low=s->high=position;
    s->direction=(int8_t)sign;
    s->since_ms=now;
    return false;
  }
  if(position<s->low)s->low=position;
  if(position>s->high)s->high=position;
  return now-s->since_ms>=SERVO_STALL_WINDOW_MS;
}
#endif
