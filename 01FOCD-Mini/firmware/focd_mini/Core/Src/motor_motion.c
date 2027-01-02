#include "motion_export.h"
#include "motor_motion.h"
#include "encoderless.h"
#include <stddef.h>
#include "mini_memory.h"
#ifdef FOCD_MOTION_SERVO
#include "servo_config.h"
#endif

static bool healthy(const MotionFeedback *f,MotionMode mode,bool electrical_qualified)
{
  bool electrical=mode>=MOT_OPENLOOP;
#ifdef FOCD_MOTION_SERVO
  if(mode==MOT_HAPTIC)electrical=false;
#endif
  return f && f->calibrated && f->driver_ok && f->current_ok &&
         (electrical ? !f->encoder_ok : f->encoder_ok) &&
         ((mode!=MOT_ALIGN && mode!=MOT_VOLTAGE_OPENLOOP) || electrical_qualified);
}
static int32_t clip(int64_t x, int32_t lo, int32_t hi)
{ return x < lo ? lo : x > hi ? hi : (int32_t)x; }
#ifdef FOCD_MOTION_SERVO
MOTION_OUTLINE
#endif
static MotionFault trip(MotorMotion *m, MotionFault reason)
{
  m->fault=reason;
  MotorMotion_Stop(m);
  return reason;
}
void MotorMotion_Stop(MotorMotion *m)
{
  if (!m) return;
  m->mode=MOT_DISABLED; m->running=false;
#if defined(FOCD_MOTION_SERVO) && FOCD_SERVO_RIPPLE_MA
  m->ripple_ma=0;m->ripple_ready=false;m->crest_cps=0;
#endif
  m->velocity=m->iq=0;
  m->integral_q12=m->speed_fraction=m->current_fraction=0;
}
MotionFault MotorMotion_Init(MotorMotion *m, const MotionConfig *cfg)
{
  if (!m) return MOT_CONFIG;
  MotionConfig c=cfg ? *cfg : (MotionConfig){0};
  *m=(MotorMotion){.cfg=c};
  if (!c.lease_ms || c.lease_ms>1000 || c.max_duration_ms<c.lease_ms || c.max_duration_ms>60000 ||
      !c.max_speed || c.max_speed>163840 || !c.accel || c.accel>2000000 ||
      !c.current_slew || c.current_slew>1000000 || c.min_position>=c.max_position ||
      c.min_position< -16777216 || c.max_position>16777216 || !c.max_current || c.max_current>8000 ||
      !c.max_error || !c.position_kp_q12 || c.position_kp_q12>32768 ||
      !c.speed_kp_q12 || c.speed_kp_q12>32768 || !c.speed_ki_q12 || c.speed_ki_q12>4096)
    return trip(m,MOT_CONFIG);
#ifdef FOCD_MOTION_SERVO
  if(c.accel%1000U==0U)m->accel_step=(uint16_t)(c.accel/1000U);
  if(c.current_slew%1000U==0U)m->current_step=(uint16_t)(c.current_slew/1000U);
#endif
  return MOT_OK;
}
MotionFault MotorMotion_Command(MotorMotion *m,uint32_t now,const MotionCommand *c,const MotionFeedback *f)
{
  if (!m) return MOT_CONFIG;
  if (c && c->mode==MOT_DISABLED) { MotorMotion_Stop(m); return m->fault; }
  if (m->fault) return m->fault;
  if (!c || c->mode<MOT_CURRENT || c->mode>MOT_LAST_MODE || (m->seen && c->seq-m->seq!=1U))
    return trip(m,MOT_ORDER);
#ifdef FOCD_MOTION_SERVO
  if(c->mode==MOT_ROTATING_MUSIC || MotorMotion_IsMusic(c->mode))return trip(m,MOT_ORDER);
#endif
  if (!healthy(f,c->mode,m->electrical_qualified)) return trip(m,MOT_FEEDBACK);
  if (m->running && (m->mode>=MOT_MUSIC || c->mode>=MOT_MUSIC))return trip(m,MOT_ORDER);
  bool music=MotorMotion_IsMusic(c->mode);
  if (c->duration_ms==0 || c->duration_ms>(music?MOTION_MUSIC_MAX_MS:m->cfg.max_duration_ms) ||
      f->position<m->cfg.min_position || f->position>m->cfg.max_position)
    return trip(m,MOT_RANGE);
  /* A command arriving after loss of lease cannot silently revive motion. */
  if (m->running && now-m->lease_at>=m->cfg.lease_ms) return trip(m,MOT_EXPIRED);
  int64_t target=c->target;
#ifdef FOCD_MOTION_SERVO
  /* Retargets within current mode must not move the travel origin. */
  if(c->mode==MOT_CURRENT && (!m->running || m->mode!=MOT_CURRENT))
    m->current_origin=f->position;
  /* Capture the live, unwrapped center only on an idle-to-active command. */
  if(c->mode==MOT_HAPTIC){
    if(target!=0)return trip(m,MOT_RANGE);
    target=f->position;
  }
#endif
  if (c->mode==MOT_RELATIVE) target+=f->position;
  if(music && (target<1 || target>m->cfg.max_current))return trip(m,MOT_RANGE);
  if(c->mode==MOT_OPENLOOP || c->mode==MOT_VOLTAGE_OPENLOOP)
  {
    uint32_t packed=(uint32_t)(target<0?-target:target);
    uint32_t freq=packed&65535U,amplitude=packed>>16;
    if(!freq || freq>2000 || c->duration_ms<500 ||
       c->duration_ms>(c->mode==MOT_OPENLOOP?ENCODERLESS_MAX_DURATION_MS:3000U))
      return trip(m,MOT_RANGE);
    if(c->mode==MOT_OPENLOOP && (!amplitude || amplitude>ENCODERLESS_MAX_DRIVE_MA || amplitude>m->cfg.max_current))
      return trip(m,MOT_RANGE);
    if(c->mode==MOT_VOLTAGE_OPENLOOP && (amplitude<100 || amplitude>ENCODERLESS_MAX_VOLTAGE_MV))
      return trip(m,MOT_RANGE);
  }
  if(c->mode==MOT_CURRENT_PROBE && (target<100 || target>200 || c->duration_ms<80 || c->duration_ms>500))
    return trip(m,MOT_RANGE);
  if(c->mode==MOT_ALIGN) {
    uint32_t packed=(uint32_t)target,ma=packed>>16;
    if(target<0 || ma==0U || ma>ENCODERLESS_MAX_ALIGN_MA || ma>m->cfg.max_current || c->duration_ms<500U || c->duration_ms>3000U)
      return trip(m,MOT_RANGE);
  }
  int32_t limit=c->mode==MOT_CURRENT ? m->cfg.max_current : (int32_t)m->cfg.max_speed;
  if ((c->mode<=MOT_VELOCITY && (target>limit || target< -limit)) ||
      ((c->mode==MOT_POSITION || c->mode==MOT_RELATIVE) && (target<m->cfg.min_position || target>m->cfg.max_position)))
    return trip(m,MOT_RANGE);
  if (!m->running) { m->velocity=0; m->iq=0; }
#if defined(FOCD_MOTION_SERVO) && FOCD_SERVO_RIPPLE_MA
  m->ripple_ma=0;m->ripple_ready=false;m->crest_cps=0;
#endif
  m->integral_q12=0;
  m->seq=c->seq; m->seen=true; m->running=true;
  m->lease_at=m->started_at=m->last_at=now; m->duration=c->duration_ms;
  m->mode=c->mode; m->target=(int32_t)target;
  return MOT_OK;
}
MotionFault MotorMotion_Heartbeat(MotorMotion *m,uint32_t now,uint32_t seq)
{
  if (!m) return MOT_CONFIG;
  if (m->fault) return m->fault;
  if (!m->running || seq!=m->seq) return trip(m,MOT_ORDER);
  if (now-m->lease_at>=m->cfg.lease_ms) return trip(m,MOT_EXPIRED);
  m->lease_at=now; return MOT_OK;
}
#ifdef FOCD_MOTION_SERVO
static inline int32_t slew_whole(int32_t old,int32_t desired,int32_t step)
{
  int32_t d=desired-old;
  return old+(d>step?step:d< -step?-step:d);
}
static int32_t slew(int32_t old,int32_t desired,uint32_t rate,int32_t *fraction)
#else
static int32_t slew(int32_t old,int32_t desired,uint32_t rate,int64_t *fraction)
#endif
{
  /* Init bounds rate<=2,000,000; the retained remainder is always 0..999. */
  uint32_t total=(uint32_t)*fraction+rate;
  int32_t step=(int32_t)(total/1000U);*fraction=total%1000U;
#ifdef FOCD_MOTION_SERVO
  /* Both setpoints and the slewed state are bounded by max_speed or max_current. */
  return slew_whole(old,desired,step);
#else
  return old+clip((int64_t)desired-old,-step,step);
#endif
}
static inline MotionFault tick_guards(MotorMotion *m,uint32_t now,const MotionFeedback *f)
{
  if (!m) return MOT_CONFIG;
  if (m->fault || !m->running) return m->fault;
  if (!healthy(f,m->mode,m->electrical_qualified)) return trip(m,MOT_FEEDBACK);
  if (now-m->last_at!=1U) return trip(m,MOT_TIMING);
  m->last_at=now;
  if (now-m->lease_at>=m->cfg.lease_ms) return trip(m,MOT_EXPIRED);
  if (now-m->started_at>=m->duration) { MotorMotion_Stop(m); return MOT_OK; }
  if (f->position<m->cfg.min_position || f->position>m->cfg.max_position ||
      f->speed>(int32_t)m->cfg.max_speed || f->speed< -(int32_t)m->cfg.max_speed)
    return trip(m,MOT_RANGE);
  return MOT_OK;
}
#ifdef FOCD_MOTION_SERVO
/* Keep infrequent haptic work in Flash. The velocity path shares the
 * fast update function with its guards, with no second dispatch. */
static MOTION_OUTLINE MotionFault haptic_update(MotorMotion *m,const MotionFeedback *f,MotionOutput *out)
{
  int32_t error=m->target-f->position;
  if(error> SERVO_HAPTIC_TRAVEL || error< -SERVO_HAPTIC_TRAVEL)return trip(m,MOT_TRACKING);
  int32_t spring=error> SERVO_CENTER_DEADBAND ? error-SERVO_CENTER_DEADBAND :
                 error< -SERVO_CENTER_DEADBAND ? error+SERVO_CENTER_DEADBAND : 0;
  int32_t demand=spring/SERVO_SPRING_COUNTS_PER_MA-f->speed/SERVO_DAMPING_CPS_PER_MA;
  int32_t cap=m->cfg.max_current<SERVO_HAPTIC_MAX_MA?m->cfg.max_current:SERVO_HAPTIC_MAX_MA;
  uint32_t rate=m->cfg.current_slew<SERVO_HAPTIC_SLEW_MA_S?m->cfg.current_slew:SERVO_HAPTIC_SLEW_MA_S;
  m->iq=slew(m->iq,clip(demand,-cap,cap),rate,&m->current_fraction);
  if((f->position==m->cfg.max_position && m->iq>0) ||
     (f->position==m->cfg.min_position && m->iq<0))return trip(m,MOT_RANGE);
  if(out){out->position_target=m->target;out->iq_ma=m->iq;out->valid=true;}
  return MOT_OK;
}
#endif
#if defined(FOCD_MOTION_SERVO) && !defined(FOCD_SERVO_MONITOR)
static inline __attribute__((always_inline))
#else
static MOTION_OUTLINE
#endif
MotionFault step_core(MotorMotion *m,uint32_t now,const MotionFeedback *f,MotionOutput *out)
{
  if(out)MiniMemory_Clear(out,sizeof(*out));
  MotionFault rc=tick_guards(m,now,f);
  if(rc || !m || !m->running)return rc;
#ifdef FOCD_MOTION_SERVO
  if(m->mode==MOT_HAPTIC)return haptic_update(m,f,out);
#endif
  if(m->mode>=MOT_MUSIC)
  {
    /* Music owns the d-axis reference in the fast loop. No speed PI or
     * intentional q-axis torque is active in this mutually exclusive mode. */
    m->velocity=m->iq=0;m->integral_q12=0;
    if(out){out->position_target=f->position;out->valid=true;}
    return MOT_OK;
  }
  if(m->speed_integral_shift>8U)return trip(m,MOT_CONFIG);
  int32_t requested=m->target;
  if (m->mode>=MOT_POSITION)
  {
    int64_t error=(int64_t)m->target-f->position;
    requested=clip(error*m->cfg.position_kp_q12/4096,-(int32_t)m->cfg.max_speed,m->cfg.max_speed);
    /* Position error can be large on receipt. Slew determines approach speed. */
  }
  int32_t current=requested;
#ifdef FOCD_MOTION_SERVO
  if(m->mode==MOT_CURRENT) {
    /* 直接电流模式只用于短测。跨零按展开角度计算，正常速度保护仍独立生效。 */
    int32_t distance=f->position-m->current_origin;
    if(distance> SERVO_CURRENT_TRAVEL_COUNTS || distance< -SERVO_CURRENT_TRAVEL_COUNTS ||
       f->speed>SERVO_CURRENT_SPEED_CPS || f->speed< -SERVO_CURRENT_SPEED_CPS)
      return trip(m,MOT_RANGE);
  }
#endif
  if (m->mode!=MOT_CURRENT)
  {
#ifdef FOCD_MOTION_SERVO
    /* An exact rate leaves the saved fractional remainder unchanged. */
    if(m->accel_step)m->velocity=slew_whole(m->velocity,requested,m->accel_step);
    else
#endif
    m->velocity=slew(m->velocity,requested,m->cfg.accel,&m->speed_fraction);
#ifdef FOCD_MOTION_SERVO
    /* tick_guards bounds both speeds by 163840 counts/s. */
    int32_t err=m->velocity-f->speed;
#else
    int64_t err=(int64_t)m->velocity-f->speed;
#endif
    if (err>m->cfg.max_error || err< -(int32_t)m->cfg.max_error) return trip(m,MOT_TRACKING);
#if defined(FOCD_MOTION_SERVO) && FOCD_SERVO_RIPPLE_MA
    /* Track the operator's unmodified command for fault admission. The
     * local trajectory lead affects regulation only, within the same range. */
    err+=m->crest_cps;
    if(err< -(int32_t)m->cfg.max_error)err= -(int32_t)m->cfg.max_error;
    if(err>m->cfg.max_error)err=m->cfg.max_error;
#endif
    int64_t lim=(int64_t)m->cfg.max_current*4096;
    /* |err|<=65535 and Ki<=4096: the product fits int32. Explicit signed
     * truncation avoids an out-of-line 64-bit divide in the 1 kHz slot. */
    int32_t increment=(int32_t)err*m->cfg.speed_ki_q12;
    if(m->speed_integral_shift)
      increment=increment>=0?increment>>m->speed_integral_shift:
                            -((-increment)>>m->speed_integral_shift);
#ifdef FOCD_MOTION_SERVO
    /* 65535*4096 + 8000*4096 fits int32. Guard the P+I addition below. */
    int32_t sum=m->integral_q12+increment;
    /* A held rotor can build a large bias. Once it breaks free, unwind
     * stored torque in the direction of overspeed, never through zero.
     * 只释放同向积分，保留反向制动和原速度保护。 */
    int32_t unwind=SERVO_UNWIND_CPS;
#if FOCD_SERVO_RIPPLE_MA
    /* Avoid a persistent low-speed bias from bleeding I on every cog.
     * Retain the original breakaway rule during acceleration. */
    if(m->ripple_ready && m->velocity==m->target)unwind=SERVO_RIPPLE_UNWIND_CPS;
#endif
    if(f->speed>0 && err< -unwind && sum>0) {
      sum+=(err+unwind)*SERVO_UNWIND_Q12;
      if(sum<0)sum=0;
    } else if(f->speed<0 && err>unwind && sum<0) {
      sum+=(err-unwind)*SERVO_UNWIND_Q12;
      if(sum>0)sum=0;
    }
    int32_t cap=(int32_t)lim;
    int32_t candidate=sum>cap?cap:sum< -cap?-cap:sum;
    /* |error| <= 65535 and Kp <= 32768. Preserve the sign of any
     * overflowing P+I sum for both clamping and conditional integration. */
    int32_t proportional=err*m->cfg.speed_kp_q12;
    int32_t offset=candidate;
    int32_t demand;
#if FOCD_SERVO_RIPPLE_MA
    if(m->mode==MOT_VELOCITY && m->velocity)offset+=m->ripple_ma*4096;
#endif
    if(__builtin_add_overflow(proportional,offset,&demand))
      demand=proportional<0?INT32_MIN:INT32_MAX;
    if((demand<=cap && demand>=-cap) || (demand>cap && err<0) || (demand< -cap && err>0))
      m->integral_q12=candidate;
    current=(demand>cap?cap:demand< -cap?-cap:demand)/4096;
#else
    int64_t candidate=clip(m->integral_q12+increment,-lim,lim);
    int64_t demand=(int64_t)err*m->cfg.speed_kp_q12+candidate;
    if ((demand<=lim && demand>=-lim) || (demand>lim && err<0) || (demand< -lim && err>0))
      m->integral_q12=candidate;
    current=clip(demand/4096,-m->cfg.max_current,m->cfg.max_current);
#endif
  }
#ifdef FOCD_MOTION_SERVO
  if(m->current_step)m->iq=slew_whole(m->iq,current,m->current_step);
  else
#endif
  m->iq=slew(m->iq,current,m->cfg.current_slew,&m->current_fraction);
  if ((f->position==m->cfg.max_position && m->iq>0) ||
      (f->position==m->cfg.min_position && m->iq<0)) return trip(m,MOT_RANGE);
  if(out){out->iq_ma=m->iq;out->speed_target=m->velocity;
    out->position_target=m->mode>=MOT_POSITION ? m->target : f->position;out->valid=true;}
  return MOT_OK;
}

MOTION_OUTLINE MotionFault MotorMotion_Step(MotorMotion *m,uint32_t now,const MotionFeedback *f,MotionOutput *out)
{
  if(!out)return m?trip(m,MOT_CONFIG):MOT_CONFIG;
  return step_core(m,now,f,out);
}
#ifdef FOCD_MOTION_RECITAL
/* This 1 kHz slot does not share the phase update. Reserve scarce SRAM
 * for the seven individual current checks needed at 20 kHz. */
MOTION_OUTLINE
#else
MOTION_FASTCODE
#endif
MotionFault MotorMotion_Update(MotorMotion *m,uint32_t now,const MotionFeedback *f)
{
#ifdef FOCD_SERVO_MONITOR
  /* Keep the exact electrical guards on the same tick without pushing
   * the mechanical PI's registers on an already busy SSI slot. */
  if(m && (m->mode==MOT_OPENLOOP || m->mode==MOT_ALIGN)){
    MotionFault rc=tick_guards(m,now,f);
    if(rc || !m->running)return rc;
    m->velocity=m->iq=0;m->integral_q12=0;
    return MOT_OK;
  }
#elif !defined(FOCD_MOTION_SERVO)
  if(m && m->mode>=MOT_MUSIC) {
    MotionFault rc=tick_guards(m,now,f);
    if(rc || !m->running)return rc;
    m->velocity=m->iq=0;m->integral_q12=0;
    return MOT_OK;
  }
#endif
  return step_core(m,now,f,NULL);
}
