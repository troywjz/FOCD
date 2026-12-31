#ifndef MOTOR_MOTION_H
#define MOTOR_MOTION_H
#include <stdbool.h>
#include <stdint.h>

/* 1 kHz outer loop. Mechanical position and velocity use 16384 counts/turn.
 * Output is q-axis current in mA for mechanical modes. Electrical modes own
 * their d-axis/voltage reference in the 20 kHz runtime (mode 10 uses mV).
 * Pure control policy: no RAM transport, peripheral access, or output enable. */
typedef enum { MOT_DISABLED, MOT_CURRENT, MOT_VELOCITY, MOT_POSITION, MOT_RELATIVE, MOT_MUSIC,
               MOT_OPENLOOP, MOT_STATOR_MUSIC, MOT_CURRENT_PROBE, MOT_ALIGN=9,
               MOT_VOLTAGE_OPENLOOP=10, MOT_ROTATING_MUSIC=11, MOT_HAPTIC=12 } MotionMode;
#ifdef FOCD_MOTION_SERVO
#include "servo_config.h"
#define MOT_LAST_MODE MOT_HAPTIC
#elif defined(FOCD_MOTION_RECITAL)
#define MOT_LAST_MODE MOT_ROTATING_MUSIC
#else
#define MOT_LAST_MODE MOT_VOLTAGE_OPENLOOP
#endif
#ifdef FOCD_MOTION_SERVO
static inline bool MotorMotion_IsMechanical(MotionMode mode)
{
  return (mode>=MOT_CURRENT && mode<=MOT_RELATIVE) || mode==MOT_HAPTIC;
}
#endif
static inline bool MotorMotion_IsMusic(MotionMode mode)
{
  return mode==MOT_MUSIC || mode==MOT_STATOR_MUSIC
#ifdef FOCD_MOTION_RECITAL
    || mode==MOT_ROTATING_MUSIC
#endif
    ;
}
enum { MOTION_MUSIC_MAX_MS=600000U };
typedef enum { MOT_OK, MOT_CONFIG, MOT_ORDER, MOT_FEEDBACK, MOT_EXPIRED, MOT_TIMING,
               MOT_RANGE, MOT_TRACKING, MOT_STALLED } MotionFault;
typedef struct {
  uint32_t lease_ms, max_duration_ms, max_speed, accel, current_slew;
  int32_t min_position, max_position;
  uint16_t max_current, max_error;
  uint16_t position_kp_q12, speed_kp_q12, speed_ki_q12;
} MotionConfig;
typedef struct {
  uint32_t seq;
  MotionMode mode;
  int32_t target; /* mA/counts/s/counts by mode. Mode 10: signed ((mV<<16)|electrical_mHz). */
  uint32_t duration_ms;
} MotionCommand;
typedef struct {
  int32_t position, speed;
  bool calibrated, encoder_ok, driver_ok, current_ok;
} MotionFeedback;
typedef struct {
  int32_t iq_ma, speed_target, position_target;
  bool valid; /* false requires caller to execute hardware shutdown */
} MotionOutput;
typedef struct {
  MotionConfig cfg;
  MotionMode mode;
  MotionFault fault;
  uint32_t seq, lease_at, started_at, duration, last_at;
  int32_t target, velocity, iq;
#ifdef FOCD_MOTION_SERVO
  /* |I| <= 8000*4096, slew remainders below 1000. */
  int32_t integral_q12, speed_fraction, current_fraction;
  int32_t current_origin; /* unwrapped position on entry to direct current mode */
  uint16_t accel_step, current_step; /* nonzero only for whole units per ms */
#if FOCD_SERVO_RIPPLE_MA
  int8_t ripple_ma;
  bool ripple_ready;
  int16_t crest_cps;
#endif
#else
  int64_t integral_q12, speed_fraction, current_fraction;
#endif
  bool seen, running, electrical_qualified;
  uint8_t speed_integral_shift; /* Internal gain refinement: Ki / 2^shift; default 0. */
} MotorMotion;
MotionFault MotorMotion_Init(MotorMotion *m, const MotionConfig *cfg);
MotionFault MotorMotion_Command(MotorMotion *m, uint32_t now, const MotionCommand *cmd,
                                const MotionFeedback *feedback);
MotionFault MotorMotion_Heartbeat(MotorMotion *m, uint32_t now, uint32_t seq);
MotionFault MotorMotion_Step(MotorMotion *m, uint32_t now, const MotionFeedback *f, MotionOutput *out);
/* Same guarded state update, without materializing an unused output struct. */
MotionFault MotorMotion_Update(MotorMotion *m,uint32_t now,const MotionFeedback *f);
void MotorMotion_Stop(MotorMotion *m);
#endif
