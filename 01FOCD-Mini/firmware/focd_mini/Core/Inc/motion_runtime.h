#ifndef MOTION_RUNTIME_H
#define MOTION_RUNTIME_H
#include "motion_mailbox.h"
#ifdef FOCD_MOTION_SERVO
#include "servo_stall.h"
#endif
#include "mini_foc.h"
#include "mini_spi.h"
#include "motion_music.h"
#include "encoderless.h"
#define MOTION_WEAK_MAX_DELTA_COUNT 64U
#define MOTION_WEAK_SPEED_FILTER_DIVIDER 8
#define MOTION_WEAK_SPEED_INTEGRAL_SHIFT 3U

/* Frame-driven integration kernel, no peripheral handles or enable writes.
 * Call once per fresh 50 us ADC/SSI frame. The caller must shut the bridge
 * down unless result.valid is true. Outer loop and mailbox run every 20 frames. */
typedef enum { RUN_OK, RUN_CONFIG, RUN_FRAME, RUN_ENCODER, RUN_ADC, RUN_MOTION, RUN_FOC,
               RUN_ACTUATOR, RUN_MUSIC, RUN_ENCODERLESS } RuntimeFault;
typedef struct {
  MiniAdcConfig adc;
  MiniFocConfig foc;
  MotionConfig motion;
  bool calibration_valid;
  bool encoderless; /* Commanded electrical frame; mechanical feedback unavailable. */
  bool sensor_tracking; /* Validate and report SSI while retaining electrical-frame control. */
  uint8_t control_divider; /* 0/1: 20 kHz; 2: FOC 10 kHz, ADC guards/STOP 20 kHz. */
  uint16_t operating_zero[3]; /* PWM-active current zeros; cfg.adc remains the Hi-Z set. */
  bool operating_zero_valid;
  bool allow_weak_magnet; /* Explicit bounded bench mode; CRC/lost-track/jump gates remain. */
} RuntimeConfig;
typedef struct {
  uint32_t seq, time_us;
  uint16_t adc[4];
  uint8_t ssi[3];
  bool fresh, driver_ok, calibration_valid;
  bool ssi_idle_high; /* Board observed deselected MISO high before this frame. */
  bool pwm_active; /* Physical state captured with ADC; consumed after frame validation. */
  bool ssi_updated; /* Divider 2: odd ADC sequence has a new SSI transfer. */
} RuntimeInput;
typedef struct {
  MiniFocOutput foc;
  int32_t position, speed, iq_ref_ma;
  bool valid, prime; /* Prime requests a neutral arm-only slot, no compare apply. */
} RuntimeOutput;
/* First ADC rejection, magic 0x4d415452 published last; init clears it.
 * Currents/limits are mA, bus is mV, time is the runtime's relative us.
 * raw[] keeps ADC order; current_ma[] uses the effective phase mapping. */
typedef enum { MOTION_ADC_TRIP_CONVERT=1, MOTION_ADC_TRIP_PHASE=2,
               MOTION_ADC_TRIP_RESIDUAL=3, MOTION_ADC_TRIP_BUS=4 } MotionAdcTripReason;
typedef struct {
  uint32_t magic, reason, seq, time_us;
  uint32_t raw[4];
  int32_t current_ma[3], residual_ma;
  uint32_t bus_mv, phase_limit, residual_limit, motor_mode;
} MotionAdcTrip;
extern volatile MotionAdcTrip motion_adc_trip;
/* Number of isolated residual samples replaced by neutral voltage frames. */
extern volatile uint32_t motion_voltage_residual_events;
extern volatile uint32_t motion_weak_magnet_frames;
#ifdef FOCD_SERVO_MONITOR
/* Only first-isolated residuals have physical PWM and a valid prior output.
 * Preserve the first event and a ring of the latest 16, read after STOP. */
typedef struct {
  uint32_t seq;
  uint16_t raw[4],angle,phase;
} ResidualEvent;
typedef struct { uint32_t magic; ResidualEvent event[17]; } ResidualLog;
_Static_assert(sizeof(ResidualEvent)==16 && sizeof(ResidualLog)==276,"residual ABI");
extern ResidualLog *servo_residual_log;
#ifdef FOCD_SERVO_PAIRED_ADC
void MotionBoard_RecordPair(unsigned slot);
#endif
static inline void MotionRuntime_RecordResidual(const RuntimeInput *in,uint16_t angle,uint16_t phase)
{
  if(!servo_residual_log)return;
  uint32_t count=motion_voltage_residual_events;
  unsigned slot=count==1U?0U:1U+((count-2U)&15U);
  ResidualEvent *v=&servo_residual_log->event[slot];
  v->seq=in->seq;v->angle=angle;v->phase=phase;
  __builtin_memcpy(v->raw,in->adc,sizeof v->raw);
#ifdef FOCD_SERVO_PAIRED_ADC
  MotionBoard_RecordPair(slot);
#endif
}
#endif
typedef struct {
  RuntimeConfig cfg;
  MiniAdcPrepared adc_prepared;
  MiniAdcPrepared operating_adc_prepared;
  MotorMotion motor;
  MotionMailbox mailbox;
  MiniFoc foc;
  MiniFocOutput held_output;
#ifndef FOCD_MOTION_SERVO
  MotionMusic music;
#endif
  Encoderless electrical;
#ifndef FOCD_MOTION_SERVO
  volatile MotionMusicUpload *music_upload;
#endif
  MotionFeedback feedback;
  RuntimeFault fault;
  MiniSpiResult sensor_fault;
  MiniAdcResult adc_fault;
  MiniFocResult foc_fault;
  uint32_t previous_us, previous_seq, elapsed_ms, frames;
  uint32_t control_seq;
  int32_t speed_q8;
  uint16_t previous_angle, speed_angle, previous_raw_angle;
#ifndef FOCD_MOTION_SERVO
  uint16_t music_anchor, music_saturated;
#endif
  uint8_t last_sensor_mg, voltage_residual_streak;
  bool seen, foc_active;
#ifndef FOCD_MOTION_SERVO
  bool music_started;
#endif
  bool electrical_started, prime_pending, slow_started;
  bool held_valid;
#ifdef FOCD_MOTION_SERVO
  ServoStall stall;
  uint8_t adc_magnitude[256]; /* exact shared scale for Hi-Z and PWM offsets */
  bool adc_lut_ready;
#ifdef FOCD_SERVO_FIELD
  struct {
    int16_t error, torque, cogging, d, q, vd, vq;
    uint16_t phase;
    bool active, anchored;
#ifdef FOCD_SERVO_REMOUNT
    int8_t map_ma;
#endif
  } field;
#endif
#endif
#ifndef FOCD_MOTION_SERVO
  bool music_prepare_in_main;
  volatile uint32_t music_prepare_fault;
#endif
} MotionRuntime;
RuntimeFault MotionRuntime_Init(MotionRuntime *r, const RuntimeConfig *cfg);
#ifndef FOCD_MOTION_SERVO
void MotionRuntime_PrepareMusic(MotionRuntime *runtime);
#endif
RuntimeFault MotionRuntime_Step(MotionRuntime *r, const RuntimeInput *in,
                                volatile MotionUpload *upload, RuntimeOutput *out);
#endif
