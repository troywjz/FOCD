#ifndef MOTION_RUNTIME_H
#define MOTION_RUNTIME_H
#include "motion_mailbox.h"
#include "mini_foc.h"
#include "mini_spi.h"
#include "motion_music.h"
#include "encoderless.h"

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
} RuntimeConfig;
typedef struct {
  uint32_t seq, time_us;
  uint16_t adc[4];
  uint8_t ssi[3];
  bool fresh, driver_ok, calibration_valid;
  bool ssi_idle_high; /* Board observed deselected MISO high before this frame. */
} RuntimeInput;
typedef struct {
  MiniFocOutput foc;
  int32_t position, speed, iq_ref_ma;
  bool valid, prime; /* Prime requests a neutral arm-only slot, no compare apply. */
} RuntimeOutput;
typedef struct {
  RuntimeConfig cfg;
  MiniAdcPrepared adc_prepared;
  MotorMotion motor;
  MotionMailbox mailbox;
  MiniFoc foc;
  MotionMusic music;
  Encoderless electrical;
  volatile MotionMusicUpload *music_upload;
  MotionFeedback feedback;
  RuntimeFault fault;
  MiniSpiResult sensor_fault;
  MiniAdcResult adc_fault;
  MiniFocResult foc_fault;
  uint32_t previous_us, previous_seq, elapsed_ms, frames;
  int32_t speed_q8;
  uint16_t previous_angle, speed_angle, previous_raw_angle, music_anchor, music_saturated;
  uint8_t last_sensor_mg;
  bool seen, foc_active, music_started, electrical_started, prime_pending, slow_started;
  bool music_prepare_in_main;
  volatile uint32_t music_prepare_fault;
} MotionRuntime;
RuntimeFault MotionRuntime_Init(MotionRuntime *r, const RuntimeConfig *cfg);
void MotionRuntime_PrepareMusic(MotionRuntime *runtime);
RuntimeFault MotionRuntime_Step(MotionRuntime *r, const RuntimeInput *in,
                                volatile MotionUpload *upload, RuntimeOutput *out);
#endif
