#ifndef MINI_PLAYBACK_H
#define MINI_PLAYBACK_H

#include "mini_score.h"
#include "mini_spi.h"

/* Pure shadow controller: one raw feedback frame in, one *proposed* command out. */
typedef struct {
  MiniAdcConfig adc;
  MiniFocConfig foc;
  uint16_t peak_ma, max_iq_ma, phase_rms_ma, max_motion_counts;
  uint16_t max_saturated_ticks, max_vbat_age_ticks, settle_ticks, settled_ma;
  uint16_t ff_mohm, ff_uh;  /* Both zero disables locked-rotor feedforward. */
} MiniPlaybackConfig;

typedef struct {
  uint32_t adc_seq, encoder_seq;
  uint16_t adc[4], vbat_age_ticks;
  uint8_t ssi[3];
  bool driver_ok;
} MiniFeedback;

typedef enum {
  PLAY_OFF, PLAY_ACTIVE, PLAY_DONE, PLAY_CONFIG, PLAY_SCORE, PLAY_DRIVER,
  PLAY_STALE, PLAY_ADC, PLAY_ENCODER, PLAY_MOTION, PLAY_FOC, PLAY_TORQUE,
  PLAY_SATURATION, PLAY_RMS, PLAY_SETTLE
} MiniPlayState;

typedef struct {
  MiniScore score;
  MiniFoc foc;
  MiniPlaybackConfig cfg;
  MiniPlayState state;
  MiniSpiResult encoder_result;
  MiniAdcResult adc_result;
  int32_t preview_ma[2];
  int32_t pending_id_ma, pending_ff_mv;
  bool prepared, anchor_set;
  uint64_t phase_msq[3];
  uint32_t tick;
  uint16_t start_count, saturated_ticks;
} MiniPlayback;

typedef struct {
  int32_t id_ref_ma;
  MiniFocOutput foc;
} MiniCommand;

/* Prepare once outside the 20 kHz loop. Supply immutable events and calibrated limits. */
MiniPlayState MiniPlayback_Start(MiniPlayback *p, const MiniPlaybackConfig *cfg,
                                 const MiniEvent *events, uint32_t count);
MiniPlayState MiniPlayback_StartQueue(MiniPlayback *p, const MiniPlaybackConfig *cfg,
                                      MiniEventQueue *queue);
/* Optional serialized preview outside the sampling deadline. No feedback consumed. */
MiniPlayState MiniPlayback_Prepare(MiniPlayback *p);
MiniPlayState MiniPlayback_Step(MiniPlayback *p, const MiniFeedback *in, MiniCommand *out);
void MiniPlayback_Stop(MiniPlayback *p);

#endif
