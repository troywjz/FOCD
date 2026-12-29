#ifndef MOTION_MUSIC_H
#define MOTION_MUSIC_H

#include "mini_score.h"

#define MOTION_MUSIC_COMMIT 0x3143554dU
#define MOTION_MUSIC_ABI 1U
#define MOTION_MUSIC_UPLOAD_BYTES 104U
#define MOTION_MUSIC_REPORT_BYTES 64U
#define MOTION_MUSIC_MAX_BATCH 4U
#define MOTION_MUSIC_TAIL_TICKS 200U
#define MOTION_MUSIC_MAX_END_TICK (MINI_SCORE_TICKS-3U*MOTION_MUSIC_TAIL_TICKS)
enum { MOTION_MUSIC_MOTION_LIMIT=64, MOTION_MUSIC_START_SPEED=128,
       MOTION_MUSIC_Q_LIMIT_MA=30, MOTION_MUSIC_SETTLED_MA=30,
       MOTION_MUSIC_SATURATED_TICKS=200 };

typedef struct {
  uint32_t start_tick, duration_ticks, freq_mhz, velocity;
} MotionMusicEventWord;

typedef struct {
  uint32_t commit, session, seq, op, first, count, total, end_tick, budget, check;
  MotionMusicEventWord events[MOTION_MUSIC_MAX_BATCH];
} MotionMusicUpload;

typedef enum {
  MOTION_MUSIC_IDLE=0, MOTION_MUSIC_BUFFERING, MOTION_MUSIC_PLAYING,
  MOTION_MUSIC_DONE, MOTION_MUSIC_STOPPED, MOTION_MUSIC_FAULT
} MotionMusicState;

typedef enum {
  MOTION_MUSIC_FAULT_NONE=0, MOTION_MUSIC_FAULT_PACKET,
  MOTION_MUSIC_FAULT_ORDER, MOTION_MUSIC_FAULT_EVENT,
  MOTION_MUSIC_FAULT_CAPACITY, MOTION_MUSIC_FAULT_SCORE
} MotionMusicFault;

typedef struct {
  uint32_t magic, abi, generation, state, fault, session, seq, loaded;
  uint32_t consumed, total, end_tick, tick, budget, capacity, peak_ma, reserved;
} MotionMusicReport;

typedef struct {
  MiniEventQueue queue;
  MiniScore score;
  volatile MotionMusicState state;
  volatile uint32_t cancel_epoch;
  MotionMusicFault fault;
  uint32_t session, seq, total, end_tick, tick, tail_ticks;
  uint16_t budget, peak_ma;
#ifdef FOCD_MOTION_RECITAL
  /* Each 10 kHz sample serves two 50 us frames. Indices count frames. */
  volatile uint32_t rendered, played;
  int8_t samples[64];
  int32_t origin;
  int16_t field_ma;
  uint16_t field_phase;
  int32_t q_error_sum;
  int16_t audio_ma;
  int16_t travel_error;
  bool rotating;
  int32_t target_speed;
  uint32_t planned_phase;
  int32_t planned_speed;
#endif
} MotionMusic;
#ifdef FOCD_MOTION_RECITAL
void MotionMusic_Render(MotionMusic *music);
/* Bench-only winding excitation. PI and vector clamp stay downstream. */
enum { RECITAL_DEAD_ZONE_MV=155, RECITAL_MV_PER_MA=1 };
/* Keep the field-amplitude fade separate from the speed ramps. */
enum { RECITAL_ZERO=398, RECITAL_PAIRS=7, RECITAL_FIELD_MA=150,
       RECITAL_CRUISE_MA=105, RECITAL_ROTATE_MV=500,
       RECITAL_BOOST_MA=156, RECITAL_ERROR_PER_MA=6, RECITAL_LEAD_LIMIT=620,
       RECITAL_DAMPING_DIV=96, RECITAL_DAMPING_LIMIT=190,
       RECITAL_PHASE_STEP=500,
       RECITAL_FADE_TICKS=5000, RECITAL_MAX_TRACK_ERROR=760,
       RECITAL_AUDIO_MA=20, RECITAL_REFERENCE_BUDGET=192, RECITAL_MAX_ROTATE_TICKS=5700000,
       RECITAL_ERROR_FILTER=16, RECITAL_FIELD_HZ=RECITAL_PAIRS, RECITAL_RAMP_TICKS=15000,
       RECITAL_POSITION_MAX=16383+RECITAL_MAX_TRACK_ERROR+
         (RECITAL_MAX_ROTATE_TICKS/MINI_FOC_HZ*RECITAL_FIELD_HZ*16384+RECITAL_PAIRS-1)/RECITAL_PAIRS };

/* Park transform of a stationary (audio, 0) vector. Round signed Q15
 * products to the nearest mA, including negative projections. */
static inline int32_t Recital_Project(int32_t audio,int32_t axis_q15)
{
  int32_t p=audio*axis_q15;
  return (p+16384-(p<0))>>15;
}
/* Match the accepted excerpt's two-voice gain even if a later chord
 * increases the global velocity budget. Never exceed the caller's peak. */
static inline int32_t Recital_Level(int32_t mix,int32_t budget,int32_t peak)
{
  if(budget<=RECITAL_REFERENCE_BUDGET)return mix;
  int32_t scaled=mix*budget/RECITAL_REFERENCE_BUDGET;
  return scaled>peak?peak:scaled< -peak?-peak:scaled;
}
/* Integrate a trapezoidal speed command in 20 kHz ticks. Both encoder and
 * phase use the same distance. 65536/20000 reduces to 2048/625.
 * Divide into whole groups before multiplying to stay in uint32_t. */
static inline uint32_t Recital_Advance(uint32_t t,uint32_t end)
{
  if(end<=2U*RECITAL_FADE_TICKS || t<=RECITAL_FADE_TICKS)return 0;
  const uint32_t run=end-2U*RECITAL_FADE_TICKS;
  const uint32_t ramp=run/2U<RECITAL_RAMP_TICKS?(run/2U)&~1U:RECITAL_RAMP_TICKS;
  const uint32_t x=t-RECITAL_FADE_TICKS;
  uint32_t area;
  if(x>=run)area=run-ramp;
  else if(x<ramp)area=x*x/(2U*ramp);
  else if(run-x<ramp)area=run-ramp-(run-x)*(run-x)/(2U*ramp);
  else area=x-ramp/2U;
  return (area/625U)*(2048U*RECITAL_FIELD_HZ)+
         (area%625U)*(2048U*RECITAL_FIELD_HZ)/625U;
}
#endif

/* ST-LINK ABI. Board integration uses one main producer and one IRQ consumer;
 * slots publish as a batch and lifecycle changes cancel in-flight producers. */
extern volatile MotionMusicUpload motion_music_upload;
extern volatile MotionMusicReport motion_music_report;

uint32_t MotionMusic_Check(const MotionMusicUpload *upload);
void MotionMusic_Init(MotionMusic *music);
bool MotionMusic_Poll(MotionMusic *music, volatile MotionMusicUpload *upload, bool idle);
bool MotionMusic_Start(MotionMusic *music, uint32_t session, uint16_t peak_ma);
int32_t MotionMusic_Next(MotionMusic *music);
void MotionMusic_Stop(MotionMusic *music);
void MotionMusic_Publish(const MotionMusic *music, volatile MotionMusicReport *report);

_Static_assert(sizeof(MotionMusicUpload)==MOTION_MUSIC_UPLOAD_BYTES,"music upload ABI");
_Static_assert(sizeof(MotionMusicReport)==MOTION_MUSIC_REPORT_BYTES,"music report ABI");

#endif
