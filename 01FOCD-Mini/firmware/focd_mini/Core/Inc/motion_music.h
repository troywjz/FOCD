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
} MotionMusic;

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
