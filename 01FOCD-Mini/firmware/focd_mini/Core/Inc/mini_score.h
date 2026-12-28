#ifndef MINI_SCORE_H
#define MINI_SCORE_H

#include "mini_tone.h"
#include "mini_foc.h"

#define MINI_VOICES 4U
#define MINI_EVENT_LIMIT 8192U
#define MINI_SCORE_TICKS (MINI_FOC_HZ * 600U)
#define MINI_QUEUE_CAPACITY 16U

typedef struct {
  uint32_t start_tick, duration_ticks, freq_mhz;
  uint8_t velocity; /* 1..127; rests are gaps between events */
} MiniEvent;

typedef enum {
  SCORE_OFF, SCORE_PLAYING, SCORE_DONE, SCORE_INVALID, SCORE_OVERLAP, SCORE_STARVED
} MiniScoreState;

/* One producer publishes loaded after slot writes; one IRQ consumer advances
 * consumed. Lifecycle reset is serialized by the motion-music state/epoch. */
typedef struct {
  MiniEvent slots[MINI_QUEUE_CAPACITY];
  uint32_t phase_steps[MINI_QUEUE_CAPACITY]; /* Producer-computed DDS invariant. */
  uint32_t count, end_tick;
  volatile uint32_t loaded, consumed;
  uint32_t previous_start, latest_end;
  uint16_t velocity_budget;
  bool invalid;
} MiniEventQueue;

typedef struct {
  const MiniEvent *events; /* Sorted, immutable, owned by caller until playback ends. */
  MiniEventQueue *queue;   /* Alternative bounded input, no ownership transfer. */
  uint32_t count, next, tick, end_tick;
  uint16_t peak_ma, velocity_budget;
  MiniTone voices[MINI_VOICES];
  MiniScoreState state;
} MiniScore;

/* Prepare outside the control tick. Reject overload before producing a sample. */
MiniScoreState MiniScore_Start(MiniScore *score, const MiniEvent *events,
                               uint32_t count, uint16_t peak_ma);
bool MiniQueue_Init(MiniEventQueue *queue, uint32_t count, uint32_t end_tick,
                    uint16_t velocity_budget);
bool MiniQueue_Push(MiniEventQueue *queue, uint32_t index, MiniEvent event);
MiniScoreState MiniScore_StartQueue(MiniScore *score, MiniEventQueue *queue, uint16_t peak_ma);
int32_t MiniScore_Next(MiniScore *score);
void MiniScore_Stop(MiniScore *score);

#endif
