#include "mini_score.h"
#include "mini_memory.h"
#include "motion_critical.h"
#include <stddef.h>

static bool valid_event(MiniEvent e, uint32_t end)
{
  return e.start_tick < end && e.duration_ticks >= 2U &&
         e.duration_ticks <= end - e.start_tick &&
         e.velocity && e.velocity <= 127U && e.freq_mhz && e.freq_mhz < MINI_FOC_HZ * 500U;
}

bool MiniQueue_Init(MiniEventQueue *q, uint32_t count, uint32_t end, uint16_t budget)
{
  if (!q) return false;
  MiniMemory_Clear(q, sizeof(*q));
  q->invalid = true;
  if (!count || count > MINI_EVENT_LIMIT || end < 2U || end > MINI_SCORE_TICKS ||
      budget < 127U || budget > MINI_VOICES * 127U) return false;
  q->count = count;
  q->end_tick = end;
  q->velocity_budget = budget;
  q->invalid = false;
  return true;
}

bool MiniQueue_Push(MiniEventQueue *q, uint32_t index, MiniEvent e)
{
  if (!q || q->invalid) return false;
  if (index != q->loaded || index >= q->count || !valid_event(e, q->end_tick) ||
      e.start_tick < q->previous_start)
  {
    q->invalid = true;
    return false;
  }
  if (q->loaded - q->consumed >= MINI_QUEUE_CAPACITY) return false;
  q->previous_start = e.start_tick;
  if (e.start_tick + e.duration_ticks > q->latest_end)
    q->latest_end = e.start_tick + e.duration_ticks;
  if (index + 1U == q->count && q->latest_end != q->end_tick)
  {
    q->invalid = true;
    return false;
  }
  q->slots[index % MINI_QUEUE_CAPACITY] = e;
  q->phase_steps[index % MINI_QUEUE_CAPACITY] = MiniTone_PhaseStep(e.freq_mhz);
  MotionDataBarrier();
  ++q->loaded;
  return true;
}

MiniScoreState MiniScore_StartQueue(MiniScore *s, MiniEventQueue *q, uint16_t peak_ma)
{
  if (!s) return SCORE_INVALID;
  MiniMemory_Clear(s, sizeof(*s));
  s->state = SCORE_INVALID;
  if (!q || q->invalid || !q->loaded || q->consumed || !peak_ma) return s->state;
  s->queue = q;
  s->count = q->count;
  s->end_tick = q->end_tick;
  s->velocity_budget = q->velocity_budget;
  s->peak_ma = peak_ma;
  s->state = SCORE_PLAYING;
  return s->state;
}

void MiniScore_Stop(MiniScore *s)
{
  if (s) MiniMemory_Clear(s, sizeof(*s));
}

MiniScoreState MiniScore_Start(MiniScore *s, const MiniEvent *events,
                               uint32_t count, uint16_t peak_ma)
{
  if (!s) return SCORE_INVALID;
  MiniMemory_Clear(s, sizeof(*s));
  s->state = SCORE_INVALID;
  if (!events || !count || count > MINI_EVENT_LIMIT || !peak_ma) return s->state;

  /* 全曲统一归一化，音符结束时不突然放大仍在持续的声音。 */
  uint32_t ends[MINI_VOICES] = {0};
  uint8_t levels[MINI_VOICES] = {0};
  unsigned budget = 127;
  for (uint32_t n = 0; n < count; ++n)
  {
    const MiniEvent *e = events + n;
    if ((n && e->start_tick < events[n-1].start_tick) || !valid_event(*e, MINI_SCORE_TICKS))
      return s->state;
    unsigned free_slot = MINI_VOICES;
    unsigned sum = e->velocity;
    for (unsigned v = 0; v < MINI_VOICES; ++v)
    {
      if (ends[v] <= e->start_tick) free_slot = v;
      else sum += levels[v];
    }
    if (free_slot == MINI_VOICES)
    {
      s->state = SCORE_OVERLAP;
      return s->state;
    }
    ends[free_slot] = e->start_tick + e->duration_ticks;
    levels[free_slot] = e->velocity;
    if (ends[free_slot] > s->end_tick) s->end_tick = ends[free_slot];
    if (sum > budget) budget = sum;
  }
  s->velocity_budget = (uint16_t)budget;
  s->events = events;
  s->count = count;
  s->peak_ma = peak_ma;
  s->state = SCORE_PLAYING;
  return s->state;
}

static const MiniEvent *peek(MiniScore *s)
{
  if (s->next == s->count) return NULL;
  if (!s->queue) return &s->events[s->next];
  if (s->next >= s->queue->loaded)
  {
    /* 缺少下一事件时无法区分休止和断供，不重复旧指令。 */
    s->state = SCORE_STARVED;
    return NULL;
  }
  MotionDataBarrier();
  return &s->queue->slots[s->next % MINI_QUEUE_CAPACITY];
}

int32_t MiniScore_Next(MiniScore *s)
{
  if (!s || s->state != SCORE_PLAYING) return 0;
  if (s->queue && s->queue->invalid)
  {
    s->state = SCORE_INVALID;
    return 0;
  }
  /* Only free slots can start events. Work per tick is bounded by MINI_VOICES. */
  int32_t mix = 0;
  const MiniEvent *e = peek(s);
  for (unsigned v = 0; v < MINI_VOICES; ++v)
  {
    MiniTone *voice = &s->voices[v];
    if (!voice->active && e && e->start_tick == s->tick)
    {
      uint16_t amp = (uint16_t)((uint32_t)s->peak_ma * e->velocity / s->velocity_budget);
      uint32_t step=s->queue ? s->queue->phase_steps[s->next % MINI_QUEUE_CAPACITY] : 0U;
      if (!(step ? MiniTone_StartStep(voice,step,e->duration_ticks,amp) :
                    MiniTone_StartTicks(voice,e->freq_mhz,e->duration_ticks,amp)))
      {
        s->state = SCORE_INVALID;
        return 0;
      }
      ++s->next;
      if (s->queue) {
        MotionDataBarrier();
        s->queue->consumed = s->next;
      }
      e = peek(s);
      if (s->state == SCORE_STARVED) return 0;
    }
    mix += MiniTone_Next(voice);
  }
  if (s->state != SCORE_PLAYING) return 0;
  if ((e && e->start_tick <= s->tick) ||
      mix < -(int32_t)s->peak_ma || mix > s->peak_ma)
  {
    s->state = SCORE_INVALID;
    return 0;
  }
  if (++s->tick == s->end_tick) s->state = SCORE_DONE;
  return mix;
}
