#include "motor_song.h"
#include <stddef.h>

_Static_assert(sizeof(SongNote) == 16 && sizeof(MotorSong) == 2064, "score ABI");
_Static_assert(SONG_ACTIVE_US + SONG_GAP_US == SONG_SLOT_US, "window recovery time");
_Static_assert(SONG_HIGH_TICKS == 180 && SONG_MIN_GAP_US >= 200, "review pulse budget");

/* CRC-32/ISO-HDLC over the packed, little-endian note records. */
uint32_t MotorSong_Crc(const MotorSong *s)
{
  if (!s || s->count > SONG_CAPACITY) return 0;
  const uint8_t *p = (const uint8_t *)s->notes;
  uint32_t crc = UINT32_MAX;
  for (unsigned n = 0; n < sizeof(SongNote)*s->count; ++n)
  {
    crc ^= p[n];
    for (unsigned bit = 0; bit < 8; ++bit)
      crc = (crc >> 1) ^ ((0U - (crc & 1U)) & 0xedb88320U);
  }
  return ~crc;
}

static bool note_valid(const SongNote *n)
{
  return n && n->ticks >= SONG_MIN_TICKS && n->ticks <= SONG_MAX_TICKS &&
         n->start_tick <= SONG_LIMIT - n->ticks &&
         n->freq_mhz >= SONG_MIN_MHZ && n->freq_mhz <= SONG_MAX_MHZ &&
         n->velocity && n->velocity <= 127;
}

bool MotorSong_Valid(const MotorSong *s)
{
  if (!s || s->magic != SONG_MAGIC || !s->count || s->count > SONG_CAPACITY ||
      s->crc != MotorSong_Crc(s)) return false;
  uint32_t end = 0;
  for (unsigned i = 0; i < s->count; ++i)
  {
    const SongNote *n = &s->notes[i];
    if (!note_valid(n) || n->start_tick < end) return false;
    end = n->start_tick + n->ticks;
  }
  return end == s->end_tick;
}

unsigned MotorSong_Parts(const SongNote *note)
{
  if (!note_valid(note)) return 0;
  return (note->ticks * SONG_TICK_US + SONG_SLOT_US - 1U) / SONG_SLOT_US;
}

static bool axis_valid(unsigned axis) { return axis == 1 || axis == 2 || axis == 4; }

static bool append(SongWindow *w, uint32_t us, unsigned mask)
{
  if (w->count >= SONG_CAP || us >= w->span_us ||
      (w->count && us < (uint32_t)w->at_us[w->count-1] + SONG_MIN_GAP_US)) return false;
  w->at_us[w->count] = (uint16_t)us;
  w->mask[w->count++] = (uint8_t)mask;
  w->digest = (w->digest ^ (us*8U + mask)) * 16777619U;
  return true;
}

bool MotorSong_Check(const SongWindow *w, unsigned axis)
{
  if (!w || !axis_valid(axis) || w->count < 6 || w->count > SONG_CAP ||
      !w->span_us || w->span_us > SONG_ACTIVE_US) return false;
  uint32_t digest = 2166136261U;
  int balance = 0;
  for (unsigned i = 0; i < w->count; ++i)
  {
    unsigned t = w->at_us[i], m = w->mask[i];
    if ((m != axis && m != (7U ^ axis)) || t >= w->span_us ||
        (i && t < (unsigned)w->at_us[i-1] + SONG_MIN_GAP_US)) return false;
    balance += m == axis ? 1 : -1;
    if (balance > 2 || balance < 0) return false;
    digest = (digest ^ (t*8U + m)) * 16777619U;
  }
  return !balance && digest == w->digest;
}

bool MotorSong_Pilot(unsigned axis, SongWindow *w)
{
  if (!w || !axis_valid(axis)) return false;
  *w = (SongWindow){.span_us = 6500, .digest = 2166136261U};
  for (unsigned i = 0; i < SONG_PILOT_PULSES; ++i)
    if (!append(w, i*500U, (i & 1U) ? (7U ^ axis) : axis)) return false;
  return MotorSong_Check(w, axis);
}

/* Precompute while DRVOFF is high. Compute each edge from the original
 * note phase; rounding individual periods would accumulate pitch error. */
bool MotorSong_Build(const SongNote *n, unsigned part, unsigned axis, unsigned level,
                     SongWindow *w)
{
  unsigned parts = MotorSong_Parts(n);
  if (!w || part >= parts || !axis_valid(axis) || level < 1 || level > 2) return false;
  const uint32_t duration = n->ticks * SONG_TICK_US;
  const uint32_t start = n->start_tick * SONG_TICK_US;
  const uint32_t begin = duration * part / parts;
  const uint32_t end = duration * (part + 1U) / parts - SONG_GAP_US;
  const uint32_t base = (start + begin) / 1000U;
  *w = (SongWindow){.start_ms = base, .span_us = end - begin, .digest = 2166136261U};
  /* Round the foreground slot to ms, then recover its fractional phase in
   * the timer. Retain a full rest between notes/windows; never split a pair. */
  const uint32_t f = n->freq_mhz;
  unsigned cycle = (unsigned)(((uint64_t)begin*f + 999999999U) / 1000000000U);
  uint32_t fraction = start + begin - base*1000U;
  for (;; ++cycle)
  {
    uint32_t pos = (uint32_t)(((uint64_t)(2U*cycle)*500000000U + f/2U) / f);
    uint32_t neg = (uint32_t)(((uint64_t)(2U*cycle+1U)*500000000U + f/2U) / f);
    if (pos < begin || neg < begin) return false;
    /* Low level uses one impulse per half-cycle. At level 2, velocity
     * determines how many cycles also get the second, symmetric impulse. */
    unsigned extra = level == 2 && ((cycle*73U + 19U) % 127U < n->velocity) ?
                     SONG_MIN_GAP_US : 0U;
    pos = pos - begin + fraction;
    neg = neg - begin + fraction;
    if (neg + extra + 100U >= w->span_us) break;
    if (!append(w, pos, axis) || (extra && !append(w, pos+extra, axis)) ||
        !append(w, neg, 7U ^ axis) || (extra && !append(w, neg+extra, 7U ^ axis)))
      return false;
  }
  return MotorSong_Check(w, axis);
}

bool MotorSong_Measure(SongResponse *r, unsigned axis, unsigned mask,
                       const uint16_t before[3], const uint16_t after[3])
{
  if (!r || !before || !after || !axis_valid(axis) || (mask != axis && mask != (7U ^ axis)) ||
      r->positive > SONG_CAP/2 || r->negative > SONG_CAP/2 ||
      r->positive + r->negative >= SONG_CAP) return false;
  unsigned a = axis == 1 ? 0 : axis == 2 ? 1 : 2;
  unsigned sign = mask != axis;
  int d[3];
  for (unsigned k = 0; k < 3; ++k)
  {
    if (!before[k] || !after[k] || before[k] >= 4095 || after[k] >= 4095) return false;
    d[k] = (int)after[k] - before[k];
    unsigned magnitude = (unsigned)(d[k] < 0 ? -d[k] : d[k]);
    if (magnitude > r->peak_delta) r->peak_delta = magnitude;
  }
  /* Remove common mode before inspecting the two polarities separately. */
  int p = 3*d[a] - d[0] - d[1] - d[2];
  r->axis_sum[sign] += sign ? -p : p;
  r->side_sum[sign] += d[(a+1)%3] - d[(a+2)%3];
  if (sign) ++r->negative;
  else ++r->positive;
  if (r->negative > r->positive || r->positive - r->negative > 2U) return false;
  r->pairs = r->negative;
  return true;
}

bool MotorSong_Response(const SongResponse *r)
{
  if (!r || r->positive < 3 || r->positive != r->negative || r->positive > SONG_CAP/2) return false;
  for (unsigned k = 0; k < 2; ++k)
  {
    int32_t p = r->axis_sum[k], q = r->side_sum[k];
    if (p < (int32_t)(3U*4U*r->positive) || 4*q >= p || 4*q <= -p) return false;
  }
  return true;
}
