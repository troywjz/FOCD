#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "motor_song.h"


static MotorSong make_song(const SongNote *notes, unsigned count)
{
  MotorSong s = {.magic = SONG_MAGIC, .count = count};
  for (unsigned i = 0; i < count; ++i) s.notes[i] = notes[i];
  if (count) s.end_tick = notes[count - 1].start_tick + notes[count - 1].ticks;
  s.crc = MotorSong_Crc(&s);
  return s;
}

static void test_score(void)
{
  const SongNote note = {0, 1200, 440000, 90};
  assert(MotorSong_Parts(&note) == 2); /* 60 ms split over two 48 ms slots */
  const SongNote limits[] = {
    {0, SONG_MIN_TICKS, SONG_MIN_MHZ, 1},
    {SONG_MIN_TICKS, SONG_MAX_TICKS, SONG_MAX_MHZ, 127}
  };
  MotorSong s = make_song(limits, 2);
  assert(MotorSong_Valid(&s));
  assert(s.end_tick == 21200);
  assert(MotorSong_Crc(&s) != 0);

  MotorSong bad = s;
  bad.crc ^= 1U;
  assert(!MotorSong_Valid(&bad));
  bad = s; bad.magic ^= 1U; assert(!MotorSong_Valid(&bad));
  bad = s; bad.end_tick++; assert(!MotorSong_Valid(&bad));
  bad = s; bad.count = 0; bad.crc = MotorSong_Crc(&bad); assert(!MotorSong_Valid(&bad));
  bad = s; bad.count = SONG_CAPACITY + 1U; assert(!MotorSong_Valid(&bad));
  assert(MotorSong_Crc(NULL) == 0);
  bad.count = SONG_CAPACITY + 1U; assert(MotorSong_Crc(&bad) == 0);
  assert(!MotorSong_Valid(NULL));

  const SongNote invalid[] = {
    {0, SONG_MIN_TICKS - 1U, 440000, 1},
    {0, SONG_MAX_TICKS + 1U, 440000, 1},
    {0, SONG_MIN_TICKS, SONG_MIN_MHZ - 1U, 1},
    {0, SONG_MIN_TICKS, SONG_MAX_MHZ + 1U, 1},
    {0, SONG_MIN_TICKS, 440000, 0},
    {0, SONG_MIN_TICKS, 440000, 128},
    {SONG_LIMIT - SONG_MIN_TICKS + 1U, SONG_MIN_TICKS, 440000, 1}
  };
  for (unsigned i = 0; i < sizeof invalid / sizeof invalid[0]; ++i) {
    assert(MotorSong_Parts(&invalid[i]) == 0);
    MotorSong one = make_song(&invalid[i], 1);
    assert(!MotorSong_Valid(&one));
  }
  const SongNote overlap[] = {{0,1200,440000,10},{1199,1200,440000,10}};
  MotorSong overlap_song = make_song(overlap, 2);
  assert(!MotorSong_Valid(&overlap_song));
  const SongNote out_of_order[] = {{2400,1200,440000,10},{0,1200,440000,10}};
  MotorSong order_song = make_song(out_of_order, 2);
  assert(!MotorSong_Valid(&order_song));
  const SongNote contiguous[] = {{0,1200,440000,10},{1200,1200,440000,10}};
  MotorSong contiguous_song = make_song(contiguous, 2);
  assert(MotorSong_Valid(&contiguous_song));
  assert(MotorSong_Parts(NULL) == 0);
}

static void check_balanced_window(const SongWindow *w, unsigned axis,
                                  unsigned expected_min, unsigned expected_max)
{
  assert(MotorSong_Check(w, axis));
  unsigned pos = 0, neg = 0;
  for (unsigned i = 0; i < w->count; ++i) {
    assert(w->at_us[i] < w->span_us);
    assert(w->mask[i] == axis || w->mask[i] == (7U ^ axis));
    if (w->mask[i] == axis) ++pos; else ++neg;
    if (i) assert(w->at_us[i] - w->at_us[i - 1] >= SONG_MIN_GAP_US);
  }
  assert(pos == neg);
  assert(pos >= expected_min && pos <= expected_max);
}

static void test_build_and_phase(void)
{
  const unsigned axes[] = {1, 2, 4};
  const unsigned freqs[] = {SONG_MIN_MHZ, 440000, SONG_MAX_MHZ};
  for (unsigned a = 0; a < 3; ++a) for (unsigned f = 0; f < 3; ++f) {
    SongNote n = {7, 2000, freqs[f], 127};
    const unsigned parts = MotorSong_Parts(&n);
    assert(parts == 3);
    unsigned total_pos = 0;
    for (unsigned p = 0; p < parts; ++p) {
      SongWindow w;
      assert(MotorSong_Build(&n, p, axes[a], 2, &w));
      assert(w.start_ms == (n.start_tick * SONG_TICK_US +
                            n.ticks * SONG_TICK_US * p / parts) / 1000U);
      assert(w.span_us <= SONG_ACTIVE_US);
      assert(w.span_us > 0);
      check_balanced_window(&w, axes[a], 1, SONG_CAP / 2);
      total_pos += w.count / 2;
      /* Level one keeps one positive and negative impulse per cycle. */
      SongWindow low;
      assert(MotorSong_Build(&n, p, axes[a], 1, &low));
      check_balanced_window(&low, axes[a], 1, SONG_CAP / 2);
      assert(low.count <= w.count);
      assert(low.start_ms == w.start_ms && low.span_us == w.span_us);
    }
    assert(total_pos > 0);
  }

  SongWindow w;
  const SongNote valid = {0, 1200, 440000, 80};
  assert(MotorSong_Build(&valid, 0, 1, 1, &w));
  assert(!MotorSong_Build(&valid, 2, 1, 1, &w));
  assert(!MotorSong_Build(&valid, 0, 0, 1, &w));
  assert(!MotorSong_Build(&valid, 0, 3, 1, &w));
  assert(!MotorSong_Build(&valid, 0, 1, 0, &w));
  assert(!MotorSong_Build(&valid, 0, 1, 3, &w));
  assert(!MotorSong_Build(NULL, 0, 1, 1, &w));
  assert(!MotorSong_Build(&valid, 0, 1, 1, NULL));
  SongNote invalid = {0, 1200, 1000001, 1};
  assert(!MotorSong_Build(&invalid, 0, 1, 1, &w));
}

static void test_window_validation_and_pilot(void)
{
  SongWindow p;
  for (unsigned axis = 1; axis <= 4; axis <<= 1) {
    assert(MotorSong_Pilot(axis, &p));
    assert(p.count == SONG_PILOT_PULSES && p.span_us == 6500);
    check_balanced_window(&p, axis, 6, 6);
    assert(!MotorSong_Pilot(axis | 8U, &p));
  }
  assert(!MotorSong_Pilot(0, &p));
  assert(!MotorSong_Pilot(1, NULL));

  SongWindow good;
  SongNote n = {3, 1200, 1000000, 127};
  assert(MotorSong_Build(&n, 0, 2, 2, &good));
  SongWindow bad = good;
  bad.digest ^= 1U; assert(!MotorSong_Check(&bad, 2));
  bad = good; bad.at_us[0] = bad.span_us; assert(!MotorSong_Check(&bad, 2));
  bad = good; bad.mask[0] = 0; assert(!MotorSong_Check(&bad, 2));
  bad = good; bad.at_us[1] = bad.at_us[0] + SONG_MIN_GAP_US - 1U;
  assert(!MotorSong_Check(&bad, 2));
  bad = good; bad.count = 5; assert(!MotorSong_Check(&bad, 2));
  bad = good; bad.count = SONG_CAP + 1U; assert(!MotorSong_Check(&bad, 2));
  bad = good; bad.span_us = SONG_ACTIVE_US + 1U; assert(!MotorSong_Check(&bad, 2));
  bad = good; bad.span_us = 0; assert(!MotorSong_Check(&bad, 2));
  bad = good; bad.mask[0] = 1; assert(!MotorSong_Check(&bad, 2));
  assert(!MotorSong_Check(NULL, 2));
  assert(!MotorSong_Check(&good, 0));
  assert(!MotorSong_Check(&good, 3));

  /* A re-digested sequence with an extra negative edge must fail balance. */
  assert(MotorSong_Pilot(1, &p));
  bad = p;
  bad.count = 6;
  bad.mask[0] = 7U ^ 1U;
  bad.digest = 2166136261U;
  for (unsigned i = 0; i < bad.count; ++i)
    bad.digest = (bad.digest ^ ((unsigned)bad.at_us[i] * 8U + bad.mask[i])) * 16777619U;
  assert(!MotorSong_Check(&bad, 1));
}

static void test_response(void)
{
  const uint16_t center[3] = {2000, 2000, 2000};
  for (unsigned axis = 1; axis <= 4; axis <<= 1) {
    SongResponse r = {0};
    unsigned a = axis == 1 ? 0 : axis == 2 ? 1 : 2;
    for (unsigned i = 0; i < 3; ++i) {
      uint16_t plus[3] = {2000,2000,2000};
      plus[a] = 2030;
      assert(MotorSong_Measure(&r, axis, axis, center, plus));
      uint16_t minus[3] = {2000,2000,2000};
      minus[a] = 1970;
      assert(MotorSong_Measure(&r, axis, 7U ^ axis, center, minus));
    }
    assert(r.positive == 3 && r.negative == 3 && r.pairs == 3);
    assert(r.peak_delta == 30);
    assert(r.axis_sum[0] == 180 && r.axis_sum[1] == 180);
    assert(MotorSong_Response(&r));
  }
  SongResponse r = {0};
  assert(!MotorSong_Response(NULL));
  assert(!MotorSong_Response(&r));
  uint16_t plus[3] = {2030,2000,2000};
  uint16_t minus[3] = {1970,2000,2000};
  for (unsigned i = 0; i < 3; ++i) {
    assert(MotorSong_Measure(&r, 1, 1, center, plus));
    assert(MotorSong_Measure(&r, 1, 6, center, minus));
  }
  assert(MotorSong_Response(&r));

  r = (SongResponse){0};
  assert(!MotorSong_Measure(&r, 1, 6, center, plus)); /* unmatched polarity */
  assert(r.positive == 0 && r.negative == 1);
  assert(!MotorSong_Measure(&r, 0, 0, center, plus));
  assert(!MotorSong_Measure(&r, 1, 2, center, plus));
  assert(!MotorSong_Measure(NULL, 1, 1, center, plus));
  assert(!MotorSong_Measure(&r, 1, 1, NULL, plus));
  assert(!MotorSong_Measure(&r, 1, 1, center, NULL));
  for (unsigned k = 0; k < 3; ++k) {
    uint16_t bad_before[3] = {2000,2000,2000};
    uint16_t bad_after[3] = {2000,2000,2000};
    bad_before[k] = 0;
    assert(!MotorSong_Measure(&r, 1, 1, bad_before, bad_after));
    bad_before[k] = 4095;
    assert(!MotorSong_Measure(&r, 1, 1, bad_before, bad_after));
    bad_before[k] = 2000; bad_after[k] = 0;
    assert(!MotorSong_Measure(&r, 1, 1, bad_before, bad_after));
    bad_after[k] = 4095;
    assert(!MotorSong_Measure(&r, 1, 1, bad_before, bad_after));
  }
  r = (SongResponse){.positive = SONG_CAP - 1U};
  assert(!MotorSong_Measure(&r, 1, 1, center, plus));

  /* Response requires three balanced pairs and axis-dominant deltas. */
  r = (SongResponse){.positive=3,.negative=3,.axis_sum={35,36},.side_sum={0,0}};
  assert(!MotorSong_Response(&r));
  r.axis_sum[0] = r.axis_sum[1] = 36;
  r.side_sum[0] = 9; assert(!MotorSong_Response(&r));
  r.side_sum[0] = -9; assert(!MotorSong_Response(&r));
  r.side_sum[0] = 0; r.positive = 4; assert(!MotorSong_Response(&r));
  r.positive = 3; r.negative = 2; assert(!MotorSong_Response(&r));
}

int main(void)
{
  test_score();
  test_build_and_phase();
  test_window_validation_and_pilot();
  test_response();
  puts("PASS: motor song score, timing, pulse balance, window integrity, and current response");
  return 0;
}
