#ifndef MOTOR_SONG_H
#define MOTOR_SONG_H

#include <stdbool.h>
#include <stdint.h>

/* All time values in the wire score use the existing 20 kHz event clock.
 * An audio period is a balanced pair of short stator pulses, not a rotation. */
enum {
  SONG_MAGIC = 0x3143534DU, SONG_CAPACITY = 128, SONG_LIMIT = 600000,
  SONG_TICK_US = 50, SONG_MIN_TICKS = 1200, SONG_MAX_TICKS = 20000,
  SONG_MIN_MHZ = 250000, SONG_MAX_MHZ = 1000000,
  SONG_SLOT_US = 48000, SONG_GAP_US = 8000, SONG_ACTIVE_US = 40000,
  SONG_CAP = 160, SONG_MIN_GAP_US = 200, SONG_HIGH_TICKS = 180,
  SONG_PILOT_PULSES = 12, SONG_LEASE_MS = 750, SONG_ARM_MS = 60000,
  SONG_ADC_READS = 3, SONG_PRE_BUDGET_US = 55
};

typedef struct { uint32_t start_tick, ticks, freq_mhz, velocity; } SongNote;
typedef struct {
  uint32_t magic, count, end_tick, crc;
  SongNote notes[SONG_CAPACITY];
} MotorSong;

typedef struct {
  uint32_t start_ms, span_us, count, digest;
  uint16_t at_us[SONG_CAP];
  uint8_t mask[SONG_CAP];
} SongWindow;

typedef struct {
  uint32_t positive, negative, peak_delta, pre_peak, pairs;
  int32_t axis_sum[2], side_sum[2];
} SongResponse;

uint32_t MotorSong_Crc(const MotorSong *song);
bool MotorSong_Valid(const MotorSong *song);
unsigned MotorSong_Parts(const SongNote *note);
bool MotorSong_Build(const SongNote *note, unsigned part, unsigned axis, unsigned level,
                     SongWindow *w);
bool MotorSong_Pilot(unsigned axis, SongWindow *w);
bool MotorSong_Check(const SongWindow *w, unsigned axis);
/* Check the signed increments against the immediately preceding readings.
 * Raw ADC cutoffs and the sum-of-phases check remain independent. */
bool MotorSong_Measure(SongResponse *r, unsigned axis, unsigned mask,
                       const uint16_t before[3], const uint16_t after[3]);
bool MotorSong_Response(const SongResponse *r);

#endif
