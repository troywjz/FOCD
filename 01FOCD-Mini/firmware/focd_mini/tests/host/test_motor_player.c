#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "motor_player.h"

/* Artificial time and external plant only. Production state transitions,
 * CRC, timing, order checks and signed feedback are linked unmodified. */
static uint32_t now, millis, powered, previewed;
static unsigned injection;

static bool run_window(const SongWindow *w, unsigned axis, bool power, PlayerResult *out)
{
  assert(MotorSong_Check(w, axis));
  if (power) ++powered;
  else ++previewed;
  millis = (w->at_us[w->count-1] + 999U)/1000U + 5U;
  out->duration_us = w->at_us[w->count-1] + 48;
  out->status = 2;
  out->pulses = w->count;
  out->bus_raw = 735;
  out->peak = 18;
  if (injection == 1) { out->status = 7; return false; }
  if (injection == 2) player_input.cancel = PLAYER_CANCEL;
  if (injection == 3) --out->pulses;
  if (power)
  {
    const uint16_t pre[] = {2073,2071,2074};
    for (unsigned j = 0; j < w->count; ++j)
    {
      uint16_t post[3];
      for (unsigned k = 0; k < 3; ++k)
      {
        int diff = ((1U << k) == axis ? 12 : -6) * (w->mask[j] == axis ? 1 : -1);
        post[k] = pre[k] + (injection == 4 ? -diff : diff);
      }
      assert(MotorSong_Measure(&out->response, axis, w->mask[j], pre, post));
    }
  }
  return true;
}

static void reset(void)
{
  player_report = (PlayerReport){.magic = PLAYER_MAGIC, .abi = PLAYER_ABI};
  player_input = (PlayerInput){.session = 41, .axis = 1, .level = 1};
  MotorSong s = {.magic = SONG_MAGIC, .count = 3, .end_tick = 9000,
     .notes = {{0,2400,523251,127},{3200,2400,783991,80},{5600,3400,659255,35}}};
  s.crc = MotorSong_Crc(&s);
  player_input.song = s;
  now = UINT32_MAX - 37;
  powered = previewed = injection = millis = 0;
}

static void poll(void)
{
  millis = 0;
  MotorPlayer_Poll(now, true, run_window);
  now += millis;
}

static void execute(uint32_t cmd, unsigned stage)
{
  player_input.command = cmd;
  poll();
  for (unsigned i = 0; i < 31000; ++i)
  {
    ++player_input.heartbeat;
    for (unsigned j = 0; j < 3; ++j)
    {
      poll();
      if (player_report.state == stage) return;
      assert(player_report.state != PLAYER_FAULT);
    }
    ++now;
  }
  assert(0 && "command timed out");
}

static void success(void)
{
  for (unsigned axis = 1; axis <= 4; axis *= 2) for (unsigned level = 1; level <= 2; ++level)
  {
    reset();
    player_input.axis = axis;
    player_input.level = level;
    for (unsigned i = 0; i < 1000; ++i) poll();
    assert(player_report.state == PLAYER_IDLE && !powered && !previewed);
    execute(PLAYER_PREVIEW, PLAYER_READY);
    assert(!powered && previewed == 10 && player_report.note == 3);
    /* Changing the upload after preview must never change the played notes. */
    player_input.song.notes[0].freq_mhz = 0;
    execute(PLAYER_PROBE, PLAYER_QUALIFIED);
    assert(powered == 1 && player_report.pulses == SONG_PILOT_PULSES);
    execute(PLAYER_PLAY, PLAYER_DONE);
    assert(powered == 11 && player_report.digest == player_report.preview_digest);
    assert(player_report.positive == player_report.negative && player_report.elapsed_ms >= 450);
    assert(player_report.elapsed_ms < 455 && player_report.pulses == player_report.preview_pulses);
    player_input.command = PLAYER_PLAY;
    poll();
    assert(player_report.state == PLAYER_DONE && powered == 11);
  }
}

static void failures(void)
{
  reset();
  execute(PLAYER_PLAY, PLAYER_FAULT);
  assert(!powered);
  reset(); player_input.song.crc ^= 1;
  execute(PLAYER_PREVIEW, PLAYER_FAULT);
  assert(player_report.fault == PLAYER_SCORE && !powered && !previewed);
  reset(); execute(PLAYER_PREVIEW, PLAYER_READY);
  execute(PLAYER_PLAY, PLAYER_FAULT);
  assert(!powered);
  reset(); execute(PLAYER_PREVIEW, PLAYER_READY);
  ++player_input.session;
  execute(PLAYER_PROBE, PLAYER_FAULT);
  assert(!powered);
  reset(); execute(PLAYER_PREVIEW, PLAYER_READY);
  now = player_report.stage_ms + SONG_ARM_MS;
  execute(PLAYER_PROBE, PLAYER_FAULT);
  assert(player_report.fault == PLAYER_EXPIRED && !powered);
  reset(); player_input.command = PLAYER_PREVIEW; poll(); poll();
  now += 4; poll();
  assert(player_report.fault == PLAYER_LATE && !previewed);
  reset(); player_input.command = PLAYER_PREVIEW; poll();
  now += SONG_LEASE_MS;
  ++player_input.heartbeat; poll();
  assert(player_report.fault == PLAYER_LEASE);
  reset(); MotorPlayer_Poll(now, false, run_window);
  assert(player_report.fault == PLAYER_GATE && !powered);
  for (unsigned i = 1; i <= 4; ++i)
  {
    reset(); execute(PLAYER_PREVIEW, PLAYER_READY);
    injection = i;
    execute(PLAYER_PROBE, PLAYER_FAULT);
    assert(powered == 1);
    assert(player_report.fault == (i == 2 ? PLAYER_STOPPED :
                                  i == 4 ? PLAYER_FEEDBACK : PLAYER_BOARD));
    player_input.command = PLAYER_PLAY;
    poll();
    assert(player_report.state == PLAYER_FAULT && powered == 1);
  }
  reset(); execute(PLAYER_PREVIEW, PLAYER_READY); execute(PLAYER_PROBE, PLAYER_QUALIFIED);
  player_input.command = PLAYER_PLAY; poll(); poll(); poll();
  assert(powered == 2);
  now += SONG_LEASE_MS; poll();
  assert(player_report.fault == PLAYER_LEASE && powered == 2);
}

int main(void)
{
  success();
  failures();
  puts("PASS: all axes/levels, frozen playback, wrap, expiration, host loss, trip and abort");
}
