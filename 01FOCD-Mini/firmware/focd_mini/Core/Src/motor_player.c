#include "motor_player.h"

_Static_assert(sizeof(PlayerInput) == 2088 && sizeof(PlayerReport) == 128, "host ABI");
volatile PlayerInput player_input;
volatile PlayerReport player_report = {.magic = PLAYER_MAGIC, .abi = PLAYER_ABI};
volatile PlayerResult player_last;

/* The upload buffer is never the playing buffer. Only copy while disarmed. */
static MotorSong frozen;
static SongWindow window;
static uint32_t seen_heartbeat, lease_ms;
static bool planned;

bool MotorPlayer_Cancelled(void)
{
  return player_input.cancel != 0U;
}

static void trip(PlayerFault reason)
{
  planned = false;
  player_report.fault = reason;
  player_report.state = PLAYER_FAULT;
}

static void begin(PlayerState state, uint32_t now)
{
  volatile PlayerReport *p = &player_report;
  p->note = p->part = p->windows = p->elapsed_ms = 0;
  p->pulses = p->positive = p->negative = p->peak_adc = p->max_late_us = 0;
  p->bus_raw = p->max_bus_raw = p->last_mask = p->last_window_us = 0;
  p->hw_status = p->failed_cell = 0;
  p->min_bus_raw = 4095;
  p->digest = 2166136261U;
  p->started_ms = now;
  seen_heartbeat = player_input.heartbeat;
  lease_ms = now;
  planned = false;
  p->state = state;
}

static void accept(uint32_t command, uint32_t now)
{
  volatile PlayerReport *p = &player_report;
  player_input.command = 0;
  if (p->state == PLAYER_IDLE && command == PLAYER_PREVIEW)
  {
    frozen = player_input.song;
    p->axis = player_input.axis;
    p->level = player_input.level;
    p->session = player_input.session;
    if (!p->session || (p->axis != 1 && p->axis != 2 && p->axis != 4) ||
        (p->level != 1 && p->level != 2) || !MotorSong_Valid(&frozen))
    { trip(PLAYER_SCORE); return; }
    p->score_crc = frozen.crc;
    p->note_count = frozen.count;
    p->end_tick = frozen.end_tick;
    begin(PLAYER_PREVIEWING, now);
    return;
  }
  if (!p->session || p->session != player_input.session || p->axis != player_input.axis ||
      p->level != player_input.level || player_input.song.crc != p->score_crc ||
      !MotorSong_Valid(&frozen))
  { trip(PLAYER_ORDER); return; }
  if (now - p->stage_ms >= SONG_ARM_MS) { trip(PLAYER_EXPIRED); return; }
  if (p->state == PLAYER_READY && command == PLAYER_PROBE) begin(PLAYER_PROBING, now);
  else if (p->state == PLAYER_QUALIFIED && command == PLAYER_PLAY) begin(PLAYER_PLAYING, now);
  else trip(PLAYER_ORDER);
}

static void finish(uint32_t now)
{
  volatile PlayerReport *p = &player_report;
  p->stage_ms = now;
  if (p->positive != p->negative || !p->pulses) { trip(PLAYER_DIGEST); return; }
  if (p->state == PLAYER_PROBING) p->state = PLAYER_QUALIFIED;
  else if (p->state == PLAYER_PREVIEWING)
  {
    p->preview_digest = p->digest;
    p->preview_windows = p->windows;
    p->preview_pulses = p->pulses;
    p->state = PLAYER_READY;
  }
  else if (p->digest != p->preview_digest || p->windows != p->preview_windows ||
           p->pulses != p->preview_pulses) trip(PLAYER_DIGEST);
  else p->state = PLAYER_DONE;
}

void MotorPlayer_Poll(uint32_t now, bool allowed, PlayerRun run)
{
  volatile PlayerReport *p = &player_report;
  if (p->state == PLAYER_FAULT || p->state == PLAYER_DONE) return;
  if (MotorPlayer_Cancelled()) { trip(PLAYER_STOPPED); return; }
  if (!allowed || !run) { trip(PLAYER_GATE); return; }
  if (player_input.command) { accept(player_input.command, now); return; }
  if (p->state == PLAYER_IDLE) return;
  if (p->state == PLAYER_READY || p->state == PLAYER_QUALIFIED)
  {
    if (now - p->stage_ms >= SONG_ARM_MS) trip(PLAYER_EXPIRED);
    return;
  }
  bool pilot = p->state == PLAYER_PROBING;
  if (!pilot && p->state != PLAYER_PREVIEWING && p->state != PLAYER_PLAYING)
  { trip(PLAYER_ORDER); return; }
  if (now - lease_ms >= SONG_LEASE_MS) { trip(PLAYER_LEASE); return; }
  if (player_input.heartbeat != seen_heartbeat)
  { seen_heartbeat = player_input.heartbeat; lease_ms = now; }
  if (p->session != player_input.session || p->axis != player_input.axis ||
      p->level != player_input.level || p->note_count != frozen.count ||
      frozen.count > SONG_CAPACITY || p->end_tick != frozen.end_tick ||
      p->score_crc != frozen.crc) { trip(PLAYER_ORDER); return; }
  p->elapsed_ms = now - p->started_ms;
  if (pilot ? p->windows != 0 : p->note >= frozen.count)
  {
    if (pilot || p->elapsed_ms >= (p->end_tick + 19U)/20U) finish(now);
    return;
  }
  if (!planned)
  {
    planned = pilot ? MotorSong_Pilot(p->axis, &window) :
              MotorSong_Build(&frozen.notes[p->note], p->part, p->axis, p->level, &window);
    if (!planned) trip(PLAYER_PLAN);
    return;
  }
  if (p->elapsed_ms < window.start_ms) return;
  if (p->elapsed_ms - window.start_ms > 2U) { trip(PLAYER_LATE); return; }
  if (!MotorSong_Check(&window, p->axis)) { trip(PLAYER_PLAN); return; }
  bool power = p->state != PLAYER_PREVIEWING;
  PlayerResult result = {0};
  bool done = run(&window, p->axis, power, &result); /* Always returns inhibited. */
  planned = false;
  player_last = result;
  p->hw_status = result.status;
  p->last_mask = result.last_mask;
  p->last_window_us = result.duration_us;
  p->bus_raw = result.bus_raw;
  if (result.bus_raw < p->min_bus_raw) p->min_bus_raw = result.bus_raw;
  if (result.bus_raw > p->max_bus_raw) p->max_bus_raw = result.bus_raw;
  if (result.peak > p->peak_adc) p->peak_adc = result.peak;
  if (result.max_late_us > p->max_late_us) p->max_late_us = result.max_late_us;
  p->failed_cell = result.pulses;
  if (MotorPlayer_Cancelled()) { trip(PLAYER_STOPPED); return; }
  if (!done || result.pulses != window.count) { trip(PLAYER_BOARD); return; }
  if (power && (!MotorSong_Response(&result.response) ||
                result.response.pairs * 2 != window.count))
  { trip(PLAYER_FEEDBACK); return; }
  p->failed_cell = 0;
  p->pulses += result.pulses;
  p->positive += result.pulses/2;
  p->negative += result.pulses/2;
  p->digest = (p->digest ^ window.digest ^ window.start_ms) * 16777619U;
  ++p->windows;
  if (!pilot && ++p->part >= MotorSong_Parts(&frozen.notes[p->note]))
  { p->part = 0; ++p->note; }
}
