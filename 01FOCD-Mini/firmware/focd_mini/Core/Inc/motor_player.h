#ifndef MOTOR_PLAYER_H
#define MOTOR_PLAYER_H

#include "motor_song.h"

/* Lab ABI v1. Only a position-independent RAM input is writable by the
 * host. Snapshot symbols must come from the exact ELF flashed on the MCU. */
enum {
  PLAYER_MAGIC = 0x31594C50U, PLAYER_ABI = 1,
  PLAYER_PREVIEW = 0x50525631U, PLAYER_PROBE = 0x50524231U,
  PLAYER_PLAY = 0x504C5931U, PLAYER_CANCEL = 0x43414E31U
};
typedef enum {
  PLAYER_IDLE, PLAYER_PREVIEWING, PLAYER_READY, PLAYER_PROBING, PLAYER_QUALIFIED,
  PLAYER_PLAYING, PLAYER_DONE, PLAYER_FAULT
} PlayerState;
typedef enum {
  PLAYER_OK, PLAYER_ORDER, PLAYER_SCORE, PLAYER_EXPIRED, PLAYER_STOPPED, PLAYER_LEASE,
  PLAYER_LATE, PLAYER_PLAN, PLAYER_BOARD, PLAYER_FEEDBACK, PLAYER_DIGEST, PLAYER_GATE
} PlayerFault;

typedef struct {
  uint32_t command, session, axis, level, heartbeat, cancel;
  MotorSong song;
} PlayerInput;

typedef struct {
  uint32_t magic, abi, state, fault, session, axis, level, score_crc;
  uint32_t note_count, end_tick, started_ms, elapsed_ms, stage_ms, note, part, windows;
  uint32_t pulses, positive, negative, peak_adc, max_late_us, bus_raw, hw_status, failed_cell;
  uint32_t digest, preview_digest, preview_windows, preview_pulses;
  uint32_t last_mask, last_window_us, min_bus_raw, max_bus_raw;
} PlayerReport;

/* Compact readback of a single hardware window, also used by host tests. */
typedef struct {
  uint32_t status, pulses, peak, max_late_us, bus_raw, last_mask, duration_us;
  SongResponse response;
} PlayerResult;
typedef bool (*PlayerRun)(const SongWindow *w, unsigned axis, bool power, PlayerResult *out);

extern volatile PlayerInput player_input;
extern volatile PlayerReport player_report;
extern volatile PlayerResult player_last;
void MotorPlayer_Poll(uint32_t now, bool allowed, PlayerRun run);
bool MotorPlayer_Cancelled(void);
#endif
