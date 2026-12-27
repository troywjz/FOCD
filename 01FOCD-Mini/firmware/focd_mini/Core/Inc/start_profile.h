#ifndef START_PROFILE_H
#define START_PROFILE_H

#include <stdbool.h>
#include <stdint.h>

/* Offline-only electrical position profile. phase_cmd is a commanded angle
 * in MiniFoc units (uint16_t: one electrical turn = 65536), never feedback. */
typedef enum {
  START_PROFILE_IDLE = 0,
  START_PROFILE_ALIGN,
  START_PROFILE_RUN,
  START_PROFILE_EXIT,
  START_PROFILE_FAULT
} StartProfileState;

typedef enum {
  START_PROFILE_OK = 0,
  START_PROFILE_BAD_CONFIG,
  START_PROFILE_PRECONDITION,
  START_PROFILE_BAD_TIME,
  START_PROFILE_TRACKING,
  START_PROFILE_STOPPED
} StartProfileResult;

typedef struct {
  uint16_t align_ms;             /* Hold calibrated initial electrical phase */
  uint16_t exit_ms;              /* Final command hold before DONE */
  uint32_t travel_counts;        /* Command travel, electrical phase counts */
  uint32_t max_speed_counts_s;   /* Electrical phase counts per second */
  uint32_t accel_counts_s2;      /* Electrical phase counts per second^2 */
  uint16_t max_gap_ms;           /* Maximum accepted call interval */
  int8_t direction;              /* Signed command direction after calibration */
  uint16_t max_error;            /* Limit on circular tracking error, electrical counts */
} StartProfileConfig;

typedef struct {
  bool calibration_valid;
  bool feedback_valid;           /* Fresh, valid sensor feedback checked outside */
  bool direction_valid;
  bool fault_clear;              /* Existing error/fault latch is clear */
  bool initial_phase_known;      /* Calibrated alignment phase is explicitly known */
  uint16_t measured_phase;       /* Fresh calibrated electrical phase in the same frame */
} StartProfilePrerequisites;

typedef struct {
  StartProfileConfig cfg;
  StartProfileState state;
  StartProfileResult result;
  uint32_t last_ms;
  uint32_t state_since_ms;
  uint16_t initial_phase;
  uint32_t traveled_counts;
  uint32_t run_ms;
  bool initialized;
  bool started;
  bool done;
  bool fault_latched;
} StartProfile;

typedef struct {
  uint16_t phase_cmd;            /* Command only; one turn = 65536 */
  StartProfileState state;
  StartProfileResult result;
  bool valid;
  bool done;
} StartProfileOutput;

/* Pure arithmetic. No register, GPIO, driver, or hardware access. */
StartProfileResult StartProfile_Init(StartProfile *p, const StartProfileConfig *cfg);
StartProfileResult StartProfile_Start(StartProfile *p, uint32_t now_ms,
                                      uint16_t calibrated_phase,
                                      const StartProfilePrerequisites *ready);
StartProfileResult StartProfile_Step(StartProfile *p, uint32_t now_ms,
                                     const StartProfilePrerequisites *ready,
                                     StartProfileOutput *out);
/* Stop and all runtime faults latch until StartProfile_Init is called again. */
void StartProfile_Stop(StartProfile *p);

#endif
