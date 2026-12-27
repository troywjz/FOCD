#ifndef ENCODER_AUDIT_H
#define ENCODER_AUDIT_H

#include <stdbool.h>
#include <stdint.h>

enum {
  ENCODER_AUDIT_MAGIC = 0x454E4331U,
  ENCODER_AUDIT_PERIOD_MS = 5U,
  ENCODER_AUDIT_DURATION_MS = 8000U,
  ENCODER_AUDIT_COUNTS_PER_TURN = 16384U,
  ENCODER_AUDIT_JUMP_LIMIT = 2048U
};

typedef enum {
  ENCODER_AUDIT_IDLE = 0,
  ENCODER_AUDIT_COLLECTING = 1,
  ENCODER_AUDIT_PASS = 2,
  ENCODER_AUDIT_BAD_DATA = 3,
  ENCODER_AUDIT_ABORTED = 4
} EncoderAuditState;

/* Read-only MT6701 hand-turn survey. All counters are uint32_t; the decoded
 * signed unwrapped displacement is the only signed field. */
typedef struct {
  uint32_t request;
  uint32_t state;
  uint32_t elapsed_ms;
  uint32_t samples;
  uint32_t valid_frames;
  uint32_t crc_errors;
  uint32_t zero_frames;
  uint32_t weak_field;
  uint32_t strong_field;
  uint32_t lost_track;
  uint32_t communication_errors;
  uint32_t angle_min;
  uint32_t angle_max;
  uint32_t angle_coverage;
  uint32_t max_step;
  uint32_t jumps;
  uint32_t complete_turn;
  uint32_t stationary;
  int32_t displacement;
  uint32_t coverage_mask;
  uint32_t max_backtrack;
} EncoderAuditReport;

extern volatile EncoderAuditReport encoder_audit;

void EncoderAudit_Poll(void);
bool EncoderAudit_Busy(void);

#endif
