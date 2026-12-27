#include "encoder_audit.h"

#include "bench_safety.h"
#include "current_sync.h"
#include "main.h"
#include "mini_spi.h"
#include "motor_player.h"

volatile EncoderAuditReport encoder_audit;

static uint32_t start_ms;
static uint32_t next_sample_ms;
static uint32_t previous_angle;
static int32_t current_unwrapped;
static int32_t min_unwrapped;
static int32_t max_unwrapped;
static uint32_t last_request;
static uint32_t reverse_excursion, forward_excursion;
_Static_assert(sizeof(EncoderAuditReport)==84, "encoder audit ABI");

static bool safe_to_run(uint32_t now)
{
  return sync_report.state == SYNC_WAIT && sync_report.request == 0U &&
         player_input.command == 0U && player_report.state == PLAYER_IDLE &&
         BenchSafety_DiagnosticsAllowed(now) &&
         (GPIOA->IDR & DRV_OFF_Pin) != 0U && (GPIOA->ODR & DRV_OFF_Pin) != 0U;
}

static int32_t signed_delta(uint32_t from, uint32_t to)
{
  int32_t d = (int32_t)to - (int32_t)from;
  const int32_t half = (int32_t)(ENCODER_AUDIT_COUNTS_PER_TURN / 2U);
  if (d > half) d -= (int32_t)ENCODER_AUDIT_COUNTS_PER_TURN;
  else if (d < -half) d += (int32_t)ENCODER_AUDIT_COUNTS_PER_TURN;
  return d;
}

static void finish(uint32_t state)
{
  encoder_audit.elapsed_ms = HAL_GetTick() - start_ms;
  encoder_audit.complete_turn = state == ENCODER_AUDIT_PASS;
  encoder_audit.stationary = encoder_audit.valid_frames >= 2 && encoder_audit.angle_coverage <= 32;
  encoder_audit.state = state;
}

static void update_coverage(void)
{
  if (max_unwrapped >= min_unwrapped)
    encoder_audit.angle_coverage = (uint32_t)(max_unwrapped - min_unwrapped);
}

static void sample_encoder(void)
{
  Mt6701Sample sample;
  MiniSpiResult rc = MiniSpi_ReadEncoder(&sample);
  ++encoder_audit.samples;
  if (rc == MINI_SPI_CRC) { ++encoder_audit.crc_errors; return; }
  if (rc == MINI_SPI_AMBIGUOUS) { ++encoder_audit.zero_frames; return; }
  if (rc == MINI_SPI_MAGNET)
  {
    if (sample.mg & 0x08U) ++encoder_audit.lost_track;
    /* MT6701 Rev 1.8 p.26: Mg[1:0] 01 strong, 10 weak, 11 reserved. */
    if ((sample.mg & 0x03U) == 2U) ++encoder_audit.weak_field;
    else if ((sample.mg & 0x03U) == 1U) ++encoder_audit.strong_field;
    else if ((sample.mg & 0x03U) == 3U) ++encoder_audit.communication_errors;
    return;
  }
  if (rc != MINI_SPI_OK || sample.angle >= ENCODER_AUDIT_COUNTS_PER_TURN)
  { ++encoder_audit.communication_errors; return; }
  if (sample.mg & 0x08U) { ++encoder_audit.lost_track; return; }

  encoder_audit.coverage_mask |= 1U << (sample.angle / 512U);
  ++encoder_audit.valid_frames;
  if (encoder_audit.valid_frames == 1U)
  {
    previous_angle = sample.angle;
    current_unwrapped = min_unwrapped = max_unwrapped = (int32_t)sample.angle;
    encoder_audit.angle_min = sample.angle;
    encoder_audit.angle_max = sample.angle;
    return;
  }

  {
    int32_t delta = signed_delta(previous_angle, sample.angle);
    uint32_t magnitude = (uint32_t)(delta < 0 ? -delta : delta);
    previous_angle = sample.angle;
    if (magnitude > encoder_audit.max_step) encoder_audit.max_step = magnitude;
    if (magnitude > ENCODER_AUDIT_JUMP_LIMIT) ++encoder_audit.jumps;
    encoder_audit.displacement += delta;
    current_unwrapped += delta;
    if (current_unwrapped > max_unwrapped) max_unwrapped = current_unwrapped;
    if (current_unwrapped < min_unwrapped) min_unwrapped = current_unwrapped;
    uint32_t back = (uint32_t)(max_unwrapped-current_unwrapped);
    uint32_t forward = (uint32_t)(current_unwrapped-min_unwrapped);
    if (back > reverse_excursion) reverse_excursion = back;
    if (forward > forward_excursion) forward_excursion = forward;
    encoder_audit.max_backtrack = encoder_audit.displacement >= 0 ?
                                  reverse_excursion : forward_excursion;
    if (sample.angle < encoder_audit.angle_min) encoder_audit.angle_min = sample.angle;
    if (sample.angle > encoder_audit.angle_max) encoder_audit.angle_max = sample.angle;
    update_coverage();
  }
}

bool EncoderAudit_Busy(void)
{
  return encoder_audit.state == ENCODER_AUDIT_COLLECTING;
}

void EncoderAudit_Poll(void)
{
  uint32_t now = HAL_GetTick();
  if (!EncoderAudit_Busy())
  {
    /* Requiring a clear between requests prevents a stale magic value from
     * restarting a completed or aborted survey. */
    if (encoder_audit.request != ENCODER_AUDIT_MAGIC)
    {
      last_request = 0U;
      return;
    }
    if (last_request == ENCODER_AUDIT_MAGIC) return;
    last_request = ENCODER_AUDIT_MAGIC;
    if (!safe_to_run(now))
    {
      encoder_audit.state = ENCODER_AUDIT_ABORTED;
      return;
    }
    encoder_audit.state = ENCODER_AUDIT_COLLECTING;
    encoder_audit.elapsed_ms = 0U;
    encoder_audit.samples = 0U;
    encoder_audit.valid_frames = 0U;
    encoder_audit.crc_errors = 0U;
    encoder_audit.zero_frames = 0U;
    encoder_audit.weak_field = 0U;
    encoder_audit.strong_field = 0U;
    encoder_audit.lost_track = 0U;
    encoder_audit.communication_errors = 0U;
    encoder_audit.angle_min = 0U;
    encoder_audit.angle_max = 0U;
    encoder_audit.angle_coverage = 0U;
    encoder_audit.max_step = 0U;
    encoder_audit.jumps = 0U;
    encoder_audit.complete_turn = 0U;
    encoder_audit.stationary = 0U;
    encoder_audit.displacement = 0;
    encoder_audit.coverage_mask = 0;
    encoder_audit.max_backtrack = 0;
    reverse_excursion = forward_excursion = current_unwrapped = min_unwrapped = max_unwrapped = 0;
    start_ms = now;
    next_sample_ms = now;
  }

  if (!safe_to_run(now)) { finish(ENCODER_AUDIT_ABORTED); return; }
  if (encoder_audit.request != ENCODER_AUDIT_MAGIC)
  {
    finish(ENCODER_AUDIT_ABORTED);
    last_request = 0U;
    return;
  }
  if ((uint32_t)(now - start_ms) >= ENCODER_AUDIT_DURATION_MS)
  {
    const bool bad = encoder_audit.crc_errors || encoder_audit.zero_frames ||
                     encoder_audit.weak_field || encoder_audit.strong_field ||
                     encoder_audit.lost_track || encoder_audit.communication_errors ||
                     encoder_audit.jumps;
    const bool turned = encoder_audit.displacement >= (int32_t)ENCODER_AUDIT_COUNTS_PER_TURN ||
                        encoder_audit.displacement <= -(int32_t)ENCODER_AUDIT_COUNTS_PER_TURN;
    finish(!bad && turned && encoder_audit.coverage_mask == UINT32_MAX &&
           encoder_audit.valid_frames == encoder_audit.samples &&
           encoder_audit.samples >= 1584U && encoder_audit.max_backtrack <= 256U ?
           ENCODER_AUDIT_PASS : ENCODER_AUDIT_BAD_DATA);
    return;
  }
  if ((int32_t)(now - next_sample_ms) >= 0)
  {
    next_sample_ms = now + ENCODER_AUDIT_PERIOD_MS;
    sample_encoder();
  }
}
