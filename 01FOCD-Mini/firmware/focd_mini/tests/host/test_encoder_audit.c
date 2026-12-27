/* Host-only policy fixture: simulated clock, GPIO and MT6701 samples. */
#undef NDEBUG
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "bench_safety.h"
#include "current_sync.h"
#include "motor_player.h"
static GPIO_TypeDef gpio_a;
#undef GPIOA
#define GPIOA (&gpio_a)

#include "../../Core/Inc/encoder_audit.h"

static uint32_t clock_ms;
static bool safe = true;
static uint32_t sensor_step;
static uint32_t scenario;
volatile SyncReport sync_report;
volatile PlayerInput player_input;
volatile PlayerReport player_report;

uint32_t HAL_GetTick(void) { return clock_ms; }
bool BenchSafety_DiagnosticsAllowed(uint32_t now_ms)
{
  (void)now_ms;
  return safe;
}
MiniSpiResult MiniSpi_ReadEncoder(Mt6701Sample *out)
{
  *out = (Mt6701Sample){0};
  ++sensor_step;
  if (scenario == 1U) return MINI_SPI_CRC;
  if (scenario == 2U) return MINI_SPI_AMBIGUOUS;
  if (scenario == 3U) { out->mg = 2U; return MINI_SPI_MAGNET; }
  if (scenario == 4U) { out->mg = 1U; return MINI_SPI_MAGNET; }
  if (scenario == 10U) { out->mg = 3U; return MINI_SPI_MAGNET; }
  if (scenario == 11U) { out->angle = (uint16_t)(sensor_step*4U); return MINI_SPI_OK; }
  if (scenario == 12U)
  {
    unsigned n = sensor_step;
    out->angle = (uint16_t)((n <= 1200 ? n*20U : 24000U - (n-1200)*10U) & 16383U);
    return MINI_SPI_OK;
  }
  if (scenario == 5U) return MINI_SPI_TIMEOUT;
  if (scenario == 6U) { out->mg = 8U; out->angle = (uint16_t)((sensor_step * 11U) & 16383U); return MINI_SPI_OK; }
  if (scenario == 7U) { out->angle = 1000U; return MINI_SPI_OK; }
  if (scenario == 8U) { out->angle = (uint16_t)((-(int32_t)(sensor_step * 11U)) & 16383); return MINI_SPI_OK; }
  if (scenario == 9U)
  {
    uint32_t angle = sensor_step * 11U;
    if (sensor_step >= 100U) angle += 2500U;
    out->angle = (uint16_t)(angle & 16383U);
    return MINI_SPI_OK;
  }
  out->angle = (uint16_t)((sensor_step * 11U) & 16383U);
  return MINI_SPI_OK;
}

#include "../../Core/Src/encoder_audit.c"

static void reset(uint32_t mode)
{
  encoder_audit = (EncoderAuditReport){0};
  sync_report = (SyncReport){0};
  player_input = (PlayerInput){0};
  player_report = (PlayerReport){0};
  gpio_a.IDR = gpio_a.ODR = DRV_OFF_Pin;
  clock_ms = sensor_step = 0U;
  scenario = mode;
  safe = true;
  EncoderAudit_Poll(); /* explicit request clear re-arms the one-shot latch */
  encoder_audit.request = ENCODER_AUDIT_MAGIC;
}

static void run_to_end(void)
{
  for (clock_ms = 0; clock_ms <= ENCODER_AUDIT_DURATION_MS; ++clock_ms)
    EncoderAudit_Poll();
}

int main(void)
{
  reset(0U);
  assert(!EncoderAudit_Busy());
  EncoderAudit_Poll();
  assert(EncoderAudit_Busy());
  run_to_end();
  assert(encoder_audit.state == ENCODER_AUDIT_PASS);
  assert(encoder_audit.complete_turn == 1U && encoder_audit.stationary == 0U);
  assert(encoder_audit.samples == 1600U && encoder_audit.valid_frames == 1600U);
  EncoderAudit_Poll();
  assert(encoder_audit.state == ENCODER_AUDIT_PASS); /* no duplicate start */

  reset(7U);
  run_to_end();
  assert(encoder_audit.state == ENCODER_AUDIT_BAD_DATA);
  assert(encoder_audit.stationary == 1U && encoder_audit.complete_turn == 0U);

  reset(8U);
  run_to_end();
  assert(encoder_audit.state == ENCODER_AUDIT_PASS); /* reverse rotation and wrap */
  assert(encoder_audit.displacement < 0 && encoder_audit.complete_turn == 1U);

  reset(9U);
  run_to_end();
  assert(encoder_audit.state == ENCODER_AUDIT_BAD_DATA && encoder_audit.jumps != 0U);
  reset(10U); run_to_end();
  assert(encoder_audit.state == ENCODER_AUDIT_BAD_DATA && encoder_audit.communication_errors);
  reset(11U); run_to_end();
  assert(encoder_audit.state == ENCODER_AUDIT_BAD_DATA && !encoder_audit.stationary);
  reset(12U); run_to_end();
  assert(encoder_audit.state == ENCODER_AUDIT_BAD_DATA && encoder_audit.max_backtrack == 4000U);
  reset(0U);
  for (clock_ms = 0; clock_ms <= ENCODER_AUDIT_DURATION_MS; clock_ms += 10)
    EncoderAudit_Poll();
  assert(encoder_audit.state == ENCODER_AUDIT_BAD_DATA);

  for (uint32_t mode = 1U; mode <= 6U; ++mode)
  {
    reset(mode);
    run_to_end();
    assert(encoder_audit.state == ENCODER_AUDIT_BAD_DATA);
    if (mode == 1U) assert(encoder_audit.crc_errors != 0U);
    if (mode == 2U) assert(encoder_audit.zero_frames != 0U);
    if (mode == 3U) assert(encoder_audit.weak_field != 0U);
    if (mode == 4U) assert(encoder_audit.strong_field != 0U);
    if (mode == 5U) assert(encoder_audit.communication_errors != 0U);
    if (mode == 6U) assert(encoder_audit.lost_track != 0U);
  }

  reset(0U);
  sync_report.state = 1U;
  EncoderAudit_Poll();
  assert(encoder_audit.state == ENCODER_AUDIT_ABORTED);
  encoder_audit.request = 0U;
  EncoderAudit_Poll();
  encoder_audit.request = ENCODER_AUDIT_MAGIC;
  sync_report.state = SYNC_WAIT;
  EncoderAudit_Poll();
  assert(EncoderAudit_Busy());
  safe = false;
  EncoderAudit_Poll();
  assert(encoder_audit.state == ENCODER_AUDIT_ABORTED);

  printf("encoder audit host checks passed; report size=%u bytes\n",
         (unsigned)sizeof(EncoderAuditReport));
  return 0;
}
