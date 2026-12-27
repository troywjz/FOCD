#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include "bench_safety.h"
#include "music_check.h"

/* Exercise the production orchestration. Replace the timer, HAL clock and
 * SPI transport only; real CRC, motion, score, ADC and FOC checks remain. */
static TIM_TypeDef timer;
static bool enabled, owned, permitted;
static uint32_t ms, raw;
static MiniSpiResult io;
volatile SyncReport sync_report;
uint32_t SystemCoreClock = 72000000;
#undef TIM3
#undef __HAL_RCC_TIM3_IS_CLK_ENABLED
#undef __HAL_RCC_TIM3_CLK_ENABLE
#undef __HAL_RCC_TIM3_CLK_DISABLE
#define TIM3 (&timer)
#define __HAL_RCC_TIM3_IS_CLK_ENABLED() enabled
#define __HAL_RCC_TIM3_CLK_ENABLE() (enabled = true)
#define __HAL_RCC_TIM3_CLK_DISABLE() (enabled = false)
#include "../../Core/Src/music_check.c"

uint32_t HAL_GetTick(void) { return ms; }
void HAL_Delay(uint32_t duration) { ms += duration; }
bool BenchSafety_DiagnosticsAllowed(uint32_t now) { return permitted && ms == now; }
MiniSpiResult MiniSpi_StreamBegin(void)
{
  assert(!owned);
  owned = true;
  return MINI_SPI_OK;
}
MiniSpiResult MiniSpi_StreamRead(uint8_t rx[3])
{
  assert(owned);
  rx[0] = raw >> 16;
  rx[1] = raw >> 8;
  rx[2] = raw;
  return io;
}
MiniSpiResult MiniSpi_StreamEnd(void)
{
  assert(owned);
  owned = false;
  return io;
}

int main(void)
{
  raw = 0x92d6a4; /* CRC-valid weak field + loss of track, recorded on board */
  MusicCheck_Poll();
  assert(!enabled && !owned);
  permitted = true;
  MusicCheck_Poll();
  assert(enabled && !owned && music_report.sensor.weak == 16 && music_report.sensor.lost == 16);
  for (unsigned t = 1; t <= 18401; ++t)
  {
    ms = start_ms + t / 20;
    timer.SR = TIM_SR_UIF;
    MusicCheck_Poll();
  }
  assert(music_report.stage == M_DONE && !enabled && music_report.model.frames == 18400);
  assert(!MusicCheck_Qualify() && music_report.live_state == PLAY_ENCODER);
  assert(!owned && !music_report.live_frames);
  /* Each scenario is a separate test fixture, never an on-device retry. */
  const uint16_t adc[3] = {2073,2071,2074};
  for (unsigned fault = 0; fault < 7; ++fault)
  {
    raw = 0x48d012;
    io = MINI_SPI_OK;
    music_report = (MusicReport){.stage = M_DONE};
    live_window = (SyncReport){.vdda_mv = 3250, .vbat_raw = 737};
    for (unsigned k = 0; k < 3; ++k) sync_report.stats.zero[k] = adc[k];
    assert(MusicCheck_Qualify() && !owned && MusicCheck_Start() && owned);
    for (unsigned i = 0; i < SYNC_COUNT; ++i)
    {
      uint32_t age = i / 20 + 4, seq = i;
      const uint16_t clipped[3] = {4095,2071,2074};
      const uint16_t *counts = adc;
      if (i == 160)
      {
        if (fault == 1) raw ^= 1;
        if (fault == 2) raw = 0x92d6a4;
        if (fault == 3) ++seq;
        if (fault == 4) io = MINI_SPI_TIMEOUT;
        if (fault == 5) age = 30;
        if (fault == 6) counts = clipped;
      }
      bool ok = MusicCheck_Step(counts, seq, age);
      if (i == 160 && fault)
      {
        assert(!ok && music_report.live_frames == 160);
        if (fault == 1 || fault == 2) assert(music_report.live_state == PLAY_ENCODER);
        if (fault == 3) assert(music_report.live_state == PLAY_FOC);
        if (fault == 4) assert(music_report.spi == MINI_SPI_TIMEOUT);
        if (fault == 6) assert(music_report.live_state == PLAY_ADC);
        break;
      }
      assert(ok);
    }
    if (!fault) assert(music_report.live_frames == SYNC_COUNT && music_report.peak_ref > 30);
    MusicCheck_Stop();
    assert(!owned && !feedback.prepared && !feedback.foc.integral_q12[0]);
  }
  puts("PASS: simulated clock, 400 valid frames, invalid magnet/CRC, missed sample, SPI timeout, stale bus, rail");
}
