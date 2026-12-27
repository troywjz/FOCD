#include "music_check.h"
#include "bench_safety.h"

/* Two disjoint paths. A clocked software plant exercises the complete
 * score without touching the power stage. The second path needs real SSI,
 * a one-shot request and two strictly Hi-Z capture windows. No PWM writes. */
volatile MusicReport music_report;
volatile SyncReport live_window;
static RecitalModel plant;
static ModelSummary model;
static MiniPlayback feedback;
static uint32_t start_ms;
enum { M_WAIT, M_MODEL, M_DONE, M_TIMING, M_UNSAFE };

static bool survey(void)
{
  RecitalSurvey s = {0};
  MiniSpiResult io = MiniSpi_StreamBegin();
  if (io == MINI_SPI_OK)
  {
    for (unsigned i = 0; i < RECITAL_SURVEY; ++i)
    {
      uint8_t rx[3];
      if (!BenchSafety_DiagnosticsAllowed(HAL_GetTick())) { io = MINI_SPI_UNSAFE; break; }
      io = MiniSpi_StreamRead(rx);
      if (io != MINI_SPI_OK) break;
      music_report.raw[i] = ((uint32_t)rx[0] << 16) | ((uint32_t)rx[1] << 8) | rx[2];
      Mt6701Sample enc;
      MiniSpiResult rc = Mt6701_Decode(rx, &enc);
      Recital_Observe(&s, rc, &enc);
      /* Space the preflight frames by at least one millisecond. */
      HAL_Delay(1);
    }
    MiniSpiResult release = MiniSpi_StreamEnd();
    if (release != MINI_SPI_OK) io = release;
  }
  music_report.sensor = s;
  music_report.spi = io;
  return io == MINI_SPI_OK && Recital_Stationary(&s);
}

static void stop_model(unsigned stage)
{
  TIM3->CR1 = 0;
  __HAL_RCC_TIM3_CLK_DISABLE();
  music_report.elapsed_ms = HAL_GetTick() - start_ms;
  music_report.model = model;
  music_report.stage = stage;
}

void MusicCheck_Poll(void)
{
  if (music_report.stage == M_WAIT)
  {
    if (!BenchSafety_DiagnosticsAllowed(HAL_GetTick())) return;
    if (__HAL_RCC_TIM3_IS_CLK_ENABLED() || SystemCoreClock != 72000000U)
    { music_report.stage = M_UNSAFE; return; }
    (void)survey(); /* Record diagnostics. Model uses only synthetic inputs. */
    RecitalModel_Init(&plant, &model);
    __HAL_RCC_TIM3_CLK_ENABLE();
    TIM3->CR1 = 0;
    TIM3->DIER = TIM3->CCER = 0;
    TIM3->PSC = 0;
    TIM3->ARR = 3599;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->SR = 0;
    start_ms = HAL_GetTick();
    music_report.stage = M_MODEL;
    TIM3->CR1 = TIM_CR1_CEN;
    return;
  }
  if (music_report.stage != M_MODEL) return;
  if (!BenchSafety_DiagnosticsAllowed(HAL_GetTick()) || HAL_GetTick() - start_ms > 950U)
  { stop_model(M_UNSAFE); return; }
  if (!(TIM3->SR & TIM_SR_UIF)) return;
  TIM3->SR = 0;
  uint32_t start = TIM3->CNT;
  MiniPlayState state = RecitalModel_Tick(&plant, &model);
  uint32_t finish = TIM3->CNT;
  if (start > music_report.max_start) music_report.max_start = start;
  if ((TIM3->SR & TIM_SR_UIF) || finish < start)
  { ++music_report.late; stop_model(M_TIMING); return; }
  if (finish - start > music_report.max_cycles) music_report.max_cycles = finish - start;
  if (state != PLAY_ACTIVE)
  {
    uint32_t elapsed = HAL_GetTick() - start_ms;
    stop_model(state == PLAY_DONE && elapsed >= 919 && elapsed <= 921 ? M_DONE : M_TIMING);
  }
}

bool MusicCheck_Qualify(void)
{
  /* A missing magnet can never select the synthetic feedback as a fallback. */
  if (music_report.stage != M_DONE || music_report.spi != MINI_SPI_OK ||
      !BenchSafety_DiagnosticsAllowed(HAL_GetTick()) || !survey())
  {
    music_report.live_state = PLAY_ENCODER;
    return false;
  }
  return true;
}

bool MusicCheck_Start(void)
{
  RecitalSurvey s = music_report.sensor;
  MiniAdcConfig adc = {.vdda_mv = (uint16_t)live_window.vdda_mv,
                       .gain_mv_per_a = SYNC_GAIN_MV_A, .polarity = 1};
  for (unsigned k = 0; k < 3; ++k) adc.zero[k] = (uint16_t)sync_report.stats.zero[k];
  music_report.live_state = Recital_Start(&feedback, &s, &adc);
  if (music_report.live_state != PLAY_ACTIVE ||
      MiniPlayback_Prepare(&feedback) != PLAY_ACTIVE) return false;
  music_report.min_ccr = MINI_FOC_ARR;
  music_report.spi = MiniSpi_StreamBegin();
  return music_report.spi == MINI_SPI_OK;
}

bool MusicCheck_Step(const uint16_t adc[3], uint32_t index, uint32_t age_ms)
{
  if (age_ms >= 30U) return false;
  MiniFeedback in = {.adc_seq = index, .encoder_seq = index, .driver_ok = true,
                     .adc = {adc[0],adc[1],adc[2],(uint16_t)live_window.vbat_raw},
                     .vbat_age_ticks = (uint16_t)((age_ms + 1) * 20U)};
  MiniSpiResult rc = MiniSpi_StreamRead(in.ssi);
  music_report.spi = rc;
  if (rc != MINI_SPI_OK) return false;
  music_report.last_ssi = ((uint32_t)in.ssi[0] << 16) | ((uint32_t)in.ssi[1] << 8) | in.ssi[2];
  MiniCommand out;
  music_report.live_state = MiniPlayback_Step(&feedback, &in, &out);
  music_report.last_rc = feedback.encoder_result;
  if (music_report.live_state != PLAY_ACTIVE) return false;
  for (unsigned k = 0; k < 3; ++k)
  {
    if (out.foc.ccr[k] < music_report.min_ccr) music_report.min_ccr = out.foc.ccr[k];
    if (out.foc.ccr[k] > music_report.max_ccr) music_report.max_ccr = out.foc.ccr[k];
  }
  uint32_t peak = (uint32_t)(out.id_ref_ma < 0 ? -out.id_ref_ma : out.id_ref_ma);
  if (peak > music_report.peak_ref) music_report.peak_ref = peak;
  music_report.live_frames = index + 1;
  return MiniPlayback_Prepare(&feedback) == PLAY_ACTIVE;
}

void MusicCheck_Stop(void)
{
  MiniPlayback_Stop(&feedback);
  music_report.spi = MiniSpi_StreamEnd();
}
