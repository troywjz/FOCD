#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "bench_jog.h"
#include "bench_safety.h"
#include "current_sync.h"

/* A deterministic register substitute. It implements register side effects
 * needed by the actual burst/ADC/stop functions, not instruction timing,
 * analog switching delays, or a complete STM32. */
enum Fault { OK, STUCK_ADC, UVLO, MISSED_PIN, LOST_IRQ, BREAK_EDGE, TRIP_RAW,
             SWAPPED, MISSING, STOP, BAD_SPI, LATE };
static struct {
  GPIO_TypeDef a, b;
  TIM_TypeDef one, two;
  ADC_TypeDef adc;
  AFIO_TypeDef afio;
  DBGMCU_TypeDef debug;
  enum Fault fault;
  unsigned cycles, total, powered, last_mask, samples, after_us, ticks;
  bool clock, irq, armed, post;
} dev;
volatile SyncReport sync_report;

static void update(void)
{
  GPIO_TypeDef *a = &dev.a, *b = &dev.b;
  TIM_TypeDef *t = &dev.one, *guard = &dev.two;
  ADC_TypeDef *adc = &dev.adc;
  a->ODR = (a->ODR | a->BSRR) & ~a->BRR;
  b->ODR = (b->ODR | b->BSRR) & ~b->BRR;
  a->BRR = a->BSRR = b->BRR = b->BSRR = 0;
  /* TIM1 flags are write-zero-to-clear. The application's clear-UIF
   * write must not manufacture a synthetic BIF or compare flags. */
  if (t->SR == 0xfffeU) t->SR = 0;
  if (t->EGR & TIM_EGR_UG) { t->CNT = 0; t->SR |= TIM_SR_UIF; t->EGR = 0; }
  if (guard->EGR & TIM_EGR_UG) { guard->CNT = 0; guard->EGR = 0; }
  if (dev.clock && (guard->CR1 & TIM_CR1_CEN))
  {
    if (++dev.cycles % 12U == 0) ++guard->CNT;
    if (guard->CNT > guard->ARR)
    {
      guard->CR1 &= ~TIM_CR1_CEN;
      a->ODR |= DRV_OFF_Pin;
    }
  }
  a->IDR = a->ODR | ((a->ODR & DRV_OFF_Pin) ? 0 : DRV_FAULT_Pin);
  b->IDR = b->ODR;
  if (t->CR1 & TIM_CR1_CEN)
  {
    if (!dev.armed)
    {
      dev.armed = true;
      ++dev.total;
      assert(dev.irq && dev.clock && (guard->CR1 & TIM_CR1_CEN));
      assert((t->CR1 & TIM_CR1_OPM) && t->ARR == 1439 && !t->PSC && !t->RCR);
      assert(t->CCER == 0x111U && t->BDTR == 0x9000U && (a->CRH & 0xfffU) == 0xbbbU);
      assert(!(a->ODR & DRV_OFF_Pin));
      uint32_t c[3] = {t->CCR1,t->CCR2,t->CCR3};
      dev.last_mask = 0;
      for (unsigned k = 0; k < 3; ++k)
      {
        assert(c[k] == 1440 || c[k] == 1260);
        if (c[k] == 1260) dev.last_mask |= 1U << k;
      }
      assert(dev.last_mask && dev.last_mask < 7);
      if (a->ODR & PWM_UL_Pin)
      { assert((b->ODR & 3U) == 3U); ++dev.powered; }
      else assert(!(b->ODR & 3U));
    }
    if (dev.fault == BREAK_EDGE)
    {
      t->BDTR &= ~TIM_BDTR_MOE;
      t->SR |= TIM_SR_BIF;
      a->IDR &= ~DRV_FAULT_Pin;
    }
    t->CNT += 6;
    if (t->CNT >= 1260U && t->CNT < 1440U && dev.fault != MISSED_PIN)
      a->IDR |= dev.last_mask << 8;
    if (t->CNT >= 1440U && dev.fault != LOST_IRQ)
    {
      dev.post = true;
      dev.after_us = guard->CNT;
      t->CNT = 0;
      t->CR1 &= ~TIM_CR1_CEN;
      t->SR |= TIM_SR_UIF;
      dev.armed = false;
      if (dev.fault == STOP) player_input.cancel = PLAYER_CANCEL;
      if (dev.fault == LATE) guard->CNT += 600;
    }
  }
  if (adc->CR2 & ADC_CR2_SWSTART)
  {
    adc->CR2 &= ~ADC_CR2_SWSTART;
    adc->DR = dev.fault == UVLO ? 532 : 735;
    adc->SR |= ADC_SR_EOC;
  }
  if (adc->CR2 & ADC_CR2_JSWSTART)
  {
    adc->CR2 &= ~ADC_CR2_JSWSTART;
    if (dev.fault == STUCK_ADC) return;
    ++dev.samples;
    int x[3] = {2048,2048,2048};
    if (dev.post && guard->CNT - dev.after_us < 100 && dev.powered && dev.fault != MISSING)
    {
      unsigned mask = dev.last_mask;
      unsigned high = (mask & 1U) + ((mask >> 1) & 1U) + ((mask >> 2) & 1U);
      for (unsigned i = 0; i < 3; ++i)
        x[i] += ((int)((mask >> i)&1U)*3 - (int)high) * (dev.fault == SWAPPED ? -6 : 6);
      if (dev.fault == TRIP_RAW) x[0] = 2100;
    }
    adc->JDR1 = x[0]; adc->JDR2 = x[1]; adc->JDR3 = x[2];
    adc->SR |= ADC_SR_JEOC;
  }
}

#undef GPIOA
#undef GPIOB
#undef TIM1
#undef TIM2
#undef ADC1
#undef AFIO
#undef DBGMCU
#undef __HAL_RCC_TIM2_IS_CLK_ENABLED
#undef __HAL_RCC_TIM2_CLK_ENABLE
#undef __HAL_RCC_TIM2_CLK_DISABLE
#undef __DSB
#undef __NOP
#define GPIOA (update(), &dev.a)
#define GPIOB (update(), &dev.b)
#define TIM1 (update(), &dev.one)
#define TIM2 (update(), &dev.two)
#define ADC1 (update(), &dev.adc)
#define AFIO (&dev.afio)
#define DBGMCU (&dev.debug)
#define __HAL_RCC_TIM2_IS_CLK_ENABLED() dev.clock
#define __HAL_RCC_TIM2_CLK_ENABLE() (dev.clock = true)
#define __HAL_RCC_TIM2_CLK_DISABLE() (dev.clock = false)
#define __get_PRIMASK() 0U
#define __get_BASEPRI() 0U
#define __get_FAULTMASK() 0U
#define __DSB() update()
#define __NOP() ((void)0)
#include "../../Core/Src/bench_jog.c"

void Drive_ForceOff(void)
{
  dev.a.ODR |= DRV_OFF_Pin;
  dev.a.ODR &= ~PWM_UL_Pin;
  dev.b.ODR &= ~3U;
  dev.one.CCER = dev.one.CR1 = dev.one.BDTR = 0;
  dev.one.CCR1 = dev.one.CCR2 = dev.one.CCR3 = 0;
  dev.post = false;
  update();
}
bool BenchSafety_DiagnosticsAllowed(uint32_t now)
{
  (void)now;
  update();
  return (dev.a.IDR & DRV_OFF_Pin) && !dev.one.CCER && !(dev.one.CR1 & TIM_CR1_CEN);
}
uint32_t HAL_GetTick(void) { return dev.ticks; }
void HAL_Delay(uint32_t n) { dev.ticks += n; }
void HAL_NVIC_EnableIRQ(IRQn_Type irq) { assert(irq == TIM2_IRQn); dev.irq = true; }
void HAL_NVIC_DisableIRQ(IRQn_Type irq) { assert(irq == TIM2_IRQn); dev.irq = false; }
void HAL_NVIC_ClearPendingIRQ(IRQn_Type irq) { assert(irq == TIM2_IRQn); }
MiniSpiResult MiniSpi_SyncRead(uint32_t regs[9])
{
  for (unsigned i = 0; i < 9; ++i) regs[i] = sync_report.final[i];
  if (dev.fault == BAD_SPI) regs[4] ^= 4;
  return MINI_SPI_OK;
}

static void fixture(enum Fault fault)
{
  memset(&dev, 0, sizeof(dev));
  dev.fault = fault;
  dev.a.CRL = 0x24220000U;
  dev.a.CRH = 0x222U;
  dev.b.CRL = 0x22U;
  dev.adc.JSQR = 0x00210400U;
  dev.adc.SMPR2 = 0x49U;
  sync_report = (SyncReport){.state=SYNC_PASS,.vbat_mv=7583,.vdda_mv=3250,.vbat_raw=735,
     .stats.zero={2048,2048,2048}, .final={9,0,0,6,100,70,16,1,0}};
  player_input.cancel = 0;
  Drive_ForceOff();
}

static void off(void)
{
  assert(!dev.irq && !dev.clock && (dev.a.ODR & DRV_OFF_Pin));
  assert(!(dev.a.ODR & PWM_UL_Pin) && !(dev.b.ODR & 3U) && (dev.a.CRH & 0xfffU) == 0x222U);
  assert(!dev.one.CCER && !(dev.one.BDTR & TIM_BDTR_MOE) && !(dev.one.CR1 & TIM_CR1_CEN));
  assert(!dev.one.CCR1 && !dev.one.CCR2 && !dev.one.CCR3);
}

int main(void)
{
  for (unsigned axis = 1; axis <= 4; axis <<= 1)
  {
    SongWindow w;
    const SongNote n = {0,1920,1000000,127};
    assert(MotorSong_Build(&n,0,axis,2,&w));
    for (unsigned power = 0; power < 2; ++power)
    {
      fixture(OK);
      PlayerResult observed = {0};
      if (!audio_run(&w,axis,power,&observed))
      {
        fprintf(stderr, "axis=%u power=%u state=%lu start=%lu stop=%lu count=%lu seen=%lu fault=%lu samples=%u late=%lu\n",
                axis,power,(unsigned long)observed.status,(unsigned long)player_hw.start_us,
                (unsigned long)player_hw.stop_us,(unsigned long)observed.pulses,
                (unsigned long)player_hw.pin_seen,(unsigned long)player_hw.pin_fault,dev.samples,
                (unsigned long)observed.max_late_us);
        return 1;
      }
      assert(dev.total == w.count && dev.powered == power*w.count);
      assert(dev.samples == 17 + w.count*6);
      assert(observed.status == JOG_DONE && observed.pulses == w.count);
      off();
    }
  }
  for (enum Fault fault = STUCK_ADC; fault <= LATE; ++fault)
  {
    fixture(fault);
    SongWindow w;
    PlayerResult observed = {0};
    assert(MotorSong_Pilot(1,&w));
    assert(!audio_run(&w,1,true,&observed));
    if (fault == STUCK_ADC || fault == UVLO || fault == BAD_SPI) assert(!dev.total);
    if (fault == TRIP_RAW || fault == BREAK_EDGE || fault == STOP || fault == LOST_IRQ)
      assert(dev.total == 1);
    if (fault == MISSING || fault == SWAPPED) assert(observed.status == JOG_RESPONSE);
    off();
  }
  puts("PASS: production burst path with register substitutes, all axes and ten failure modes");
}
