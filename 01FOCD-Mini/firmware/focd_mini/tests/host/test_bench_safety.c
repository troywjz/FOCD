/* Host only. Use the STM32 register layouts but direct all accesses to RAM. */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "bench_safety.h"

static GPIO_TypeDef a, b;
static TIM_TypeDef tim;
static RCC_TypeDef rcc;
static IWDG_TypeDef regs;
static IWDG_HandleTypeDef watchdog = {
  .Instance = &regs, .Init = {.Prescaler = IWDG_PRESCALER_64, .Reload = 624U}
};
static uint32_t hal_ms;
static UART_HandleTypeDef uart;
static unsigned refreshes;
static HAL_StatusTypeDef refresh_result;

#undef GPIOA
#undef GPIOB
#undef TIM1
#undef RCC
#undef __HAL_RCC_CLEAR_RESET_FLAGS
#define GPIOA (&a)
#define GPIOB (&b)
#define TIM1 (&tim)
#define RCC (&rcc)
#define __HAL_RCC_CLEAR_RESET_FLAGS() do { \
  assert(bench_status.reset_csr == rcc.CSR); \
  rcc.CSR &= RCC_CSR_LSION; \
} while (0)

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t mask, GPIO_PinState state)
{
  assert((port == GPIOA && __HAL_RCC_GPIOA_IS_CLK_ENABLED()) ||
         (port == GPIOB && __HAL_RCC_GPIOB_IS_CLK_ENABLED()));
  if (state == GPIO_PIN_SET)
  {
    assert(port == GPIOA && mask == DRV_OFF_Pin);
    port->ODR |= mask;
  }
  else
  {
    port->ODR &= ~mask;
  }
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
  assert(port == GPIOA && pin == DRV_FAULT_Pin);
  return (port->IDR & pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

uint32_t HAL_GetTick(void)
{
  return hal_ms++;
}

static HAL_StatusTypeDef observed_refresh(IWDG_HandleTypeDef *handle)
{
  assert(handle == &watchdog);
  ++refreshes;
  return refresh_result == HAL_OK ? HAL_IWDG_Refresh(handle) : refresh_result;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *handle, const uint8_t *data,
                                    uint16_t size, uint32_t timeout)
{
  static const char expected[] = "RCC_CSR=0xABCDEF01\r\n";
  assert(handle == &uart && timeout < BENCH_FEED_MS);
  assert(size == sizeof(expected) - 1U && memcmp(data, expected, size) == 0);
  return HAL_TIMEOUT;
}

/* Compile the production policy against the substitutions above. */
#define HAL_IWDG_Refresh observed_refresh
#include "../../Core/Src/bench_safety.c"
#undef HAL_IWDG_Refresh

static void boot(uint32_t now)
{
  bench_status = (BenchStatus){0};
  a = (GPIO_TypeDef){.ODR = DRV_OFF_Pin, .IDR = DRV_OFF_Pin | DRV_FAULT_Pin};
  b = (GPIO_TypeDef){0};
  tim = (TIM_TypeDef){.CCR4 = 1650};
  rcc.APB2ENR = RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_TIM1EN;
  refresh_result = HAL_OK;
  refreshes = 0;
  regs = (IWDG_TypeDef){0};
  assert(HAL_IWDG_Init(&watchdog) == HAL_OK);
  assert(regs.PR == 4U && regs.RLR == 624U && regs.KR == IWDG_KEY_RELOAD);
  regs.KR = 0; /* Clear the host trace of the init reload. */
  BenchSafety_Begin(now);
}

static void poll(uint32_t tick)
{
  BenchSafety_Poll(&watchdog, tick);
}

static void test_boot(void)
{
  rcc.CSR = RCC_CSR_PINRSTF | RCC_CSR_IWDGRSTF | RCC_CSR_LSION;
  BenchSafety_CaptureReset();
  assert(bench_status.reset_csr == (RCC_CSR_PINRSTF | RCC_CSR_IWDGRSTF | RCC_CSR_LSION));
  assert(rcc.CSR == RCC_CSR_LSION);
  tim.BDTR = TIM_BDTR_MOE;
  Drive_ForceOff();
  assert(tim.BDTR == TIM_BDTR_MOE); /* TIM1 clock still off. */
  poll(1000);
  assert(!refreshes && bench_status.state == BENCH_BOOT);
  boot(0);
  bench_status.reset_csr = 0xABCDEF01U;
  BenchSafety_LogBoot(&uart);
  assert(bench_status.boot_log_failed == 1 && refreshes == 0);
  poll(BENCH_FEED_MS);
  assert(refreshes == 1);
}

static void test_schedule(void)
{
  boot(UINT32_MAX - 10U);
  for (int i = 0; i < 1000; ++i) poll(0); /* Frozen tick after wrap. */
  poll(BENCH_FEED_MS - 12U);
  assert(!refreshes);
  poll(BENCH_FEED_MS - 11U);
  assert(refreshes == 1 && bench_status.feed_count == 1 && regs.KR == IWDG_KEY_RELOAD);
  poll(bench_status.last_feed_ms + BENCH_DEADLINE_MS - 1U);
  assert(refreshes == 2);
  poll(bench_status.last_feed_ms + BENCH_DEADLINE_MS);
  assert(bench_status.state == BENCH_DEADLINE_MISSED && refreshes == 2);
  BenchSafety_Begin(0);
  poll(bench_status.last_feed_ms + BENCH_FEED_MS);
  assert(bench_status.state == BENCH_DEADLINE_MISSED && refreshes == 2);
  boot(0);
  refresh_result = HAL_ERROR;
  poll(BENCH_FEED_MS);
  refresh_result = HAL_OK;
  poll(2U * BENCH_FEED_MS);
  assert(bench_status.state == BENCH_REFRESH_FAILED && refreshes == 1);
  assert(bench_status.feed_count == 0);
}

static void test_iwdg_registers(void)
{
  /* HAL init should time out without a final reload when a sync flag sticks. */
  regs.SR = IWDG_SR_RVU;
  assert(HAL_IWDG_Init(&watchdog) == HAL_TIMEOUT);
  assert(regs.KR != IWDG_KEY_RELOAD);
  for (int i = 0; i < 4; ++i)
  {
    boot(0);
    switch (i)
    {
      case 0: regs.SR = IWDG_SR_RVU; break;
      case 1: regs.SR = IWDG_SR_PVU; break;
      case 2: regs.PR = IWDG_PRESCALER_4; break;
      case 3: regs.RLR++; break;
    }
    poll(BENCH_FEED_MS);
    assert(bench_status.state == BENCH_IWDG_CONFIG_INVALID && !refreshes);
    assert(regs.KR == 0);
  }
}

static void test_fault(void)
{
  boot(0);
  a.IDR &= ~DRV_FAULT_Pin;
  BenchSafety_SampleFault();
  assert(bench_status.driver_fault && !refreshes);
  assert(!BenchSafety_DiagnosticsAllowed(0));
  poll(BENCH_FEED_MS);
  assert(BenchSafety_DiagnosticsAllowed(BENCH_FEED_MS));
  assert(!BenchSafety_DiagnosticsAllowed(BENCH_FEED_MS + BENCH_DEADLINE_MS));
  a.IDR |= DRV_FAULT_Pin;
  poll(2U * BENCH_FEED_MS);
  assert(bench_status.driver_fault && refreshes == 2); /* No reset storm. */
  boot(0);
  a.ODR = PWM_UL_Pin;
  b.ODR = PWM_VL_Pin | PWM_WL_Pin;
  tim.BDTR = TIM_BDTR_MOE;
  tim.CR1 = TIM_CR1_CEN;
  tim.CCER = TIM_CCER_CC2E | TIM_CCER_CC3NE;
  tim.CCR1 = tim.CCR2 = tim.CCR3 = 100;
  BenchSafety_DriverFault();
  BenchSafety_DriverFault();
  assert(!refreshes && bench_status.driver_fault);
  assert(a.ODR == DRV_OFF_Pin && !b.ODR && !tim.BDTR && !tim.CR1 && !tim.CCER);
  assert(!tim.CCR1 && !tim.CCR2 && !tim.CCR3 && tim.CCR4 == 1650);
}

static void test_inhibit(void)
{
  for (int i = 0; i < 10; ++i)
  {
    boot(0);
    switch (i)
    {
      case 0: a.IDR &= ~DRV_OFF_Pin; break;
      case 1: a.ODR &= ~DRV_OFF_Pin; break;
      case 2: a.IDR |= PWM_UL_Pin; break;
      case 3: b.IDR |= PWM_VL_Pin; break;
      case 4: b.ODR |= PWM_WL_Pin; break;
      case 5: tim.CR1 |= TIM_CR1_CEN; break;
      case 6: tim.BDTR |= TIM_BDTR_MOE; break;
      case 7: tim.CCER |= TIM_CCER_CC1E; break;
      case 8: tim.CCER |= TIM_CCER_CC2NE; break;
      case 9: rcc.APB2ENR &= ~RCC_APB2ENR_TIM1EN; break;
    }
    poll(BENCH_FEED_MS);
    assert(bench_status.state == BENCH_OUTPUT_UNSAFE && !refreshes);
    assert(!BenchSafety_DiagnosticsAllowed(BENCH_FEED_MS));
    assert(a.ODR == DRV_OFF_Pin && !b.ODR && !tim.BDTR && !tim.CR1 && !tim.CCER);
    poll(2U * BENCH_FEED_MS);
    assert(!refreshes);
  }
}

int main(void)
{
  test_boot();
  test_schedule();
  test_iwdg_registers();
  test_fault();
  test_inhibit();
  puts("PASS: reset flags, UART timeout, fixed tick/wrap, deadline, HAL IWDG, inhibit, fault latching");
  return 0;
}
