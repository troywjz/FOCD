#include <stdbool.h>
#include "bench_safety.h"

/* Board-specific inhibit. Leave CH4 (ADC trigger) out of the phase mask. */
#define PHASE_ENABLES (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | \
                       TIM_CCER_CC1NE | TIM_CCER_CC2NE | TIM_CCER_CC3NE)

_Static_assert(BENCH_FEED_MS > 0 && BENCH_FEED_MS < BENCH_DEADLINE_MS,
               "invalid watchdog schedule");

volatile BenchStatus bench_status;

void BenchSafety_CaptureReset(void)
{
  bench_status.reset_csr = RCC->CSR;
  __HAL_RCC_CLEAR_RESET_FLAGS();
}

/* 复位早期或故障中断中也可调用，不依赖 HAL 句柄、SPI 或时基。 */
void Drive_ForceOff(void)
{
  if (__HAL_RCC_GPIOA_IS_CLK_ENABLED())
  {
    HAL_GPIO_WritePin(DRV_OFF_GPIO_Port, DRV_OFF_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(PWM_UL_GPIO_Port, PWM_UL_Pin, GPIO_PIN_RESET);
  }
  if (__HAL_RCC_GPIOB_IS_CLK_ENABLED())
  {
    HAL_GPIO_WritePin(GPIOB, PWM_VL_Pin | PWM_WL_Pin, GPIO_PIN_RESET);
  }
  if (__HAL_RCC_TIM1_IS_CLK_ENABLED())
  {
    CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    CLEAR_BIT(TIM1->CCER, PHASE_ENABLES);
    CLEAR_BIT(TIM1->CR1, TIM_CR1_CEN);
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    TIM1->CCR3 = 0;
  }
}

void BenchSafety_DriverFault(void)
{
  Drive_ForceOff();
  bench_status.driver_fault = 1U;
}

void BenchSafety_SampleFault(void)
{
  if (HAL_GPIO_ReadPin(DRV_FAULT_GPIO_Port, DRV_FAULT_Pin) == GPIO_PIN_RESET)
  {
    BenchSafety_DriverFault();
  }
}

static bool outputs_disabled(void)
{
  /* Check the observed pins as well as the commanded levels. */
  return __HAL_RCC_GPIOA_IS_CLK_ENABLED() && __HAL_RCC_GPIOB_IS_CLK_ENABLED() &&
         __HAL_RCC_TIM1_IS_CLK_ENABLED() &&
         (GPIOA->ODR & (DRV_OFF_Pin | PWM_UL_Pin)) == DRV_OFF_Pin &&
         (GPIOA->IDR & (DRV_OFF_Pin | PWM_UL_Pin)) == DRV_OFF_Pin &&
         ((GPIOB->ODR | GPIOB->IDR) & (PWM_VL_Pin | PWM_WL_Pin)) == 0U &&
         (TIM1->BDTR & TIM_BDTR_MOE) == 0U &&
         (TIM1->CCER & PHASE_ENABLES) == 0U &&
         (TIM1->CR1 & TIM_CR1_CEN) == 0U;
}

bool BenchSafety_DiagnosticsAllowed(uint32_t now_ms)
{
  /* Require one successful M1 check. A latched nFAULT still needs diagnostics. */
  return bench_status.state == BENCH_MONITORING && bench_status.feed_count != 0U &&
         now_ms - bench_status.last_feed_ms < BENCH_DEADLINE_MS &&
         outputs_disabled();
}

void BenchSafety_Begin(uint32_t now_ms)
{
  /* HAL_IWDG_Init has already reloaded once. Never re-arm a failed monitor. */
  if (bench_status.state == BENCH_BOOT)
  {
    bench_status.last_feed_ms = now_ms;
    bench_status.state = BENCH_MONITORING;
  }
}

void BenchSafety_LogBoot(UART_HandleTypeDef *uart)
{
  /* A single bounded TX lets the bench observe resets without halting the CPU. */
  static const char hex[] = "0123456789ABCDEF";
  uint8_t line[] = "RCC_CSR=0x00000000\r\n";
  uint32_t flags = bench_status.reset_csr;
  for (unsigned i = 0; i < 8U; ++i)
  {
    line[sizeof("RCC_CSR=0x") - 1U + i] = (uint8_t)hex[flags >> 28];
    flags <<= 4;
  }
  bench_status.boot_log_failed =
      HAL_UART_Transmit(uart, line, sizeof(line) - 1U, BENCH_BOOT_LOG_TIMEOUT_MS) != HAL_OK;
}

static bool watchdog_config_valid(const IWDG_HandleTypeDef *watchdog)
{
  /* RM0008 §19.4: PR/RLR readback is valid only when updates have completed. */
  const IWDG_TypeDef *regs = watchdog->Instance;
  return (regs->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) == 0U &&
         (regs->PR & IWDG_PR_PR) == watchdog->Init.Prescaler &&
         (regs->RLR & IWDG_RLR_RL) == watchdog->Init.Reload;
}

void BenchSafety_Poll(IWDG_HandleTypeDef *watchdog, uint32_t now_ms)
{
  /* 唯一的周期喂狗点。正常的 SysTick 中断本身不能证明主循环有进展。 */
  const uint32_t elapsed = now_ms - bench_status.last_feed_ms;
  if (bench_status.state != BENCH_MONITORING)
  {
    Drive_ForceOff();
    return;
  }

  if (elapsed >= BENCH_DEADLINE_MS)
  {
    bench_status.state = BENCH_DEADLINE_MISSED;
  }
  else if (!outputs_disabled())
  {
    bench_status.state = BENCH_OUTPUT_UNSAFE;
  }
  else if (elapsed < BENCH_FEED_MS)
  {
    return;
  }
  else if (!watchdog_config_valid(watchdog))
  {
    bench_status.state = BENCH_IWDG_CONFIG_INVALID;
  }
  else
  {
    /* Persistent nFAULT stays latched. Keep a responsive, inhibited board alive. */
    BenchSafety_SampleFault();
    if (HAL_IWDG_Refresh(watchdog) == HAL_OK)
    {
      bench_status.last_feed_ms = now_ms;
      ++bench_status.feed_count;
      return;
    }
    bench_status.state = BENCH_REFRESH_FAILED;
  }
  Drive_ForceOff();
}
