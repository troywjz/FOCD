#ifndef MOTION_CRITICAL_H
#define MOTION_CRITICAL_H
#include <stdint.h>
/* Only the final metadata publication is masked; packet work stays preemptible. */
static inline uint32_t MotionCritical_Enter(void)
{
#if defined(__arm__) || defined(__thumb__)
  uint32_t mask;__asm volatile("mrs %0, primask\ncpsid i":"=r"(mask)::"memory");return mask;
#else
  return 0U;
#endif
}
static inline void MotionCritical_Exit(uint32_t mask)
{
#if defined(__arm__) || defined(__thumb__)
  __asm volatile("dmb\nmsr primask, %0"::"r"(mask):"memory");
#else
  (void)mask;
#endif
}
static inline void MotionDataBarrier(void)
{
#if defined(__arm__) || defined(__thumb__)
  __asm volatile("dmb":::"memory");
#else
  __asm volatile("":::"memory");
#endif
}
#endif
