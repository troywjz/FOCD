#ifndef MOTION_CPU_PROFILE_H
#define MOTION_CPU_PROFILE_H
#include <stdint.h>
#ifdef FOCD_CPU_PROFILE
extern volatile uint32_t motion_cpu_sections[4];
#define CPU_TIME_START(n) uint32_t n=(*(volatile uint32_t *)0xe0001004U)
#define CPU_TIME_END(i,n) (motion_cpu_sections[i]=(*(volatile uint32_t *)0xe0001004U)-(n))
#else
#define CPU_TIME_START(n) ((void)0)
#define CPU_TIME_END(i,n) ((void)0)
#endif
#endif
