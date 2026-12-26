#ifndef TESTS_HOST_RL_PLANT_H
#define TESTS_HOST_RL_PLANT_H

#include <stdbool.h>
#include <stdint.h>
#include "mini_foc.h"

/* Host-only star-connected RL plant; currents are mA and voltages are mV. */
typedef struct {
  double ma[3], pending_mv[3];
  double decay, r_ohm;
  uint32_t bus_mv;
} RlPlant;

bool RlPlant_Init(RlPlant *p, double ohm, double henry, uint32_t bus_mv);
bool RlPlant_Sample(const RlPlant *p, uint16_t adc[4]);
bool RlPlant_Advance(RlPlant *p, const uint16_t ccr[3]);

#endif
