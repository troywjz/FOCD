#ifndef MINI_ADC_H
#define MINI_ADC_H

#include <stdint.h>

typedef enum {
  MINI_ADC_OK = 0,
  MINI_ADC_INVALID,
  MINI_ADC_CONFIG,
  MINI_ADC_COUNT_RANGE,
  MINI_ADC_CLIPPED,
  MINI_ADC_UNSTABLE
} MiniAdcResult;

typedef struct {
  int32_t ma[3];
  uint32_t bus_mv;
} MiniAdcSample;

typedef struct {
  uint16_t vdda_mv;
  uint16_t gain_mv_per_a;
  uint16_t zero[3];
  int8_t polarity; /* Must be explicitly calibrated as +1 or -1. */
} MiniAdcConfig;

/* Offline zero-current capture, 16..4096 triples. Failure invalidates all zeros. */
MiniAdcResult MiniAdc_Zero(MiniAdcConfig *config, const uint16_t samples[][3],
                           uint32_t count, uint16_t max_span);

/* U, V, W, VBAT. Reject rail codes rather than passing clipped feedback. */
MiniAdcResult MiniAdc_Convert(const MiniAdcConfig *config,
                              const uint16_t counts[4], MiniAdcSample *out);

#endif
