#ifndef MINI_TONE_H
#define MINI_TONE_H

#include <stdbool.h>
#include <stdint.h>

/* Numerical d-axis tone reference, without peripheral or enable writes.
 * One call represents one 20 kHz tick. */
typedef struct {
    uint32_t phase;
    uint32_t phase_step;
    uint32_t sample_index;
    uint32_t sample_count;
    uint16_t peak_ma;
    uint16_t envelope_samples;
    bool active;
} MiniTone;

bool MiniTone_Start(MiniTone *tone, uint32_t freq_mhz,
                    uint32_t duration_ms, uint16_t peak_ma);
/* Sample-aligned events avoid rounding each note to milliseconds. */
bool MiniTone_StartTicks(MiniTone *tone, uint32_t freq_mhz,
                         uint32_t ticks, uint16_t peak_ma);
uint32_t MiniTone_PhaseStep(uint32_t freq_mhz);
bool MiniTone_StartStep(MiniTone *tone,uint32_t phase_step,uint32_t ticks,uint16_t peak_ma);
int32_t MiniTone_Next(MiniTone *tone);

#endif
