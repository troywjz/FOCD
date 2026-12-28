#ifdef NDEBUG
#undef NDEBUG
#endif

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "mini_foc.h"
#include "mini_tone.h"

/* Independent pre-optimization oracle. Widen every smoothstep intermediate so
 * the reference also checks the exact truncation points without overflow. */
static int32_t reference_next(MiniTone *tone)
{
    if (!tone || !tone->active) return 0;
    uint32_t tail = tone->sample_count - 1U - tone->sample_index;
    uint32_t dist = tone->sample_index < tail ? tone->sample_index : tail;
    uint32_t amplitude = tone->peak_ma;
    if (dist == 0U) amplitude = 0U;
    else if (dist < tone->envelope_samples) {
        uint64_t x = ((uint64_t)dist << 15) / tone->envelope_samples;
        uint64_t x2 = (x * x) >> 15;
        uint64_t envelope = (x2 * (98304U - 2U * x)) >> 15;
        amplitude = (uint32_t)(((uint64_t)amplitude * envelope) >> 15);
    }
    int32_t sample = amplitude
        ? MiniFoc_SinQ15((uint16_t)(tone->phase >> 16)) * (int32_t)amplitude : 0;
    tone->phase += tone->phase_step;
    if (++tone->sample_index == tone->sample_count) tone->active = false;
    return sample / 32767;
}

static void assert_same_state(const MiniTone *actual, const MiniTone *expected)
{
    assert(actual->phase == expected->phase);
    assert(actual->phase_step == expected->phase_step);
    assert(actual->sample_index == expected->sample_index);
    assert(actual->sample_count == expected->sample_count);
    assert(actual->peak_ma == expected->peak_ma);
    assert(actual->envelope_samples == expected->envelope_samples);
    assert(actual->active == expected->active);
}

static void test_exact_reference_equivalence(void)
{
    static const uint32_t extra_durations[] = {400U, 2000U};
    static const uint32_t steps[] = {
        0U, 1U, 0x00010001U, 0x0E147AE1U, 0x7FFFFFFFU
    };
    static const uint32_t starts[] = {
        0U, 1U, 0x12345678U, 0xFFFF0000U, 0xFFFFFFFEU
    };
    static const uint16_t peaks[] = {0U, 1U, 120U, 8000U, UINT16_MAX};
    for (uint32_t duration = 2U; duration <= 201U; ++duration) {
        for (unsigned p = 0; p < sizeof(peaks) / sizeof(peaks[0]); ++p) {
            for (unsigned s = 0; s < sizeof(steps) / sizeof(steps[0]); ++s) {
                for (unsigned phase = 0; phase < sizeof(starts) / sizeof(starts[0]); ++phase) {
                    MiniTone actual, expected;
                    uint32_t step = steps[s];
                    uint16_t peak = peaks[p];
                    if (step == 0U && peak != 0U) continue;
                    assert(MiniTone_StartStep(&actual, step, duration, peak));
                    expected = actual;
                    actual.phase = expected.phase = starts[phase];
                    while (expected.active) {
                        assert(MiniTone_Next(&actual) == reference_next(&expected));
                        assert_same_state(&actual, &expected);
                    }
                    assert(MiniTone_Next(&actual) == reference_next(&expected));
                    assert_same_state(&actual, &expected);
                }
            }
        }
    }
    for (unsigned d = 0; d < sizeof(extra_durations) / sizeof(extra_durations[0]); ++d) {
        for (unsigned p = 0; p < sizeof(peaks) / sizeof(peaks[0]); ++p) {
            MiniTone actual, expected;
            assert(MiniTone_StartStep(&actual, 0x7FFFFFFFU, extra_durations[d], peaks[p]));
            expected = actual;
            actual.phase = expected.phase = 0xFFFFFFFEU;
            while (expected.active) {
                assert(MiniTone_Next(&actual) == reference_next(&expected));
                assert_same_state(&actual, &expected);
            }
        }
    }
}

static void test_length_and_peak(void)
{
    const uint32_t frequencies[]={1,2,999,1000,78124,78125,78126,261626,9999999};
    for(unsigned i=0;i<sizeof(frequencies)/sizeof(frequencies[0]);i++){
        uint32_t f=frequencies[i];
        uint32_t exact=(uint32_t)(((uint64_t)f*4294967296ULL+10000000ULL)/20000000ULL);
        assert(MiniTone_PhaseStep(f)==exact);
        MiniTone direct,cached;
        assert(MiniTone_StartTicks(&direct,f,1000,1200));
        assert(MiniTone_StartStep(&cached,exact,1000,1200));
        for(unsigned t=0;t<1000;t++)assert(MiniTone_Next(&direct)==MiniTone_Next(&cached));
        assert(direct.phase==cached.phase && !direct.active && !cached.active);
    }
    MiniTone tone;
    uint32_t count = 0U;
    int32_t peak = 0;
    assert(MiniTone_Start(&tone, 440000U, 100U, 1200U));
    while (tone.active) {
        int32_t value = MiniTone_Next(&tone);
        int32_t magnitude = value < 0 ? -value : value;
        if (magnitude > peak) peak = magnitude;
        ++count;
    }
    assert(count == 2000U);
    assert(peak > 1100 && peak <= 1200);
    assert(MiniTone_Next(&tone) == 0);
}

static void test_frequency_and_envelope(void)
{
    MiniTone tone;
    uint32_t crossings = 0U;
    bool was_negative = false;
    int32_t first;
    int32_t last = 1;
    assert(MiniTone_Start(&tone, 440000U, 100U, 1000U));
    first = MiniTone_Next(&tone);
    for (uint32_t i = 1U; i < 2000U; ++i) {
        int32_t value = MiniTone_Next(&tone);
        bool negative = value < 0;
        if (negative != was_negative) ++crossings;
        was_negative = negative;
        if (i == 1999U) last = value;
    }
    assert(first == 0);
    assert(last == 0);
    assert(crossings == 88U); /* roughly 44 cycles */
}

static void test_validation_and_silence(void)
{
    MiniTone tone;
    assert(!MiniTone_Start(NULL, 440000U, 100U, 1000U));
    assert(!MiniTone_Start(&tone, 0U, 100U, 1000U));
    assert(!MiniTone_Start(&tone, 440000U, 0U, 1000U));
    assert(!MiniTone_Start(&tone, 10000000U, 10U, 1000U));
    assert(MiniTone_Start(&tone, 1U, 10U, 1000U) && tone.phase_step > 0U);
    assert(MiniTone_Start(&tone, 0U, 1U, 0U));
    for (unsigned i = 0; i < 20; ++i) assert(MiniTone_Next(&tone) == 0);
    assert(!tone.active);
    assert(MiniTone_Start(&tone, 123456U, 1U, UINT16_MAX));
    for (unsigned i = 0; i < 19; ++i) (void)MiniTone_Next(&tone);
    assert(MiniTone_Next(&tone) == 0 && !tone.active);
    assert(!MiniTone_Start(&tone, 440000U, UINT32_MAX, 1000U));
    assert(MiniTone_Next(&tone) == 0);
    assert(MiniTone_Start(&tone, 440000U, 10U, 0U));
    for (uint32_t i = 0U; i < 200U; ++i) assert(MiniTone_Next(&tone) == 0);
    assert(!tone.active);
}

int main(void)
{
    MiniTone probe;
    for (uint32_t f = 1; f < 10000000U; ++f) {
        assert(MiniTone_StartTicks(&probe, f, 100U, 300U));
        assert(probe.phase_step == (((uint64_t)f << 32) + 10000000U) / 20000000U);
    }
    test_length_and_peak();
    test_frequency_and_envelope();
    test_validation_and_silence();
    test_exact_reference_equivalence();
    puts("mini_tone tests passed");
    return 0;
}
