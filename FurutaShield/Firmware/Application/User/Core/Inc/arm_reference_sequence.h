#pragma once
#include <stdint.h>
#ifndef DEF_ARM_REFERENCE_PATTERN
#define DEF_ARM_REFERENCE_PATTERN 0
#endif

/* Pattern 0 uses the AutomationShield Arduino EMPC reference sequence. */
#if DEF_ARM_REFERENCE_PATTERN == 1
static const float ARM_REFERENCE_SEQUENCE_RAD[] = {1.5707963267948966f, -1.5707963267948966f};
#define ARM_SEQUENCE_HOLD_US 5000000U
#elif DEF_ARM_REFERENCE_PATTERN == 0
static const float ARM_REFERENCE_SEQUENCE_RAD[] = {0.8f,   1.0f,  -0.55f, 1.0f, 0.35f,
                                                   -0.35f, -0.8f, 1.0f,   0.0f};
#define ARM_SEQUENCE_HOLD_US 6000000U
#else
#error "Unsupported reference sequence pattern"
#endif
#define ARM_SEQUENCE_LENGTH                                                                        \
    (sizeof(ARM_REFERENCE_SEQUENCE_RAD) / sizeof(ARM_REFERENCE_SEQUENCE_RAD[0]))
#define ARM_SEQUENCE_SETTLE_US 2000000U

typedef struct {
    uint32_t sample_in_cycle;
    uint32_t settled_samples;
    uint8_t started;
} ArmReferenceSequence;

static inline void ArmSequence_Reset(ArmReferenceSequence *state) {
    state->sample_in_cycle = 0;
    state->settled_samples = 0;
    state->started = 0;
}

static inline float ArmSequence_Next(ArmReferenceSequence *state, uint8_t stabilization,
                                     uint32_t sample_us) {
    const uint32_t hold = ARM_SEQUENCE_HOLD_US / sample_us;
    const uint32_t settle = ARM_SEQUENCE_SETTLE_US / sample_us;
    if (!state->started) {
        if (!stabilization) {
            state->settled_samples = 0;
            return 0.0f;
        }
        if (state->settled_samples < settle) {
            ++state->settled_samples;
            return 0.0f;
        }
        state->started = 1;
    }
    const float reference = ARM_REFERENCE_SEQUENCE_RAD[state->sample_in_cycle / hold];
    ++state->sample_in_cycle;
    if (state->sample_in_cycle >= hold * ARM_SEQUENCE_LENGTH)
        state->sample_in_cycle = 0;
    return reference;
}
