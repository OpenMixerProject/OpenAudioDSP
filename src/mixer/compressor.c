/* SPDX-License-Identifier: GPL-3.0-only
 * Compressor arithmetic extracted from OpenX32, Copyright 2025 OpenMixerProject.
 */
#include "openaudiodsp/compressor.h"

#include <stdint.h>

// The DSP1 project is compiled for small code size (-Ov0). The compressor runs
// for every channel in every block, so it is explicitly optimized for speed.
#pragma optimize_for_speed

// Fast approximation of 10 * log10(power) using the IEEE-754 bit pattern:
// the exponent+mantissa bits of a float are approximately (log2(x) + 127) * 2^23.
// 10 * log10(x) = 10 * log10(2) * log2(x) = 3.0103 * log2(x)
static inline float powerToDb_fast(float power) {
    if (power < 1.0e-14f) return -140.0f; // equals an amplitude of 1e-7 (-140 dB)

    union { float f; uint32_t i; } vx = { power };
    float log2_approx = (float)vx.i * 1.1920928955078125e-7f - 126.94269504f;
    return 3.0103f * log2_approx;
}

// Fast approximation of 10^(dB/20): writes the result directly into the
// exponent/mantissa bits of a float (inverse of the trick above).
static inline float dbToLinear_fast(float dB) {
    float x = dB * (1.0f / 6.0206f);
    union { float f; int32_t i; } vx;
    vx.i = (int32_t)(x * 8388608.0f) + 1065353216;
    return vx.f;
}

void compressorProcessBatch(
    float input[][OPENAUDIODSP_COMPRESSOR_BLOCK_SAMPLES],
    float output[][OPENAUDIODSP_COMPRESSOR_BLOCK_SAMPLES],
    const sCompressor* restrict settings, sCompressorState* restrict states,
    const bool enabled[], int channelCount, float inputScale) {
    // the detector works with the power (amplitude^2), so the scale is squared as well
    const float powerScale = inputScale * inputScale;

    for (int channel = 0; channel < channelCount; channel++) {
        float* src = input[channel];
        float* dst = output[channel];
        if (enabled && !enabled[channel]) {
            // bypass: a short copy loop is cheaper than calling memcpy() for a few samples
            if (src != dst) {
                #pragma loop_count(OPENAUDIODSP_COMPRESSOR_BLOCK_SAMPLES, OPENAUDIODSP_COMPRESSOR_BLOCK_SAMPLES, 2)
                #pragma vector_for
                for (int sample = 0; sample < OPENAUDIODSP_COMPRESSOR_BLOCK_SAMPLES; sample++) {
                    dst[sample] = src[sample];
                }
            }
            continue;
        }

        const sCompressor* set = &settings[channel];
        float makeUp = set->value_makeup;
        float env = states[channel].envelope;
        float coeff = 0.0f;

        // Level detection: mean power of the block in dB (no square root needed)
        float sumOfSquares = 0.0f;
        #pragma loop_count(OPENAUDIODSP_COMPRESSOR_BLOCK_SAMPLES, OPENAUDIODSP_COMPRESSOR_BLOCK_SAMPLES, 2)
        #pragma vector_for
        for (int sample = 0; sample < OPENAUDIODSP_COMPRESSOR_BLOCK_SAMPLES; sample++) {
            sumOfSquares += src[sample] * src[sample];
        }
        float levelDb = powerToDb_fast(sumOfSquares * OPENAUDIODSP_INV_BLOCK_SAMPLES * powerScale);

        // Gain computer (hard knee): only above the threshold the gain is reduced
        float targetGainLinear = 1.0f;
        if (levelDb > set->value_thresholdDb) {
            float targetGainDb = (set->value_thresholdDb - levelDb) * set->value_1_minus_1_by_ratio;
            targetGainLinear = dbToLinear_fast(targetGainDb);
        }

        // Attack / hold / release (the hold timer counts blocks)
        if (targetGainLinear < env) {
            coeff = set->value_coeff_attack;
            states[channel].holdTimer = set->value_hold_ticks;
        } else {
            if (states[channel].holdTimer > 0) {
                states[channel].holdTimer--;
            } else {
                coeff = set->value_coeff_release;
            }
        }

        // The envelope is smoothed per sample. It is kept in a local variable,
        // so the compiler can hold it in a register for the whole block.
        #pragma loop_count(OPENAUDIODSP_COMPRESSOR_BLOCK_SAMPLES, OPENAUDIODSP_COMPRESSOR_BLOCK_SAMPLES, 2)
        for (int sample = 0; sample < OPENAUDIODSP_COMPRESSOR_BLOCK_SAMPLES; sample++) {
            env += coeff * (targetGainLinear - env);
            dst[sample] = src[sample] * env * makeUp;
        }
        states[channel].envelope = env;
    }
}
