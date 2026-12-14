/* SPDX-License-Identifier: GPL-3.0-only
 * Gate arithmetic extracted from OpenX32, Copyright 2025 OpenMixerProject.
 */
#include "openaudiodsp/gate.h"

#pragma optimize_for_speed

void gateProcessBatch(float samples[][OPENAUDIODSP_GATE_BLOCK_SAMPLES],
                      const sGate settings[], sGateState states[], int channelCount) {
    for (int channel = 0; channel < channelCount; channel++) {
        if (!settings[channel].value_enable) {
            continue;
        }

        float* restrict src_dst = samples[channel];
        float env = states[channel].envelope;
        int holdTimer = states[channel].holdTimer;
        float threshold = settings[channel].value_threshold;

        // Level detection: mean power of the block (sum of squares / N).
        // Comparing the power with threshold^2 gives the same decision as
        // comparing the RMS value with the threshold, but saves the sqrtf().
        float sumOfSquares = 0.0f;
        #pragma no_alias
        #pragma vector_for
        #pragma loop_count(OPENAUDIODSP_GATE_BLOCK_SAMPLES, OPENAUDIODSP_GATE_BLOCK_SAMPLES, 2)
        for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
            sumOfSquares += src_dst[sample] * src_dst[sample];
        }
        float meanPower = sumOfSquares * OPENAUDIODSP_INV_BLOCK_SAMPLES;

        bool closed = (threshold > 0.0f) && (meanPower < (threshold * threshold));
        float targetGainLinear = closed ? 0.0f : 1.0f;
        float coeff = 0.0f;

        if (targetGainLinear > env) {
            coeff = settings[channel].value_coeff_attack;
            holdTimer = settings[channel].value_hold_ticks;
        } else {
            if (holdTimer > 0) {
                holdTimer--;
            } else {
                coeff = settings[channel].value_coeff_release;
            }
        }

        states[channel].holdTimer = holdTimer;

        // envelope runs per sample: env = env * (1 - coeff) + coeff * target
        float a1 = 1.0f - coeff;
        float b0 = coeff * targetGainLinear;

        #pragma no_alias
        #pragma loop_count(OPENAUDIODSP_GATE_BLOCK_SAMPLES, OPENAUDIODSP_GATE_BLOCK_SAMPLES, 2)
        for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
            env = (env * a1) + b0;
            src_dst[sample] *= env;
        }

        states[channel].envelope = env;
    }
}
