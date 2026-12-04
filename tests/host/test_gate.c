/* SPDX-License-Identifier: GPL-3.0-only */
#include "openaudiodsp/gate.h"

#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

static void test_rms_bypass_and_ranges(void) {
    float samples[5][OPENAUDIODSP_GATE_BLOCK_SAMPLES];
    float original[5][OPENAUDIODSP_GATE_BLOCK_SAMPLES];
    sGate settings[5] = {
        {true, 0.01f, 0.0f, 1.0f, 0.0f, 1.0f},
        {true, 0.36f, 0.0f, 1.0f, 0.0f, 1.0f},
        {true, 0.64f, 0.0f, 1.0f, 0.0f, 1.0f},
        {false, 0.01f, 0.0f, 1.0f, 0.0f, 1.0f},
        {true, 0.01f, 0.0f, 1.0f, 0.0f, 1.0f}
    };
    sGate originalSettings[5];
    sGateState states[5] = {{0.25f, 4}, {0.0f, 0}, {1.0f, 0}, {0.75f, 3}, {0.5f, 5}};

    for (int channel = 0; channel < 5; channel++) {
        for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
            /* Mean square = 0.5 (RMS ~0.707). The 0.64 threshold closes it, which
             * fails if the RMS rather than the mean square is compared. */
            samples[channel][sample] = sample < 8 ? 1.0f : 0.0f;
        }
    }
    memcpy(original, samples, sizeof(samples));
    memcpy(originalSettings, settings, sizeof(settings));

    gateProcessBatch(&samples[1], &settings[1], &states[1], 3);
    assert(memcmp(originalSettings, settings, sizeof(settings)) == 0);
    for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
        assert(samples[0][sample] == original[0][sample]);
        assert(samples[1][sample] == original[1][sample]);
        assert(samples[2][sample] == 0.0f);
        assert(samples[3][sample] == original[3][sample]);
        assert(samples[4][sample] == original[4][sample]);
    }
    assert(states[0].envelope == 0.25f && states[0].holdTimer == 4);
    assert(states[1].envelope == 1.0f && states[1].holdTimer == 0);
    assert(states[2].envelope == 0.0f && states[2].holdTimer == 0);
    assert(states[3].envelope == 0.75f && states[3].holdTimer == 3);
    assert(states[4].envelope == 0.5f && states[4].holdTimer == 5);

    /* Exact threshold equality opens the gate, including at zero hold time. */
    settings[2].value_threshold_squared = 0.25f;
    for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
        samples[2][sample] = 0.5f;
    }
    gateProcessBatch(&samples[2], &settings[2], &states[2], 1);
    for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
        assert(samples[2][sample] == 0.5f);
    }

    gateProcessBatch(NULL, NULL, NULL, 0);
}

static void test_attack_hold_release(void) {
    float samples[1][OPENAUDIODSP_GATE_BLOCK_SAMPLES];
    sGate settings = {true, 0.25f, 0.0f, 0.5f, 2.75f, 0.75f};
    sGateState state = {0.0f, 0};

    for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
        samples[0][sample] = sample % 2 ? -1.0f : 1.0f;
    }
    gateProcessBatch(samples, &settings, &state, 1);
    for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
        /* Closed-form step response, independently of the implementation loop. */
        float envelope = 1.0f - ldexpf(1.0f, -(sample + 1));
        assert(samples[0][sample] == (sample % 2 ? -envelope : envelope));
    }
    float heldEnvelope = 1.0f - ldexpf(1.0f, -16);
    assert(state.envelope == heldEnvelope && state.holdTimer == 2);

    for (int block = 0; block < 3; block++) {
        for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
            samples[0][sample] = 0.25f;
        }
        gateProcessBatch(samples, &settings, &state, 1);
        for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
            float envelope = block < 2 ? heldEnvelope : ldexpf(heldEnvelope, -2 * (sample + 1));
            assert(samples[0][sample] == 0.25f * envelope);
        }
        assert(state.holdTimer == (block == 0 ? 1 : 0));
    }
    assert(state.envelope == ldexpf(heldEnvelope, -32));

    /* Reopening reloads the hold timer and uses current control values. */
    settings.value_coeff_attack = 1.0f;
    settings.value_hold_ticks = 4.0f;
    for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
        samples[0][sample] = -1.0f;
    }
    gateProcessBatch(samples, &settings, &state, 1);
    assert(state.envelope == 1.0f && state.holdTimer == 4);
    for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
        assert(samples[0][sample] == -1.0f);
    }
}

static void test_closed_gate_uses_gainmin(void) {
    /* A -12 dB range must leave the closed gate at 0.25, not at silence. */
    float samples[1][OPENAUDIODSP_GATE_BLOCK_SAMPLES];
    sGate settings = {true, 0.25f, 0.25f, 1.0f, 0.0f, 1.0f};
    sGateState state = {1.0f, 0};

    for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
        samples[0][sample] = 0.125f;
    }
    gateProcessBatch(samples, &settings, &state, 1);
    assert(state.envelope == 0.25f && state.holdTimer == 0);
    for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
        assert(samples[0][sample] == 0.125f * 0.25f);
    }

    /* Reopening still attacks towards unity gain. */
    for (int sample = 0; sample < OPENAUDIODSP_GATE_BLOCK_SAMPLES; sample++) {
        samples[0][sample] = 1.0f;
    }
    gateProcessBatch(samples, &settings, &state, 1);
    assert(state.envelope == 1.0f);
}

int main(void) {
    test_rms_bypass_and_ranges();
    test_attack_hold_release();
    test_closed_gate_uses_gainmin();
    puts("Gate batch tests passed");
    return 0;
}
