/* SPDX-License-Identifier: GPL-3.0-only
 * Dynamics (compressor, expander, gate, ducker), see dynamics.h
 * Based on the compressor and gate of OpenX32, Copyright 2025 OpenMixerProject.
 */
#include "openaudiodsp/dynamics.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define N OPENAUDIODSP_DYNAMICS_BLOCK_SAMPLES

#if N == 8
#define LOG2_N 3.0f
#elif N == 16
#define LOG2_N 4.0f
#else
#error "unsupported block size"
#endif

// The assembler kernel is written for the ADSP-213xx and blocks of 8 samples.
// Every other configuration (host tests, 16 samples) uses the C version with the same results.
#if defined(__ADSP21000__) && (N == 8) && !defined(DYNAMICS_USE_C)
#define DYNAMICS_USE_ASM 1
#else
#define DYNAMICS_USE_ASM 0
#endif

// Fast approximation of 10*log10(power) using the IEEE-754 bit pattern: the exponent and
// mantissa bits of a float are approximately (log2(x) + 127) * 2^23. The detector works with
// the sum of N squared int32 samples, so the level relative to full scale is
//   level [dB] = 3.0103 * (bits * 2^-23 - 126.9427 - 62 - log2(N))
#define LEVEL_FACTOR    (3.0103f * 1.1920928955078125e-7f)
#define LEVEL_OFFSET    (-3.0103f * (126.94269504f + 62.0f + LOG2_N))

// Fast approximation of 10^(dB/20): bits = dB * 2^23 / 6.0206 + bits(1.0)
#define GAIN_FACTOR     (8388608.0f / 6.0206f)
#define BITS_OF_ONE     1065353216

#define LIMIT_MIN_DB    -100.0f

static void setNeutral(sDynamicsPair* pair, int side) {
    for (int i = DYN_LEVEL_FACTOR; i < DYN_VALUES; i++) {
        pair->value[i][side] = 0.0f;
    }
    pair->value[DYN_POLARITY][side] = 1.0f;
    pair->value[DYN_DECAY_RELEASE][side] = 1.0f;
    pair->value[DYN_DECAY_ATTACK][side] = 1.0f;
    pair->value[DYN_DRY][side] = 1.0f; // output = input
    pair->value[DYN_ENVELOPE][side] = 1.0f;
}

void dynamicsInit(sDynamicsPair pairs[], bool enabled[], int channelCount) {
    for (int channel = 0; channel < channelCount; channel++) {
        pairs[channel >> 1].value[DYN_LINK][channel & 1] = 0.0f;
        setNeutral(&pairs[channel >> 1], channel & 1);
        enabled[channel] = false;
    }
}

void dynamicsSetLink(sDynamicsPair pairs[], int channel, bool linked) {
    float value = linked ? 1.0f : 0.0f;
    pairs[channel >> 1].value[DYN_LINK][0] = value;
    pairs[channel >> 1].value[DYN_LINK][1] = value;
}

void dynamicsSet(sDynamicsPair pairs[], bool enabled[], int channel, bool enable, const sDynamicsSettings* settings) {
    sDynamicsPair* pair = &pairs[channel >> 1];
    int side = channel & 1;

    enabled[channel] = enable;
    if (!enable) {
        setNeutral(pair, side);
        return;
    }

    float direction = settings->direction;
    float kneeHalf = 0.5f * settings->kneeDb;
    float limit = (settings->limitDb < LIMIT_MIN_DB) ? LIMIT_MIN_DB : settings->limitDb;

    pair->value[DYN_LEVEL_FACTOR][side] = direction * LEVEL_FACTOR;
    pair->value[DYN_LEVEL_OFFSET][side] = direction * (LEVEL_OFFSET - settings->thresholdDb) + kneeHalf;
    pair->value[DYN_KNEE_HALF][side] = kneeHalf;
    pair->value[DYN_KNEE_FACTOR][side] = (kneeHalf > 0.0f) ? (0.25f / kneeHalf) : 0.0f;
    pair->value[DYN_SLOPE][side] = -settings->slope * GAIN_FACTOR;
    pair->value[DYN_LIMIT][side] = limit * GAIN_FACTOR;
    pair->value[DYN_POLARITY][side] = settings->attackOnClose ? -1.0f : 1.0f;
    pair->value[DYN_DECAY_RELEASE][side] = 1.0f - settings->coeffRelease;
    pair->value[DYN_DECAY_ATTACK][side] = 1.0f - settings->coeffAttack;
    pair->value[DYN_HOLD_TICKS][side] = settings->holdTicks;
    pair->value[DYN_WET][side] = settings->wet;
    pair->value[DYN_DRY][side] = settings->dry;
}

#pragma optimize_for_speed

#if DYNAMICS_USE_ASM

extern void dynamicsKernel(const int* arguments); // see kernels.s

#else

static float detector(const float* src) {
    float sum = 0.0f;
    for (int s = 0; s < N; s++) {
        sum += src[s] * src[s];
    }
    return sum;
}

static void processChannel(const float* src, float* dst, float level, sDynamicsPair* pair, int side) {
    float (*v)[2] = pair->value;
    union { float f; int32_t i; } bits;

    // gain computer
    bits.f = level;
    float aboveKnee = (float)bits.i * v[DYN_LEVEL_FACTOR][side] + v[DYN_LEVEL_OFFSET][side];
    if (aboveKnee < 0.0f) aboveKnee = 0.0f;
    float over = aboveKnee - v[DYN_KNEE_HALF][side];
    if (over < v[DYN_KNEE_HALF][side]) over = aboveKnee * aboveKnee * v[DYN_KNEE_FACTOR][side];
    float gain = over * v[DYN_SLOPE][side];
    if (gain < v[DYN_LIMIT][side]) gain = v[DYN_LIMIT][side];
    bits.i = (int32_t)gain + BITS_OF_ONE;
    float target = bits.f;

    // attack, hold, release
    float distance = v[DYN_ENVELOPE][side] - target;
    float hold = v[DYN_HOLD_TIMER][side];
    float decay = (hold > 0.0f) ? 1.0f : v[DYN_DECAY_RELEASE][side];
    hold = (hold > 1.0f) ? (hold - 1.0f) : 0.0f;
    if ((distance * v[DYN_POLARITY][side]) <= 0.0f) {
        decay = v[DYN_DECAY_ATTACK][side];
        hold = v[DYN_HOLD_TICKS][side];
    }
    v[DYN_HOLD_TIMER][side] = hold;

    for (int s = 0; s < N; s++) {
        distance *= decay;
        dst[s] = src[s] * (v[DYN_DRY][side] + v[DYN_WET][side] * (target + distance));
    }
    v[DYN_ENVELOPE][side] = target + distance;
}

#endif

void dynamicsProcess(float input[][N], float output[][N],
                     const float* const keys[], sDynamicsPair pairs[],
                     const bool enabled[], int pairCount) {
    if (pairCount <= 0) {
        return;
    }

#if DYNAMICS_USE_ASM
    int arguments[6];
    arguments[0] = (int)input;
    arguments[1] = (int)output;
    arguments[2] = (int)keys;
    arguments[3] = (int)pairs;
    arguments[4] = (int)enabled;
    arguments[5] = pairCount;
    dynamicsKernel(arguments);
#else
    for (int pair = 0; pair < pairCount; pair++) {
        int channel = 2 * pair;
        if (!enabled[channel] && !enabled[channel + 1]) {
            if (input != output) {
                memcpy(output[channel], input[channel], 2 * sizeof(input[0]));
            }
            continue;
        }

        float level[2];
        level[0] = detector(keys ? keys[channel] : input[channel]);
        level[1] = detector(keys ? keys[channel + 1] : input[channel + 1]);
        if (pairs[pair].value[DYN_LINK][0] != 0.0f) {
            level[0] = level[1] = (level[0] > level[1]) ? level[0] : level[1];
        }
        processChannel(input[channel], output[channel], level[0], &pairs[pair], 0);
        processChannel(input[channel + 1], output[channel + 1], level[1], &pairs[pair], 1);
    }
#endif
}
