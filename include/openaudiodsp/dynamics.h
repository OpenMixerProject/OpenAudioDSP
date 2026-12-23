/* SPDX-License-Identifier: GPL-3.0-only
 * Dynamics (compressor, expander, gate, ducker) of the mixing engine.
 * Based on the compressor and gate of OpenX32, Copyright 2025 OpenMixerProject.
 */
#ifndef OPENAUDIODSP_DYNAMICS_H
#define OPENAUDIODSP_DYNAMICS_H

#include <stdbool.h>

#include "openaudiodsp/block_size.h"

#define OPENAUDIODSP_DYNAMICS_BLOCK_SAMPLES OPENAUDIODSP_BLOCK_SAMPLES

#ifdef __cplusplus
extern "C" {
#endif

/* All processors use the same calculation with a block-RMS detector:
 *
 *   over      = direction * (level - threshold)              distance to the threshold in dB
 *   reduction = slope * over                                 above the knee
 *             = slope * (over + knee/2)^2 / (2 * knee)       inside of the knee
 *             = 0                                            below the knee
 *   target    = max(-reduction, limit)                       in dB, then converted to a linear gain
 *   output    = input * (dry + wet * envelope)               the envelope follows the target
 *
 * log and exp are fast approximations: the static curve is accurate to about 0.8 dB, it is exact at 0 dB.
 *
 *                direction   slope        limit    attackOnClose
 *   compressor   +1          1 - 1/ratio  -100     true
 *   expander     -1          ratio - 1    range    false (channel dynamics: true or false)
 *   gate         -1          e.g. 100     range    false
 *   ducker       +1          e.g. 100     range    true
 */
typedef struct {
    float thresholdDb;      // relative to full scale (int32 samples)
    float direction;        // +1: works above the threshold, -1: works below the threshold
    float slope;            // >= 0
    float kneeDb;           // total width of the soft knee, 0 = hard knee
    float limitDb;          // largest gain reduction (negative, down to -100 dB)
    float wet;              // mix * makeup
    float dry;              // 1 - mix
    float coeffAttack;      // smoothing coefficients per sample (0..1)
    float coeffRelease;
    float holdTicks;        // hold time in blocks
    bool attackOnClose;     // true: attack = gain is reduced (compressor), false: attack = gain is increased (gate)
} sDynamicsSettings;

// The kernel calculates two channels at once (SIMD), so the precalculated values of
// two channels are stored side by side: value[DYN_xxx][0] = even channel, [1] = odd channel.
// The order must not be changed, the kernel reads the values one after the other.
enum {
    DYN_LINK,           // 1 = stereo link: both channels use the louder one for the detector
    DYN_LEVEL_FACTOR,
    DYN_LEVEL_OFFSET,
    DYN_KNEE_HALF,
    DYN_KNEE_FACTOR,
    DYN_SLOPE,
    DYN_LIMIT,
    DYN_POLARITY,
    DYN_DECAY_RELEASE,
    DYN_DECAY_ATTACK,
    DYN_HOLD_TICKS,
    DYN_WET,
    DYN_DRY,
    DYN_ENVELOPE,       // state: current gain
    DYN_HOLD_TIMER,     // state: remaining blocks
    DYN_VALUES
};

typedef struct {
    float value[DYN_VALUES][2];
} sDynamicsPair;

/* Switches all channels off (gain 1.0, no link). */
void dynamicsInit(sDynamicsPair pairs[], bool enabled[], int channelCount);

/* Takes over new settings. The envelope of a running channel is kept, so changes are smooth.
 * A disabled channel gets neutral values: its signal is not changed. */
void dynamicsSet(sDynamicsPair pairs[], bool enabled[], int channel, bool enable, const sDynamicsSettings* settings);

/* Links the detectors of an even channel and the following odd channel. */
void dynamicsSetLink(sDynamicsPair pairs[], int channel, bool linked);

/* Current gain of the envelope (1.0 = no gain reduction), without makeup and mix. */
static inline float dynamicsGetGain(const sDynamicsPair pairs[], int channel) {
    return pairs[channel >> 1].value[DYN_ENVELOPE][channel & 1];
}

/* Processes "pairCount" x 2 channels (consecutive rows). input and output may be identical.
 * keys[channel] points to the signal of the detector (one block of samples),
 * keys = NULL: the detectors use the input. A key signal must not be one of the output rows.
 * Pairs with two disabled channels are only copied (or skipped if input = output). */
void dynamicsProcess(float input[][OPENAUDIODSP_DYNAMICS_BLOCK_SAMPLES],
                     float output[][OPENAUDIODSP_DYNAMICS_BLOCK_SAMPLES],
                     const float* const keys[], sDynamicsPair pairs[],
                     const bool enabled[], int pairCount);

#ifdef __cplusplus
}
#endif

#endif
