/* SPDX-License-Identifier: GPL-3.0-only */
#ifndef OPENAUDIODSP_BLOCK_SIZE_H
#define OPENAUDIODSP_BLOCK_SIZE_H

/* Number of samples per channel that the mixer (DSP1) processes in one block.
 *
 * This is the single place where the block size of the mixer is chosen.
 * All batch kernels (gate, compressor, EQ, fader, mix matrix) and the target's
 * SAMPLES_IN_BUFFER are derived from it, so they can never disagree.
 *
 *   16 samples: 333 us per block at 48 kHz (original OpenX32 setting)
 *    8 samples: 167 us per block at 48 kHz (half the latency and audio memory,
 *               like the original X32 firmware)
 *
 * The value must be even (SIMD processes two samples at once).
 * Note for the X32 target: with 16 samples the audio buffers need the whole
 * internal memory block 2 again, see the comment in dsp1/system/startup_ldf/app.ldf.
 * Host tests may override the value with -DOPENAUDIODSP_BLOCK_SAMPLES=... */
#ifndef OPENAUDIODSP_BLOCK_SAMPLES
#define OPENAUDIODSP_BLOCK_SAMPLES 8
#endif

#if (OPENAUDIODSP_BLOCK_SAMPLES < 2) || (OPENAUDIODSP_BLOCK_SAMPLES % 2)
#error "OPENAUDIODSP_BLOCK_SAMPLES must be an even number >= 2"
#endif

/* 1 / block size, e.g. to turn a sum of squares into a mean square. */
#define OPENAUDIODSP_INV_BLOCK_SAMPLES (1.0f / (float)OPENAUDIODSP_BLOCK_SAMPLES)

#endif
