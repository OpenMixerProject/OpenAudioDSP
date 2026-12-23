/*
    ____                  __   ______ ___
   / __ \                 \ \ / /___ \__ \
  | |  | |_ __   ___ _ __  \ V /  __) | ) |
  | |  | | '_ \ / _ \ '_ \  > <  |__ < / /
  | |__| | |_) |  __/ | | |/ . \ ___) / /_
   \____/| .__/ \___|_| |_/_/ \_\____/____|
         | |
         |_|

  OpenX32 - The OpenSource Operating System for the Behringer X32 Audio Mixing Console
  Copyright 2025-2026 OpenMixerProject
  https://github.com/OpenMixerProject/OpenX32

  This program is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License
  version 3 as published by the Free Software Foundation.

  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.
*/

#include "audio.h"
#include "audio_io.h"
#include "fx.h"
#include "openaudiodsp/dynamics.h"
#include "openaudiodsp/eq.h"
#include "openaudiodsp/fader.h"
#include "openaudiodsp/mixmatrix.h"

#if (SAMPLES_IN_BUFFER != OPENAUDIODSP_DYNAMICS_BLOCK_SAMPLES) || \
    (SAMPLES_IN_BUFFER != OPENAUDIODSP_EQ_BLOCK_SAMPLES) || \
    (SAMPLES_IN_BUFFER != OPENAUDIODSP_FADER_BLOCK_SAMPLES) || \
    (SAMPLES_IN_BUFFER != OPENAUDIODSP_MIXMATRIX_BLOCK_SAMPLES)
#error "All processing kernels must use the target's audio block size"
#endif

#if ((MIXBUS_SEND_SOURCES % 2) != 0) || ((MATRIX_SEND_SOURCES % 2) != 0) || ((MAIN_SEND_SOURCES % 2) != 0)
#error "the mix matrix kernels need an even number of sources"
#endif

#if DEBUG_COUNT_CYCLES_DETAIL
#include <cycle_count.h>
#endif

/*
	Used Audio-Mapping:
	========================
	SPORT0A   -> TDM OUT0
	SPORT0B   -> TDM OUT1
	SPORT2A   -> TDM OUT2
	SPORT2B   -> TDM OUT3
	SPORT4A   -> TDM OUTAUX
	SPORT4B   -> TDM FX OUT0 DSP2
	SPORT6A   -> TDM FX OUT1 DSP2
	SPORT6B   -> TDM REC OUT DSP2

	TDM IN0   -> SPORT1A
	TDM IN1   -> SPORT1B
	TDM IN2   -> SPORT3A
	TDM IN3   -> SPORT3B
	TDM INAUX -> SPORT5A
	TDM FX IN0-> SPORT5B
	TDM FX IN1-> SPORT7A
	TDM PLAY IN-> SPORT7B

	Signal flow of one block (cyclemap[] index in brackets)
	========================================================

	  FPGA (40 ch, int32)      DSP2 (24 ch, float)
	          |                        |
	     [1] receive: deinterleave TDM, int -> float, trim         -> TAP_INPUT
	          |
	     [2] input routing + input delay (SDRAM only if delay > 0)  -> TAP_PRE_EQ
	     [3] lowcut 6-24 dB/oct (40 ch)
	     [4] gate (32 ch)
	     [5] 4-band EQ (40 ch + 8 FX returns)                        -> TAP_POST_EQ
	     [6] compressor (32 ch)                                      -> TAP_PRE_FADER
	     [7] channel fader (48 ch)                                   -> TAP_POST_FADER
	          |
	    [18] mix busses: sum of 48 channels (individual taps)        -> TAP_INPUT
	    [19] bus strip: 6-band EQ -> compressor -> fader             -> TAP_PRE_EQ ... TAP_POST_FADER
	     [9] main L/R/Sub: sum of 48 channels + 16 mix busses (post fader)
	    [10] bus strip of the main bus
	    [12] 6 matrices: sum of 16 mix busses + main L/R/Sub (individual taps), bus strip
	    [13] monitoring / solo
	    [14] output routing + output delay, interleave TDM           -> FPGA / DSP2
	    [15] VU-meter values for the SPI
*/

#pragma optimize_for_speed  // global switch for this file (the project default is "smallest code")

// =====================================================================================
// global state
// =====================================================================================

volatile bool audioReady = false;
volatile bool audioProcess = false;
volatile bool audioGlitchDetected = false;

sDsp1 dsp;
sDsp1Settings dsp_settings;

// Coefficients and send-gains in program memory (see dsp1.h): dual memory access
#pragma align 8
float pm peqCoeffs_4BD_EQ[CHANNELS_WITH_4BD_EQ][5 * EQ_4BD_BANDS];
#pragma align 8
float pm peqCoeffs_6BD_EQ[CHANNELS_WITH_6BD_EQ][5 * EQ_6BD_BANDS];
#pragma align 8
float pm mixbusSendVolume[MAX_MIXBUS][MIXBUS_SEND_SOURCES];
#if FEATURE_LOWCUT_SLOPES == 1
#pragma align 8
float pm lowcutCoeffs[CHANNELS_WITH_LOWCUT][10];
#endif
#if DEBUG_DISABLE_MATRIX == 0
#pragma align 8
float pm matrixSendVolume[MAX_MATRIX][MATRIX_SEND_SOURCES];
#endif
#pragma align 8
float pm mainSendVolume[MAX_MAIN][MAIN_SEND_SOURCES];

// all audio of one block: audioBuffer[TAPPOINT][CHANNEL][SAMPLE]
#pragma align 8 // align for 2 floats (SIMD)
float audioBuffer[TAP_COUNT][DSP_BUF_CHANNELS][SAMPLES_IN_BUFFER];
const float* audioBufferBusSource[MAX_MIXBUS][MAX_CHAN_FPGA + MAX_DSP2_FXRETURN]; // directs to the desired tappoint of each channel
#if DEBUG_DISABLE_MATRIX == 0
const float* audioBufferMatrixSource[MAX_MATRIX][MATRIX_SEND_SOURCES]; // directs to the desired tappoint of each bus
#endif
const float* audioBufferInsertSource[DSP_BUF_CHANNELS]; // directs to the desired source for insert-point

// Row DSP_BUF_IDX_OFF of TAP_INPUT is never written, so it always contains silence.
// Unused routings point to it instead of NULL.
#define AUDIO_SILENCE (&audioBuffer[TAP_INPUT][DSP_BUF_IDX_OFF][0])

// Delay lines in the external SDRAM: 40 input delay lines followed by 40 output delay lines.
// (A host test can redirect them into a normal array by defining AUDIO_DELAYLINE_MEMORY.)
#ifndef AUDIO_DELAYLINE_MEMORY
#define AUDIO_DELAYLINE_MEMORY ((float*)SDRAM_AUDIO_START)
#endif
#define delayLineInput  ((float (*)[SAMPLES_IN_DELAYLINE])(AUDIO_DELAYLINE_MEMORY))
#define delayLineOutput ((float (*)[SAMPLES_IN_DELAYLINE])(AUDIO_DELAYLINE_MEMORY + (MAX_CHAN_FPGA * SAMPLES_IN_DELAYLINE)))

// write position in all delay lines (always a multiple of SAMPLES_IN_BUFFER)
static int delayLineHead;

// delayed output samples that are read from the SDRAM
#pragma align 8
static float delayOutputBuffer[MAX_CHAN_FPGA][SAMPLES_IN_BUFFER];

// the samples that are sent to the FPGA: either the routed source or the delayed signal
static const float* fpgaOutputPtr[MAX_CHAN_FPGA];

// =====================================================================================
// small helpers for one block of samples
// =====================================================================================

// dst and src may be identical (e.g. if a channel is routed to itself)
static inline void copyBlock(float* dst, const float* src)
{
	#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER, 2)
	#pragma vector_for
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		dst[s] = src[s];
	}
}

// copies consecutive rows, one cycle per word (memcpy() needs four)
static void copyRows(float dst[][SAMPLES_IN_BUFFER], float src[][SAMPLES_IN_BUFFER], int rows)
{
	const float* restrict s = &src[0][0];
	float* restrict d = &dst[0][0];
	const int count = rows * SAMPLES_IN_BUFFER;

	#pragma loop_count(8, 1024, 8)
	#pragma vector_for
	for (int i = 0; i < count; i++) {
		d[i] = s[i];
	}
}

static inline void clearBlock(float* dst)
{
	#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER, 2)
	#pragma vector_for
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		dst[s] = 0.0f;
	}
}

// acc += src
static inline void addBlock(float* restrict acc, const float* restrict src)
{
	#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER, 2)
	#pragma vector_for
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		acc[s] += src[s];
	}
}

// dst = gain * src (dst and src may be identical)
static inline void scaleBlock(float* dst, const float* src, float gain)
{
	#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER, 2)
	#pragma vector_for
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		dst[s] = gain * src[s];
	}
}

// SHARC SIMD accesses to SDRAM transfer only the PEx word. Keep every copy scalar.
#pragma inline
static void sdramCopy(float* restrict dst, const float* restrict src, int count)
{
	#pragma no_vectorization
	for (int i = 0; i < count; ++i) {
		dst[i] = src[i];
	}
}

// Sets all sections of a biquad_trans() coefficient set to "pass through" (a0 = 1).
// Layout: two sections are interleaved (a0 a0 a1 a1 a2 a2 -b1 -b1 -b2 -b2),
// an odd last section is stored as a0 a1 a2 -b1 -b2.
static void eqSetPassThrough(float pm coeffs[], int bands)
{
	for (int i = 0; i < (5 * bands); i++) {
		coeffs[i] = 0.0f;
	}
	for (int pair = 0; pair < (bands / 2); pair++) {
		coeffs[pair * 10 + 0] = 1.0f; // a0 of the even section
		coeffs[pair * 10 + 1] = 1.0f; // a0 of the odd section
	}
	if (bands % 2) {
		coeffs[(bands - 1) * 5] = 1.0f; // a0 of the last (single) section
	}
}

void audioResetEq4(int channel)
{
	eqSetPassThrough(&peqCoeffs_4BD_EQ[channel][0], EQ_4BD_BANDS);
	memset(&dsp.peqStates_4BD_EQ[channel][0], 0, sizeof(dsp.peqStates_4BD_EQ[0]));
}

void audioResetEq6(int bus)
{
	eqSetPassThrough(&peqCoeffs_6BD_EQ[bus][0], EQ_6BD_BANDS);
	memset(&dsp.peqStates_6BD_EQ[bus][0], 0, sizeof(dsp.peqStates_6BD_EQ[0]));
}

// =====================================================================================
// initialization
// =====================================================================================

// Source of a channel/bus fader while its insert is switched off: the own signal.
// FX-inserts, DSP2-AUX, monitor and talkback have no channel strip, so only TAP_INPUT is valid there.
const float* audioInsertOffSource(int row)
{
	bool hasNoStrip =
		((row >= DSP_BUF_IDX_DSP2_FXINS) && (row < (DSP_BUF_IDX_DSP2_FXINS + MAX_DSP2_FXINSERT))) ||
		(row >= DSP_BUF_IDX_DSP2_AUX);
	return &audioBuffer[hasNoStrip ? TAP_INPUT : TAP_PRE_FADER][row][0];
}

// Key source of a gate while no other signal is selected: the own channel
const float* audioGateKeyOffSource(int channel)
{
	return &audioBuffer[TAP_PRE_EQ][DSP_BUF_IDX_DSPCHANNEL + channel][0];
}

void audioInit(void) {
	dsp.monitorChannelTapPoint = TAP_PRE_FADER;
	dsp.monitorMatrixTapPoint = TAP_PRE_FADER;
	dsp.monitorMainTapPoint = TAP_POST_FADER;
	dsp.monitorVolume = 1.0f;

	// input channels: trim 1.0, gates open, compressors without gain reduction
	for (int ch = 0; ch < MAX_CHAN_FPGA; ch++) {
		dsp.trim[ch] = 1.0f;
		dsp.inputSourcePtr[ch] = AUDIO_SILENCE; // until the routing is set via SPI
		dsp.inputDelay[ch].delaySamples = 0;
		dsp.inputDelay[ch].validSamples = 0;
		dsp.outputDelay[ch].delaySamples = 0;
		dsp.outputDelay[ch].validSamples = 0;
		fpgaOutputPtr[ch] = AUDIO_SILENCE;
	}
	for (int ch = 0; ch < (MAX_CHAN_FPGA + MAX_CHAN_DSP2); ch++) {
		dsp.outputSourcePtr[ch] = AUDIO_SILENCE;
	}
	for (int ch = 0; ch < CHANNELS_WITH_LOWCUT; ch++) {
		dsp.lowcutEnable[ch] = false;
		#if FEATURE_LOWCUT_SLOPES == 1
		eqSetPassThrough(&lowcutCoeffs[ch][0], 2);
		#endif
	}
	dynamicsInit(dsp.gate, dsp.gateEnable, MAX_CHAN_FULLFEATURED);
	dynamicsInit(dsp.compressor, dsp.compressorEnable, MAX_CHAN_FULLFEATURED);
	#if FEATURE_GATE_KEYSOURCE == 1
	for (int ch = 0; ch < MAX_CHAN_FULLFEATURED; ch++) {
		dsp.gateKeySource[ch] = audioGateKeyOffSource(ch);
	}
	#endif
	for (int ch = 0; ch < CHANNELS_WITH_4BD_EQ; ch++) {
		dsp.eqActive[ch] = false;
		audioResetEq4(ch);
	}

	// busses: EQ and compressor are switched off
	for (int bus = 0; bus < CHANNELS_WITH_6BD_EQ; bus++) {
		dsp.busEqActive[bus] = false;
		audioResetEq6(bus);
	}
	dynamicsInit(dsp.busCompressor, dsp.busCompressorEnable, 2 * BUS_COMPRESSOR_PAIRS);
	dynamicsSetLink(dsp.busCompressor, BUS_INDEX_MAIN, true); // main left and right are always a stereo pair

	#if DEBUG_DISABLE_MATRIX == 0
	for (int m = 0; m < MAX_MATRIX; m++) {
		dsp.matrixVolumeSet[m] = 1.0f;
		for (int i = 0; i < MATRIX_SEND_SOURCES; i++) {
			// all sends are post fader and switched off
			matrixSendVolume[m][i] = 0.0f;
			audioBufferMatrixSource[m][i] = AUDIO_SILENCE;
			if (i < MAX_MIXBUS) {
				audioBufferMatrixSource[m][i] = &audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_MIXBUS + i][0];
			} else if (i < (MAX_MIXBUS + MAX_MAIN)) {
				audioBufferMatrixSource[m][i] = &audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_MAINLEFT + (i - MAX_MIXBUS)][0];
			}
		}
	}
	#endif

	for (int mixbus = 0; mixbus < MAX_MIXBUS; mixbus++) {
		for (int ch = 0; ch < (MAX_CHAN_FPGA + MAX_DSP2_FXRETURN); ch++) {
			// direct all audio-sources to post-fader as default-setting
			audioBufferBusSource[mixbus][ch] = &audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_DSPCHANNEL + ch][0];
		}
	}
	for (int ch = 0; ch < DSP_BUF_CHANNELS; ch++) {
		// all inserts are switched off as default-setting
		audioBufferInsertSource[ch] = audioInsertOffSource(ch);
	}

	delayLineHead = 0;
}

// smoothes the volume of the faders for a nice user-experience. Called once per block.
// out = (volumeSet - volume) * coeff + volume
void audioSmoothVolume(void) {
	faderSmoothGains(dsp.channelVolume, dsp.channelVolumeSet,
		CHANNELS_WITH_FADER + MAX_MIXBUS, audioVolumeSmootherCoeff);
	faderSmoothGains(dsp.mainVolume, dsp.mainVolumeSet, MAX_MAIN, audioVolumeSmootherCoeff);
	#if DEBUG_DISABLE_MATRIX == 0
	faderSmoothGains(dsp.matrixVolume, dsp.matrixVolumeSet, MAX_MATRIX, audioVolumeSmootherCoeff);
	#endif
}

// =====================================================================================
// [1] receive: TDM8 streams -> channel rows in TAP_INPUT
// =====================================================================================
//
// One TDM8 block in the DMA buffer is "frame interleaved":
//   ch0 ch1 ch2 ... ch7 | ch0 ch1 ... ch7 | ...    (sample 0 | sample 1 | ...)
// Eight destination pointers are used, so every sample is read once and the
// loop only runs SAMPLES_IN_BUFFER times per TDM stream (low loop overhead).

static void audioReceiveBlock(int bufferOffset)
{
	// FPGA: signed 32-bit PCM -> float, multiplied with the software trim
	for (int tdm = 0; tdm < TDM_INPUTS_FPGA; tdm++) {
		const int* restrict src = &audioRxBuf[(BUFFER_COUNT * BUFFER_SIZE * tdm) + bufferOffset];
		int ch = tdm * CHANNELS_PER_TDM;

		float* restrict d0 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + ch + 0][0];
		float* restrict d1 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + ch + 1][0];
		float* restrict d2 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + ch + 2][0];
		float* restrict d3 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + ch + 3][0];
		float* restrict d4 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + ch + 4][0];
		float* restrict d5 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + ch + 5][0];
		float* restrict d6 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + ch + 6][0];
		float* restrict d7 = &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSPCHANNEL + ch + 7][0];

		// load the trims once into registers (instead of reading them for every sample)
		const float t0 = dsp.trim[ch + 0], t1 = dsp.trim[ch + 1], t2 = dsp.trim[ch + 2], t3 = dsp.trim[ch + 3];
		const float t4 = dsp.trim[ch + 4], t5 = dsp.trim[ch + 5], t6 = dsp.trim[ch + 6], t7 = dsp.trim[ch + 7];

		#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER, 2)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			d0[s] = (float)src[0] * t0;
			d1[s] = (float)src[1] * t1;
			d2[s] = (float)src[2] * t2;
			d3[s] = (float)src[3] * t3;
			d4[s] = (float)src[4] * t4;
			d5[s] = (float)src[5] * t5;
			d6[s] = (float)src[6] * t6;
			d7[s] = (float)src[7] * t7;
			src += CHANNELS_PER_TDM; // next TDM frame = next sample
		}
	}

	// DSP2: the TDM words already contain float bit patterns (no conversion)
	static const int dsp2Row[TDM_INPUTS_DSP2] = {
		DSP_BUF_IDX_DSP2_FXRET,
		DSP_BUF_IDX_DSP2_FXINS,
		DSP_BUF_IDX_DSP2_AUX
	};

	for (int tdm = 0; tdm < TDM_INPUTS_DSP2; tdm++) {
		const float* restrict src = (const float*)&audioRxBuf[(BUFFER_COUNT * BUFFER_SIZE * (TDM_INPUTS_FPGA + tdm)) + bufferOffset];
		int row = dsp2Row[tdm];

		float* restrict d0 = &audioBuffer[TAP_INPUT][row + 0][0];
		float* restrict d1 = &audioBuffer[TAP_INPUT][row + 1][0];
		float* restrict d2 = &audioBuffer[TAP_INPUT][row + 2][0];
		float* restrict d3 = &audioBuffer[TAP_INPUT][row + 3][0];
		float* restrict d4 = &audioBuffer[TAP_INPUT][row + 4][0];
		float* restrict d5 = &audioBuffer[TAP_INPUT][row + 5][0];
		float* restrict d6 = &audioBuffer[TAP_INPUT][row + 6][0];
		float* restrict d7 = &audioBuffer[TAP_INPUT][row + 7][0];

		#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER, 2)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			d0[s] = src[0];
			d1[s] = src[1];
			d2[s] = src[2];
			d3[s] = src[3];
			d4[s] = src[4];
			d5[s] = src[5];
			d6[s] = src[6];
			d7[s] = src[7];
			src += CHANNELS_PER_TDM;
		}
	}
}

// =====================================================================================
// [2] input routing and input delay -> TAP_PRE_EQ
// =====================================================================================

// Writes one block into a delay line and reads the block that is "delaySamples" older.
// The SDRAM is only accessed by channels that really use a delay: the core has to wait
// for every read from the external memory, so this is one of the most expensive operations.
static void delayLineProcess(float* line, sDelayLine* state, const float* src, float* dst)
{
	const int delay = state->delaySamples;

	// write the new block at the head position (a block never wraps around, see defines.h)
	sdramCopy(&line[delayLineHead], src, SAMPLES_IN_BUFFER);
	if (state->validSamples < SAMPLES_IN_DELAYLINE) {
		state->validSamples += SAMPLES_IN_BUFFER;
	}

	// Warm-up: the delay line is not written while the delay is off. After switching it on,
	// only the last "validSamples" samples of the line contain the signal of this channel.
	// Older positions would return old data, so silence is output for them instead
	// (exactly what a delay line that was cleared when switching it on would return).
	int missing = (delay + SAMPLES_IN_BUFFER) - state->validSamples;
	if (missing >= SAMPLES_IN_BUFFER) {
		clearBlock(dst);
		return;
	}
	int first = 0; // first sample of this block that is read from the delay line
	if (missing > 0) {
		for (int s = 0; s < missing; s++) {
			dst[s] = 0.0f;
		}
		first = missing;
	}

	// read the samples that were written "delay" samples ago (may wrap around)
	int readPos = delayLineHead - delay + first;
	if (readPos < 0) {
		readPos += SAMPLES_IN_DELAYLINE;
	}
	int count = SAMPLES_IN_BUFFER - first;
	int samplesUntilWrap = SAMPLES_IN_DELAYLINE - readPos;
	if (samplesUntilWrap >= count) {
		sdramCopy(&dst[first], &line[readPos], count);
	} else {
		sdramCopy(&dst[first], &line[readPos], samplesUntilWrap);
		sdramCopy(&dst[first + samplesUntilWrap], &line[0], count - samplesUntilWrap);
	}
}

static void audioInputRouting(void)
{
	for (int ch = 0; ch < MAX_CHAN_FPGA; ch++) {
		const float* src = dsp.inputSourcePtr[ch];
		float* dst = &audioBuffer[TAP_PRE_EQ][DSP_BUF_IDX_DSPCHANNEL + ch][0];
		sDelayLine* delay = &dsp.inputDelay[ch];

		if (delay->delaySamples == 0) {
			delay->validSamples = 0; // delay line is unused: next activation starts with a warm-up
			copyBlock(dst, src);
		} else {
			delayLineProcess(delayLineInput[ch], delay, src, dst);
		}
	}

	// FX returns have no routing and no delay: TAP_PRE_EQ = TAP_INPUT
	copyRows(&audioBuffer[TAP_PRE_EQ][DSP_BUF_IDX_DSP2_FXRET], &audioBuffer[TAP_INPUT][DSP_BUF_IDX_DSP2_FXRET], MAX_DSP2_FXRETURN);
}

// =====================================================================================
// [3]..[7] channel strip
// =====================================================================================

// [3] lowcut (in place on TAP_PRE_EQ)
static void audioLowcut(void)
{
	#if FEATURE_LOWCUT_SLOPES == 1
	// two biquads per channel: OMC calculates coefficients for 6, 12, 18 or 24 dB per octave
	eqProcessBatch(&audioBuffer[TAP_PRE_EQ][DSP_BUF_IDX_DSPCHANNEL], dsp.lowcutEnable,
		&lowcutCoeffs[0][0], &dsp.lowcutStates[0][0], CHANNELS_WITH_LOWCUT, 2);
	#else
	// single-pole lowcut: output = coeff * (zoutput + input - zinput)
	for (int ch = 0; ch < CHANNELS_WITH_LOWCUT; ch++) {
		if (!dsp.lowcutEnable[ch]) {
			continue;
		}

		float* restrict buf = &audioBuffer[TAP_PRE_EQ][DSP_BUF_IDX_DSPCHANNEL + ch][0];
		float coeff  = dsp.lowcutCoeff[ch];
		float zinput = dsp.lowcutStatesInput[ch];
		float zout   = dsp.lowcutStatesOutput[ch];

		#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER, 2)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			float in  = buf[s];
			float out = coeff * (zout + in - zinput);
			buf[s]    = out;
			zinput    = in;
			zout      = out;
		}

		dsp.lowcutStatesInput[ch]  = zinput;
		dsp.lowcutStatesOutput[ch] = zout;
	}
	#endif
}

// [4] noise gate of the 32 input channels (in place on TAP_PRE_EQ)
static void audioGate(void)
{
	float (*samples)[SAMPLES_IN_BUFFER] = &audioBuffer[TAP_PRE_EQ][DSP_BUF_IDX_DSPCHANNEL];
	#if FEATURE_GATE_KEYSOURCE == 1
	dynamicsProcess(samples, samples, dsp.gateKeySource, dsp.gate, dsp.gateEnable, MAX_CHAN_FULLFEATURED / 2);
	#else
	dynamicsProcess(samples, samples, NULL, dsp.gate, dsp.gateEnable, MAX_CHAN_FULLFEATURED / 2);
	#endif
}

// [5] 4-band EQ: TAP_POST_EQ = TAP_PRE_EQ, then the active EQs filter in place (biquad_trans)
static void audioChannelEq(void)
{
	copyRows(&audioBuffer[TAP_POST_EQ][DSP_BUF_IDX_DSPCHANNEL], &audioBuffer[TAP_PRE_EQ][DSP_BUF_IDX_DSPCHANNEL], CHANNELS_WITH_4BD_EQ);

	eqProcessBatch(&audioBuffer[TAP_POST_EQ][DSP_BUF_IDX_DSPCHANNEL], dsp.eqActive,
		&peqCoeffs_4BD_EQ[0][0], &dsp.peqStates_4BD_EQ[0][0], CHANNELS_WITH_4BD_EQ, EQ_4BD_BANDS);
}

// [6] compressor of the 32 input channels: TAP_POST_EQ -> TAP_PRE_FADER
static void audioChannelDynamics(void)
{
	dynamicsProcess(&audioBuffer[TAP_POST_EQ][DSP_BUF_IDX_DSPCHANNEL],
		&audioBuffer[TAP_PRE_FADER][DSP_BUF_IDX_DSPCHANNEL],
		NULL, dsp.compressor, dsp.compressorEnable, MAX_CHAN_FULLFEATURED / 2);

	// channels without dynamics (AUX channels and FX returns): TAP_PRE_FADER = TAP_POST_EQ
	const int first = DSP_BUF_IDX_DSPCHANNEL + MAX_CHAN_FULLFEATURED;
	copyRows(&audioBuffer[TAP_PRE_FADER][first], &audioBuffer[TAP_POST_EQ][first], CHANNELS_WITH_FADER - MAX_CHAN_FULLFEATURED);
}

// [7] channel fader of all 48 channels: TAP_PRE_FADER -> TAP_POST_FADER
static void audioChannelFader(void)
{
	faderProcessBatch(&audioBufferInsertSource[DSP_BUF_IDX_DSPCHANNEL],
		&audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_DSPCHANNEL],
		dsp.channelVolume, CHANNELS_WITH_FADER);
}

// =====================================================================================
// busses: mix busses, main and matrices
// =====================================================================================

// Copies the sum of "count" busses from TAP_INPUT to all taps from TAP_PRE_EQ up to "lastTap",
// so that every tappoint of a bus contains valid audio even if a processing stage is not used.
static void busCopyInputToTaps(int firstRow, int count, int lastTap)
{
	for (int tap = TAP_PRE_EQ; tap <= lastTap; tap++) {
		copyRows(&audioBuffer[tap][firstRow], &audioBuffer[TAP_INPUT][firstRow], count);
	}
}

// Bus channel strip for "count" busses starting at audioBuffer row "firstRow":
//   TAP_INPUT (sum) -> 6-band EQ -> TAP_POST_EQ -> compressor -> TAP_PRE_FADER -> fader -> TAP_POST_FADER
// busIndex selects the EQ/compressor settings (BUS_INDEX_MIXBUS, _MATRIX or _MAIN).
static void busStripProcess(int firstRow, int count, int busIndex, const float volumes[])
{
	#if BUS_PROCESSING == 1
		// A bus has no input processing: TAP_PRE_EQ = TAP_POST_EQ = sum.
		// TAP_PRE_FADER is always written by the compressor (it copies the signal if it is switched off).
		busCopyInputToTaps(firstRow, count, TAP_POST_EQ);

		eqProcessBatch(&audioBuffer[TAP_POST_EQ][firstRow], &dsp.busEqActive[busIndex],
			&peqCoeffs_6BD_EQ[busIndex][0], &dsp.peqStates_6BD_EQ[busIndex][0], count, EQ_6BD_BANDS);

		// An odd count (main left, right, sub) also calculates the unused partner of the last bus:
		// its compressor is always off and the next row is written by its own bus strip afterwards.
		dynamicsProcess(&audioBuffer[TAP_POST_EQ][firstRow], &audioBuffer[TAP_PRE_FADER][firstRow], NULL,
			&dsp.busCompressor[busIndex / 2], &dsp.busCompressorEnable[busIndex], (count + 1) / 2);

		faderProcessBatch(&audioBufferInsertSource[firstRow], &audioBuffer[TAP_POST_FADER][firstRow], volumes, count);
	#else
		(void)busIndex;

		// no EQ and no compressor: all taps up to the fader contain the sum
		busCopyInputToTaps(firstRow, count, TAP_PRE_FADER);

		faderProcessBatch(&audioBufferInsertSource[firstRow], &audioBuffer[TAP_POST_FADER][firstRow], volumes, count);
	#endif
}

// [18] mix busses: every bus is the sum of all 48 channels multiplied with the send-level.
//      Every send has its own tappoint (audioBufferBusSource). The sum is always written to TAP_INPUT.
static void audioMixbusSum(void)
{
	mixMatrixBusProcess(MAX_MIXBUS, &audioBuffer[TAP_INPUT][DSP_BUF_IDX_MIXBUS],
			MIXBUS_SEND_SOURCES, &audioBufferBusSource[0][0],
			&mixbusSendVolume[0][0], dsp.mixbusActive);
}

// [19] channel strip of the mix busses
static void audioMixbusStrip(void)
{
	busStripProcess(DSP_BUF_IDX_MIXBUS, MAX_MIXBUS, BUS_INDEX_MIXBUS, &dsp.channelVolume[CHANNELS_WITH_FADER]);
}

// [9] main left, right and sub: sum of 48 channels and 16 mix busses (post fader)
//     The rows DSP_BUF_IDX_DSPCHANNEL ... DSP_BUF_IDX_MIXBUS+15 are consecutive in audioBuffer.
static void audioMainSum(void)
{
	mixMatrixMainProcess(&audioBuffer[TAP_INPUT][DSP_BUF_IDX_MAINLEFT],
		&audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_DSPCHANNEL],
		&mainSendVolume[0][0], NULL, MAX_MAIN, MAIN_SEND_SOURCES);
}

// [10] channel strip of the main bus (left, right, sub)
static void audioMainStrip(void)
{
	busStripProcess(DSP_BUF_IDX_MAINLEFT, MAX_MAIN, BUS_INDEX_MAIN, dsp.mainVolume);
}

// [12] matrices: sum of 16 mix busses and main left, right, sub. Every send has its own tappoint.
static void audioMatrix(void)
{
	#if DEBUG_DISABLE_MATRIX == 0
	mixMatrixBusProcess(MAX_MATRIX, &audioBuffer[TAP_INPUT][DSP_BUF_IDX_MATRIX],
			MATRIX_SEND_SOURCES, &audioBufferMatrixSource[0][0],
			&matrixSendVolume[0][0], dsp.matrixActive);

	busStripProcess(DSP_BUF_IDX_MATRIX, MAX_MATRIX, BUS_INDEX_MATRIX, dsp.matrixVolume);
	#endif
}

// =====================================================================================
// [13] monitoring
// =====================================================================================

static void audioMonitor(void)
{
	#if DEBUG_DISABLE_MONITOR == 0
	float* restrict monLeft = &audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_MONLEFT][0];
	float* restrict monRight = &audioBuffer[TAP_POST_FADER][DSP_BUF_IDX_MONRIGHT][0];

	if (dsp.soloActive) {
		// accumulate the soloed channels into MonitorL and copy it to MonitorR
		clearBlock(monLeft);

		for (int ch = 0; ch < (CHANNELS_WITH_FADER + MAX_MIXBUS); ch++) {
			if (dsp.dspChannelSolo[ch]) {
				addBlock(monLeft, &audioBuffer[dsp.monitorChannelTapPoint][DSP_BUF_IDX_DSPCHANNEL + ch][0]);
			}
		}

		if (dsp.mainLrSolo) {
			addBlock(monLeft, &audioBuffer[dsp.monitorMainTapPoint][DSP_BUF_IDX_MAINLEFT][0]);
			addBlock(monLeft, &audioBuffer[dsp.monitorMainTapPoint][DSP_BUF_IDX_MAINRIGHT][0]);
		}

		if (dsp.mainSubSolo) {
			addBlock(monLeft, &audioBuffer[dsp.monitorMainTapPoint][DSP_BUF_IDX_MAINSUB][0]);
		}

		#if DEBUG_DISABLE_MATRIX == 0
		for (int m = 0; m < MAX_MATRIX; m++) {
			if (dsp.matrixSolo[m]) {
				addBlock(monLeft, &audioBuffer[dsp.monitorMatrixTapPoint][DSP_BUF_IDX_MATRIX + m][0]);
			}
		}
		#endif

		scaleBlock(monLeft, monLeft, dsp.monitorVolume);
		copyBlock(monRight, monLeft);
	} else {
		// no soloed channels: put MainL/R to MonitorL/R
		scaleBlock(monLeft, &audioBuffer[dsp.monitorMainTapPoint][DSP_BUF_IDX_MAINLEFT][0], dsp.monitorVolume);
		scaleBlock(monRight, &audioBuffer[dsp.monitorMainTapPoint][DSP_BUF_IDX_MAINRIGHT][0], dsp.monitorVolume);
	}
	#endif
}

// =====================================================================================
// [14] output routing, output delay and transmit: channel rows -> TDM8 streams
// =====================================================================================

static void audioTransmitBlock(int bufferOffset)
{
	// output delay of the 40 FPGA outputs. Without delay the routed buffer is sent directly.
	for (int ch = 0; ch < MAX_CHAN_FPGA; ch++) {
		sDelayLine* delay = &dsp.outputDelay[ch];

		if (delay->delaySamples == 0) {
			delay->validSamples = 0;
			fpgaOutputPtr[ch] = dsp.outputSourcePtr[ch];
		} else {
			delayLineProcess(delayLineOutput[ch], delay, dsp.outputSourcePtr[ch], &delayOutputBuffer[ch][0]);
			fpgaOutputPtr[ch] = &delayOutputBuffer[ch][0];
		}
	}

	// FPGA: float -> signed 32-bit PCM
	for (int tdm = 0; tdm < TDM_INPUTS_FPGA; tdm++) {
		int* restrict dst = &audioTxBuf[(BUFFER_COUNT * BUFFER_SIZE * tdm) + bufferOffset];
		const float* const* src = &fpgaOutputPtr[tdm * CHANNELS_PER_TDM];
		const float* restrict s0 = src[0];
		const float* restrict s1 = src[1];
		const float* restrict s2 = src[2];
		const float* restrict s3 = src[3];
		const float* restrict s4 = src[4];
		const float* restrict s5 = src[5];
		const float* restrict s6 = src[6];
		const float* restrict s7 = src[7];

		#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER, 2)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			dst[0] = (int)s0[s];
			dst[1] = (int)s1[s];
			dst[2] = (int)s2[s];
			dst[3] = (int)s3[s];
			dst[4] = (int)s4[s];
			dst[5] = (int)s5[s];
			dst[6] = (int)s6[s];
			dst[7] = (int)s7[s];
			dst += CHANNELS_PER_TDM;
		}
	}

	// DSP2: float bit patterns (no conversion, no delay)
	for (int tdm = 0; tdm < TDM_INPUTS_DSP2; tdm++) {
		float* restrict dst = (float*)&audioTxBuf[(BUFFER_COUNT * BUFFER_SIZE * (TDM_INPUTS_FPGA + tdm)) + bufferOffset];
		float* const* src = &dsp.outputSourcePtr[MAX_CHAN_FPGA + tdm * CHANNELS_PER_TDM];
		const float* restrict s0 = src[0];
		const float* restrict s1 = src[1];
		const float* restrict s2 = src[2];
		const float* restrict s3 = src[3];
		const float* restrict s4 = src[4];
		const float* restrict s5 = src[5];
		const float* restrict s6 = src[6];
		const float* restrict s7 = src[7];

		#pragma loop_count(SAMPLES_IN_BUFFER, SAMPLES_IN_BUFFER, 2)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			dst[0] = s0[s];
			dst[1] = s1[s];
			dst[2] = s2[s];
			dst[3] = s3[s];
			dst[4] = s4[s];
			dst[5] = s5[s];
			dst[6] = s6[s];
			dst[7] = s7[s];
			dst += CHANNELS_PER_TDM;
		}
	}
}

// =====================================================================================
// processing of one block
// =====================================================================================

#if DEBUG_COUNT_CYCLES_DETAIL
	// runs "call" and stores the needed cycles in cyclemap[index] (read by OMC via SPI)
	#define PROFILE(index, call) do { cycle_t t_; START_CYCLE_COUNT(t_); call; STOP_CYCLE_COUNT(cyclemap[index], t_); } while (0)
#else
	#define PROFILE(index, call) call
#endif

void audioProcessData(void)
{
	audioProcess = true;

	// the ISR toggles bufferSwitch after every received block: use the half the DMA has just filled
	int bufferOffset = bufferSwitch ? 0 : BUFFER_SIZE;

	PROFILE(22, audioSmoothVolume());

	// channels
	PROFILE(1,  audioReceiveBlock(bufferOffset));
	PROFILE(2,  audioInputRouting());
	PROFILE(3,  audioLowcut());
	PROFILE(4,  audioGate());
	PROFILE(5,  audioChannelEq());
	PROFILE(6,  audioChannelDynamics());
	PROFILE(7,  audioChannelFader());

	// busses
	PROFILE(18, audioMixbusSum());
	PROFILE(19, audioMixbusStrip());
	PROFILE(9,  audioMainSum());
	PROFILE(10, audioMainStrip());
	PROFILE(12, audioMatrix());
	PROFILE(13, audioMonitor());

	// outputs
	PROFILE(14, audioTransmitBlock(bufferOffset));
	PROFILE(15, audioIoPublishMeters());

	// all delay lines move on by one block
	delayLineHead += SAMPLES_IN_BUFFER;
	if (delayLineHead >= SAMPLES_IN_DELAYLINE) {
		delayLineHead = 0;
	}

	#if DEBUG_COUNT_CYCLES_DETAIL
	cyclemap[8] = cyclemap[18] + cyclemap[19]; // "Mixbus" in OMC = sum + bus strip
	#endif

	audioProcess = false;
}
