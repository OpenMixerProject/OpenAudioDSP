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
  Copyright 2025 OpenMixerProject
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

#include "binaural.h"
#if USE_RTA == 1
	#include "rta.h"
#endif

/*
	Used Audio-Mapping:
	========================
	SPORT0A   -> TDM FX OUT0
	SPORT0B   -> TDM FX OUT1
	SPORT2A   -> TDM FX PLAY OUT
	SPORT4A   -> I2S MCUREC OUT
	SPORT6A	  -> SPDIF OUT

	TDM FX IN0 -> SPORT1A
	TDM FX IN1 -> SPORT1B
	TDM REC IN -> SPORT3A
	I2S MCUPLAY IN -> SPORT5A
*/

#pragma file_attr("prefersMem=internal") // let the linker know, that all variables should be placed into the internal ram

// the I2S ring buffer must hold one block plus the safety margin of 8 frames (+ rounding)
#if (SAMPLES_IN_BUFFER + 16) > I2S_RING_FRAMES
#error "I2S_RING_FRAMES is too small for SAMPLES_IN_BUFFER"
#endif

volatile int audioReady = 0;
volatile int audioProcessing = 0;
volatile uint32_t audioGlitchCounter = 0;

// internal buffers for audio-samples
float pm audioBuffer[2][MAX_CHAN][SAMPLES_IN_BUFFER]; // audioBuffer[TAPPOINT][CHANNEL][SAMPLE]

// Sine oscillators for the two oscillator channels.
// Instead of calling sin() for every sample, a "phasor" (cos, sin) is rotated by the
// phase increment of one sample: a complex multiplication needs only 4 multiplications.
typedef struct {
	float re;		// cos(phase)
	float im;		// sin(phase) = output
	float stepRe;	// cos(2*pi*f/fs)
	float stepIm;	// sin(2*pi*f/fs)
	float freq;		// frequency the step was calculated for
} sOscillator;

static sOscillator oscillator[2];

static void oscillatorProcess(sOscillator* osc, float freq, float volume, float* out) {
	if (freq != osc->freq) {
		// recalculate the phase increment only when the frequency changes
		float w = 2.0f * M_PI * freq / dsp.samplerate;
		osc->stepRe = cosf(w);
		osc->stepIm = sinf(w);
		osc->freq = freq;
	}

	float re = osc->re;
	float im = osc->im;
	#pragma loop_count(SAMPLES_IN_BUFFER)
	for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
		// rotate the phasor by one sample
		float reNew = re * osc->stepRe - im * osc->stepIm;
		im = re * osc->stepIm + im * osc->stepRe;
		re = reNew;
		out[s] = im * volume;
	}

	// rounding errors would slowly change the amplitude: keep |phasor| = 1
	// (first-order approximation of 1/sqrt(re^2 + im^2), which is close to 1)
	float norm = 1.5f - 0.5f * (re * re + im * im);
	osc->re = re * norm;
	osc->im = im * norm;
}

#pragma optimize_for_space // runs only at startup
void audioInit(void) {
	memset(audioBuffer, 0, sizeof(audioBuffer));

	binauralInit();

	#if USE_RTA == 1
		rtaInit();
	#endif

	oscillator[0].re = 1.0f; // phase 0
	oscillator[1].re = 1.0f;

	dsp.oscillatorFreq[0] = 500;
	dsp.oscillatorFreq[1] = 1000;
	dsp.oscillatorVolume[0] = 0.5f * 2147483647.0f; // 50% ~ -20dBfs
	dsp.oscillatorVolume[1] = dsp.oscillatorVolume[0]; // 50% ~ -20dBfs
}

#pragma optimize_for_speed
void audioProcessData(void) {
	audioProcessing = 1; // set global flag that we are processing now
	audioReady = 0; // clear global flag that audio is not ready anymore

	// the ISR toggles bufferSwitch after every received block: use the half the DMA has just filled
	int audioBufferOffset = bufferSwitch ? 0 : BUFFER_SIZE;

	//  ____        _          ___                   _
	// |  _ \  __ _| |_ __ _  |_ _|_ __  _ __  _   _| |_
	// | | | |/ _` | __/ _` |  | || '_ \| '_ \| | | | __|
	// | |_| | (_| | || (_| |  | || | | | |_) | |_| | |_
	// |____/ \__,_|\__\__,_| |___|_| |_| .__/ \__,_|\__|
	//                                  |_|
	// copy interleaved DMA input-buffer into channel buffers
	// (the TDM words from DSP1 contain float bit patterns: no conversion)
	// One TDM8 block is frame interleaved: ch0..ch7 of sample 0, ch0..ch7 of sample 1, ...
	// Eight destination pointers read every TDM frame once (low loop overhead).
	#pragma loop_count(TDM_INPUTS)
	for (int i_tdm = 0; i_tdm < TDM_INPUTS; i_tdm++) {
		const float* src = (const float*)&audioRxBuf[(BUFFER_COUNT * BUFFER_SIZE * i_tdm) + audioBufferOffset];
		float* d0 = &audioBuffer[TAP_INPUT][i_tdm * CHANNELS_PER_TDM + 0][0];
		float* d1 = &audioBuffer[TAP_INPUT][i_tdm * CHANNELS_PER_TDM + 1][0];
		float* d2 = &audioBuffer[TAP_INPUT][i_tdm * CHANNELS_PER_TDM + 2][0];
		float* d3 = &audioBuffer[TAP_INPUT][i_tdm * CHANNELS_PER_TDM + 3][0];
		float* d4 = &audioBuffer[TAP_INPUT][i_tdm * CHANNELS_PER_TDM + 4][0];
		float* d5 = &audioBuffer[TAP_INPUT][i_tdm * CHANNELS_PER_TDM + 5][0];
		float* d6 = &audioBuffer[TAP_INPUT][i_tdm * CHANNELS_PER_TDM + 6][0];
		float* d7 = &audioBuffer[TAP_INPUT][i_tdm * CHANNELS_PER_TDM + 7][0];

		#pragma loop_count(SAMPLES_IN_BUFFER)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			d0[s] = src[0];
			d1[s] = src[1];
			d2[s] = src[2];
			d3[s] = src[3];
			d4[s] = src[4];
			d5[s] = src[5];
			d6[s] = src[6];
			d7[s] = src[7];
			src += CHANNELS_PER_TDM; // next TDM frame = next sample
		}
	}

	// copy interleaved DMA input-buffer from i.MX253 input channel buffers
	// The I2S stream is read relative to the current DMA position: round it to 8 frames
	// and read the SAMPLES_IN_BUFFER frames that end 8 frames before it (safety margin).
	int i2sWrite = audioIoLinuxRxFrame(); // frame the DMA writes next
	int i2sFrame = ((i2sWrite + 4) & ~7) - SAMPLES_IN_BUFFER - 8;
	#pragma loop_count(2)
	for (int i_ch = 0; i_ch < 2; i_ch++) {
		float* dst = &audioBuffer[TAP_OUTPUT][DSP_BUF_IDX_IMXIN_LEFT + i_ch][0];

		#pragma loop_count(SAMPLES_IN_BUFFER)
		for (int s = 0; s < SAMPLES_IN_BUFFER; s++) {
			int frame = (i2sFrame + s) & (I2S_RING_FRAMES - 1);
			dst[s] = (float)(*(int*)&audioLinuxRxBuf[frame * 2 + i_ch]);
		}
	}


	// reset SPDIF-read-pointer to zero as we have new data in the buffer
	audioIoBeginBlock();

	// ========================================================

	// channels 1-16 -> stereo signal for headphones
	binauralProcess(&audioBuffer[TAP_INPUT][DSP_BUF_IDX_SOURCES][0],
			&audioBuffer[TAP_OUTPUT][DSP_BUF_IDX_BINAURAL_LEFT][0],
			&audioBuffer[TAP_OUTPUT][DSP_BUF_IDX_BINAURAL_RIGHT][0]);

	// Channels 9-16 are the inserts of DSP1 (FX 5-8), the main bus uses FX 8 by default. They are
	// returned unchanged, otherwise the main bus would be silent
	memcpy(&audioBuffer[TAP_OUTPUT][8][0], &audioBuffer[TAP_INPUT][8][0], 8 * SAMPLES_IN_BUFFER * sizeof(float));

	#if USE_RTA == 1
		// process the RTA that will be displayed in Meter-Tab of OMC
		rtaProcess(&audioBuffer[TAP_INPUT][DSP_BUF_IDX_RTA_SOURCE][0]);
	#endif

	// create sinewave-audio on both oscillator-channels (rotating phasor, no sin() per sample)
	oscillatorProcess(&oscillator[0], dsp.oscillatorFreq[0], dsp.oscillatorVolume[0], &audioBuffer[TAP_OUTPUT][DSP_BUF_IDX_OSC_LEFT][0]);
	oscillatorProcess(&oscillator[1], dsp.oscillatorFreq[1], dsp.oscillatorVolume[1], &audioBuffer[TAP_OUTPUT][DSP_BUF_IDX_OSC_RIGHT][0]);

	// ========================================================

	//    ___        _               _
	//   / _ \ _   _| |_ _ __  _   _| |_
	//  | | | | | | | __| '_ \| | | | __|
	//  | |_| | |_| | |_| |_) | |_| | |_
	//   \___/ \__,_|\__| .__/ \__,_|\__|
	//                  |_|
	// copy channel buffers to interleaved output-buffer (float bit patterns for DSP1)
	#pragma loop_count(TDM_INPUTS)
	for (int i_tdm = 0; i_tdm < TDM_INPUTS; i_tdm++) {
		float* dst = (float*)&audioTxBuf[(BUFFER_COUNT * BUFFER_SIZE * i_tdm) + audioBufferOffset];
		const float* s0 = &audioBuffer[TAP_OUTPUT][i_tdm * CHANNELS_PER_TDM + 0][0];
		const float* s1 = &audioBuffer[TAP_OUTPUT][i_tdm * CHANNELS_PER_TDM + 1][0];
		const float* s2 = &audioBuffer[TAP_OUTPUT][i_tdm * CHANNELS_PER_TDM + 2][0];
		const float* s3 = &audioBuffer[TAP_OUTPUT][i_tdm * CHANNELS_PER_TDM + 3][0];
		const float* s4 = &audioBuffer[TAP_OUTPUT][i_tdm * CHANNELS_PER_TDM + 4][0];
		const float* s5 = &audioBuffer[TAP_OUTPUT][i_tdm * CHANNELS_PER_TDM + 5][0];
		const float* s6 = &audioBuffer[TAP_OUTPUT][i_tdm * CHANNELS_PER_TDM + 6][0];
		const float* s7 = &audioBuffer[TAP_OUTPUT][i_tdm * CHANNELS_PER_TDM + 7][0];

		#pragma loop_count(SAMPLES_IN_BUFFER)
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

	audioProcessing = 0; // clear global flag that processing is done
}
