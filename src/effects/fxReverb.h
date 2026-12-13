#ifndef __FXREVERB_H_
#define __FXREVERB_H_

#include "fxBase.h"

#define FX_REVERB_INT_CHAN			8	// must be a power of 2, so 2, 4, 8, .... Code has optimized function for 8 parallel channels at the moment
#define FX_REVERB_DIFFUSION_STEPS	4	// 1,2,3,4,...
#define FX_REVERB_AVERAGE_OUTPUT	1	// 0=take fxOut as left/right directly, 1=mixdown multichannel-fxOut to stereo
#define FX_REVERB_ALTERNATIVE_RND	0	// 0=use internal rand() function, 1=use bitshifting chaos (alternative sounds more metallic... not a good choice :-) )
#define FX_REVERB_ALTERNATIVE_POW	0	// 0=use internal powf() function, 1=use approximation (approximation seems to be slower compared to internal powf())
#define FX_REVERB_SET_PARAMETERS	0	// 0=only rxData() (parameters pre-calculated by x32ctrl), 1=also compile the human-friendly setParameters() (costs program-memory)

// Memory-demand of the 8-channel Reverb @ 48kHz (SHARC: sizeof(float) = 1, _memoryAddress counts 32-bit words):
//
//                      original layout                  memory-optimized layout (since 2026-12)
// 1 Diffusion-Step:	~722 Words/ms -> 625ms = 451k Words   ~578 Words/ms -> 780ms
// 2 Diffusion-Steps:	~818 Words/ms -> 550ms = 450k Words   ~632 Words/ms -> 711ms
// 3 Diffusion-Steps:	~866 Words/ms -> 500ms = 433k Words   ~659 Words/ms -> 656ms
// 4 Diffusion-Steps:	~890 Words/ms -> 475ms = 423k Words   ~673 Words/ms -> 628ms
//
// The maximum room-sizes are chosen so that the reverb does not need more memory than the original implementation
// (this memory-area is proven to work on the X32). Larger values (e.g. 681ms = 458k Words) produced a metallic sound,
// as with the current slot-addressing (SDRAM_AUDIO_START = 0x04200000, slot-distance = SDRAM_AUDIO_SIZE_BYTE / 8 Words)
// the effect-slots partly lie beyond the end of the SDRAM (0x043FFFFF).
//
// Memory-optimizations (bit-exact identical sound):
//  1. The first diffusion-step receives only two different signals (inL on even, inR on odd channels).
//     So instead of 8 delay-lines we use only 2 shared input-lines and read them with 8 different tail-offsets.
//  2. Diffusor-channel c of a diffusion-step only uses delays within [range * c/N ... range * (c+1)/N].
//     Each diffusor-line is now sized individually to its maximum delay instead of the full range
//     (on average 4.5/8 of the old size).
// The feedback delay-lines (~80% of the memory) are untouched as they define the sound.
#if FX_REVERB_DIFFUSION_STEPS == 1
	#define FX_REVERB_DELAY_MS_MAX		780
#elif FX_REVERB_DIFFUSION_STEPS == 2
	#define FX_REVERB_DELAY_MS_MAX		711
#elif FX_REVERB_DIFFUSION_STEPS == 3
	#define FX_REVERB_DELAY_MS_MAX		656
#elif FX_REVERB_DIFFUSION_STEPS == 4
	#define FX_REVERB_DELAY_MS_MAX		628
#else
	#define FX_REVERB_DELAY_MS_MAX		DEFINE YOUR MAXIMUM DELAY HERE
#endif
#define FX_REVERB_BUFFER_SIZE 		((SAMPLERATE_MAX * FX_REVERB_DELAY_MS_MAX) / 1000)

// the startup-phase (6000 blocks) has to overwrite the longest feedback-line (< 2 * FX_REVERB_BUFFER_SIZE) completely
#if ((2 * FX_REVERB_BUFFER_SIZE) / SAMPLES_IN_BUFFER) >= 6000
	#error startup-phase of fxReverb is too short for this FX_REVERB_DELAY_MS_MAX
#endif

// some hadamard-scalings for common channel-count
// FX_REVERB_HADAMARD_SCALING = sqrtf(1.0f / FX_REVERB_INT_CHAN)
#if FX_REVERB_INT_CHAN == 2
	#define FX_REVERB_HADAMARD_SCALING	0.7071067811865475244f	// 1 / sqrt(2)
	#define FX_REVERB_INT_CHAN_LOG2		1
#elif FX_REVERB_INT_CHAN == 4
	#define FX_REVERB_HADAMARD_SCALING	0.5f	// 1 / sqrt(4)
	#define FX_REVERB_INT_CHAN_LOG2		2
#elif FX_REVERB_INT_CHAN == 8
	#define FX_REVERB_HADAMARD_SCALING	0.3535533905932737f	// 1 / sqrt(8)
	#define FX_REVERB_INT_CHAN_LOG2		3
#elif FX_REVERB_INT_CHAN == 16
	#define FX_REVERB_HADAMARD_SCALING	0.25f	// 1 / sqrt(16)
	#define FX_REVERB_INT_CHAN_LOG2		4
#else
	#error FX_REVERB_INT_CHAN must be 2, 4, 8 or 16
#endif

typedef struct {
	float* memory;			// first diffusion-step: points to the shared input-line (left/right)
	int memoryLength;		// individual length per diffusor-line
	int head;				// individual head-pointer per diffusor-line
	int delayLineTailOffset; // tail will be calculated relative to head: tail = (head - tailOffset)
} sDiffusor;

typedef struct {
	float* memory;
	int memoryLength;
	int head; // we are using different delay-line-lengths, so we have to use individual head-pointers here
	int tailOffset; // tail will be calculated relative to head: tail = (head - tailOffset)
	float lowPassDelayState;
} sDelay;

class fxReverb : public fx {
    public:
        fxReverb(int fxSlot, float* inBuf[], float* outBuf[], int channelMode);
        ~fxReverb();
		#if FX_REVERB_SET_PARAMETERS == 1
        void setParameters(float roomSizeMs, float rt60, float feedbackLowPassFreq, float dry, float wet); // Size in ms, Reverberation Time to -60dB, Frequency for feedback-loop, dry, wet
		#endif
        void rxData(float data[], int len);
        fxType getType() { return FX_REVERB; };
        void process();
    private:
        float* __restrict _bufIn[2];
        float* __restrict _bufOut[2];

        void calcDiffusors(float roomSizeMs);
        void calcFeedbackDelays(float delaySamplesBase);

        sDiffusor _diffusor[FX_REVERB_DIFFUSION_STEPS][FX_REVERB_INT_CHAN];
        float _diffusorGain[FX_REVERB_DIFFUSION_STEPS][FX_REVERB_INT_CHAN]; // +/- hadamard-scaling (includes the random polarity-flip)

    	sDelay _delay[FX_REVERB_INT_CHAN];
    	float _delayLowPassCoeff;
    	float _feedbackDecayGain;

    	float _dry;
    	float _wet;

		float* _extMem;
		int _extMemSize;
		int _extMemClearPos;

    	// temporary storages
    	float _fxBuf[FX_REVERB_INT_CHAN];
    	float _fxBufOutput[FX_REVERB_INT_CHAN];
};

/*
	// this is a small program to calculate the memory-demand of this Reverb
	#include <stdio.h>
	#include <stdint.h>
	#include <math.h>

	#define SDRAM_AUDIO_WORDS		422915	// memory of the original implementation (proven to work)

	#define FX_REVERB_INT_CHAN          8
	#define FX_REVERB_INT_CHAN_LOG2     3
	#define FX_REVERB_DIFFUSION_STEPS   4
	#define SAMPLERATE_MAX              48000

	#define FX_REVERB_DELAY_MS_MAX		628
	#define FX_REVERB_BUFFER_SIZE 		((SAMPLERATE_MAX * FX_REVERB_DELAY_MS_MAX) / 1000)

	int _memoryUsed = 0;

	int main()
	{
		for (int d = 0; d < FX_REVERB_DIFFUSION_STEPS; d++) {
			if (d == 0) {
				// two shared input-lines (left/right)
				_memoryUsed += 2 * (((FX_REVERB_BUFFER_SIZE + 1) >> 1) + 1);
			}else{
				// individually sized diffusor-lines
				int shift = d + 1 + FX_REVERB_INT_CHAN_LOG2;
				for (int c = 0; c < FX_REVERB_INT_CHAN; c++) {
					_memoryUsed += (((FX_REVERB_BUFFER_SIZE * (c + 1) + (1 << shift) - 1) >> shift) + 1);
				}
			}
		}
		for (int c = 0; c < FX_REVERB_INT_CHAN; c++) {
			_memoryUsed += ((int)(FX_REVERB_BUFFER_SIZE * powf(2.0f, (float)c / (float)FX_REVERB_INT_CHAN)) + 1);
		}

		printf("Used memory       = %d words (sizeof(float) = 1 on SHARC)\n", _memoryUsed);
		printf("Available memory  = %d words\n", SDRAM_AUDIO_WORDS);
		printf("Free memory left  = %d words\n", SDRAM_AUDIO_WORDS - _memoryUsed);

		return 0;
	}
*/

#endif /* FXREVERB_H_ */
