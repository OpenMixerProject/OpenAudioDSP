#ifndef __FXTRANSIENTSHAPER_H_
#define __FXTRANSIENTSHAPER_H_

#include "fxBase.h"

#define FX_TRANSIENTSHAPER_DELAY_MS_MAX		10		// maximum look-ahead in ms (typical: 0.5...3ms)
#define FX_TRANSIENTSHAPER_BUFFER_SIZE 		(((SAMPLERATE_MAX * FX_TRANSIENTSHAPER_DELAY_MS_MAX) / 1000) + SAMPLES_IN_BUFFER)
#define FX_TRANSIENTSHAPER_MAX_GAIN_DB		18.0f	// limits the gain-change in both directions (+/- dB)
#define FX_TRANSIENTSHAPER_HOLD_MS			10.0f	// peak-hold of the detector: steady signals above approx. 50Hz give a constant level
#define FX_TRANSIENTSHAPER_HOLD_BLOCKS_MAX	64		// size of the peak-hold-history (>= HOLD_MS * SAMPLERATE_MAX / 1000 / SAMPLES_IN_BUFFER)
#define FX_TRANSIENTSHAPER_FLOOR_DB			-70.0f	// below this level (dBFS) the effect fades out smoothly (no noise-pumping)

// envelopes of one detector (one per channel, only [0] is used in stereo-link-mode)
typedef struct {
	float fast;		// attack tFast, release tMed  -> follows the signal closely
	float med;		// attack tMed,  release tMed  -> lags behind on attack-fronts
	float sus;		// attack tFast, release tSlow -> holds the level during the decay
	float peakHist[FX_TRANSIENTSHAPER_HOLD_BLOCKS_MAX];	// block-peaks of the last hold-time
} sTransientDetector;

class fxTransientshaper : public fx {
    public:
        fxTransientshaper(int fxSlot, float* inBuf[], float* outBuf[], int channelMode);
        ~fxTransientshaper();
        void setParameters(float timeFast, float timeMed, float timeSlow, float attack, float sustain, float delayMs);
        void setOptions(bool stereoLink, float outputGainDb);
        void rxData(float data[], int len);
        fxType getType() { return FX_TRANSIENTSHAPER; };
        void process();
    private:
        float* __restrict _bufIn[2];
        float* __restrict _bufOut[2];

        float* _delayLine[2];		// look-ahead delay-lines in external memory

        // parameters
    	float _attack;				// 1.0 = neutral, >1 = more attack, <1 = less attack
    	float _sustain;				// 1.0 = neutral, >1 = more sustain, <1 = less sustain
    	float _kFast;				// envelope-coefficients at block-rate (fs / SAMPLES_IN_BUFFER)
    	float _kMed;
    	float _kSlow;
    	int _delayLineTailOffset;	// look-ahead in samples
    	bool _stereoLink;			// true: both channels share one detector (stable stereo-image)
    	float _outputGain;			// linear

        // internal variables
    	float _floor;				// level-floor in internal sample-scale
    	int _delayLineHead;
    	int _clearPos;				// position of the delay-line-clearing during startup
    	int _holdBlocks;			// length of the peak-hold in blocks
    	int _holdPos;				// write-position in peakHist[]
    	sTransientDetector _det[2];
    	float _gainApplied[2];		// gain at the end of the last block (start of the next gain-ramp)

    	void storeParameters(float kFast, float kMed, float kSlow, float attack, float sustain, int delaySamples);
    	float calcGain(sTransientDetector* det, float peak);
};

#endif  /* FXTRANSIENTSHAPER_H_ */
