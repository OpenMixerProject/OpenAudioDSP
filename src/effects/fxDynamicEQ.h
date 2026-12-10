#ifndef __FXDYNAMICEQ_H_
#define __FXDYNAMICEQ_H_

#include "fxBase.h"

#define FX_DYNAMICEQ_BANDS	3	// 2 or 3 could be fine if we have enough program- and heap-memory available
#define FX_DYNAMICEQ_GAIN_STEP_DB	0.05f	// recalculate main-coefficients only if gain changed more than this (saves DSP-load)
#define FX_DYNAMICEQ_MIN_LEVEL		1e-9f	// lower limit for level-detection (-180dB) to prevent log(0)

typedef struct {
	// configuration-variables
	int type;				// Supported types: LowShelf / Peak / HighShelf
	int typeCtrl;			// LowPass / Bandpass / HighPass
    float frequency;		// center-frequency
    float staticGain;		// the static gain of the EQ at given frequency in dB
    float maxDynamicGain;	// the maximum gain the DEQ can reach in dB (<0: cut-mode, >0: boost-mode)
    float Q;				// quality
    float threshold;		// threshold in dB
    float ratio;			// e.g. 4.0 für 4:1
    float attack;			// coefficient (0.0 to 1.0)
    float release;			// coefficient (0.0 to 1.0)

    // background-variables
    float envelope;					// current (smoothed) dynamic gain in dB
    float appliedGainDb;			// total gain (static + dynamic) of the current main-coefficients
    int coeffsDirty;				// 1 = main-coefficients have to be recalculated
    float biquadCoeffsCtrl[5];		// coefficients for control-signal
    float biquadCoeffsMain[5];		// coefficients for audio-signal (not interleaved)
    float biquadStatesCtrl[2][2];	// states for control-signal
} sDynamicEQ;

class fxDynamicEQ : public fx {
    public:
        fxDynamicEQ(int fxSlot, float* inBuf[], float* outBuf[], int channelMode);
        ~fxDynamicEQ();
        void setParameters(int band, int type, float frequency, float staticGain, float maxDynamicGain, float Q, float threshold, float ratio, float attack, float release);
        void rxData(float data[], int len);
        fxType getType() { return FX_DEQ; };
        void process();
    private:
        float* __restrict _bufIn[2];
        float* __restrict _bufOut[2];

        sDynamicEQ _deq[FX_DYNAMICEQ_BANDS];
        float _biquadStates[2][2 * FX_DYNAMICEQ_BANDS];	// states for left/right-signal
        float _ctrlBuf[SAMPLES_IN_BUFFER];				// scratch-buffer for the filtered control-signal
};

#endif /* FXDYNAMICEQ_H_ */
