#ifndef __FXMULTIBANDCOMPRESSOR_H_
#define __FXMULTIBANDCOMPRESSOR_H_

#include "fxBase.h"

#define FX_MBC_BANDS		5		// number of bands
#define FX_MBC_XOVERS		4		// number of crossover-frequencies (= FX_MBC_BANDS - 1)

// 1 = allpass-compensation of the crossover-network (flat sum of all bands)
// 0 = no compensation: saves code- and data-memory and 3 biquads per channel,
//     but the sum of all bands has a ripple of up to approx. -0.7dB between the crossover-frequencies
#ifndef FX_MBC_ALLPASS
#define FX_MBC_ALLPASS		1
#endif

// parameters and runtime-values of a single compressor-band
typedef struct {
	// parameters (from setParameters() or from i.MX25 via rxData())
	float value_threshold;		// threshold in dBFS
	float value_ratio;			// e.g. 4.0 for 4:1 (>= 1.0)
	float value_coeff_attack;	// smoothing-coefficient 0..1 (1 = immediate)
	float value_hold_ticks;		// hold-time in blocks of SAMPLES_IN_BUFFER samples
	float value_coeff_release;	// smoothing-coefficient 0..1 (1 = immediate)
	float value_makeup;			// makeup-gain (linear)

	// background-variables
	float thresholdLin;			// threshold as normalized linear value (saves log() below threshold)
	int holdTimer;				// remaining hold-blocks
	float envelope;				// current smoothed gain (linear, 1.0 = no reduction)
	float gainApplied;			// gain (envelope * makeup) applied at the end of the last block
} sCompressor;

// Linkwitz-Riley crossover-network of one channel:
//
//  in --+-- LP(f0) ------------------------------------------- band 0
//       +-- HP(f0) --+-- LP(f1) ------------------------------ band 1
//                    +-- HP(f1) --+-- LP(f2) ----------------- band 2
//                                 +-- HP(f2) --+-- LP(f3) ---- band 3
//                                              +-- HP(f3) ---- band 4
//
//  FX_MBC_ALLPASS = 1: sum = AP3( AP2( AP1( band0 ) + band1 ) + band2 ) + band3 + band4
//  FX_MBC_ALLPASS = 0: sum = band0 + band1 + band2 + band3 + band4
//
// every LP/HP is a LR24 (two identical 12dB/oct Butterworth-biquads).
// APk is the 2nd-order allpass that equals LP(fk)+HP(fk) of a LR24-crossover.
typedef struct {
	float lpCoeffs[FX_MBC_XOVERS][2 * 5];		// 2 sections, interleaved for SIMD
	float hpCoeffs[FX_MBC_XOVERS][2 * 5];		// 2 sections, interleaved for SIMD
	float lpStates[FX_MBC_XOVERS][2 * 2];
	float hpStates[FX_MBC_XOVERS][2 * 2];
#if FX_MBC_ALLPASS
	float apCoeffs[FX_MBC_XOVERS][5];			// 1 section (index 0 is unused)
	float apStates[FX_MBC_XOVERS][2];
#endif
} sCrossover;

class fxMultibandCompressor : public fx {
    public:
        fxMultibandCompressor(int fxSlot, float* inBuf[], float* outBuf[], int channelMode);
        ~fxMultibandCompressor();
        void setFrequencies(int channel, float f0, float f1, float f2, float f3);
        void setParameters(int channel, int band, float threshold, float ratio, float attack, float hold, float release, float makeup);
        void rxData(float data[], int len);
        fxType getType() { return FX_MULTIBANDCOMPRESSOR; };
        void process();
    private:
        float* __restrict _bufIn[2];
        float* __restrict _bufOut[2];

        bool _dualMono;

        float _hiBuf[2][SAMPLES_IN_BUFFER];		// high-pass-chain of the crossover-tree
        float _bandBuf[2][SAMPLES_IN_BUFFER];	// samples of the current band
        sCompressor _compressor[2][FX_MBC_BANDS];	// dual-mono-multiband-compressor
        sCrossover _xover[2];

        void setCrossover(int channel, int k, float lp[], float hp[]);
        void storeParameters(int channel, int band, float threshold, float ratio, float coeffAttack, float holdTicks, float coeffRelease, float makeupLin);
        void filter(float buf[], float coeffs[], float states[], int sections);
        float blockPeak(float buf[]);
        void applyGain(float buf[], float gainStart, float gainEnd);
};

#endif /* FXMULTIBANDCOMPRESSOR */
