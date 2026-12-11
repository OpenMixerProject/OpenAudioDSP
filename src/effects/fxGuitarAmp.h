#ifndef __FXGUITARAMP_H_
#define __FXGUITARAMP_H_

#include "fxBase.h"

#if FX_USE_GUITARAMP == 1

// 0 = only rxData() (coefficients pre-calculated by x32ctrl on the i.MX25), 1 = also compile the
// human-friendly setParameters() on the DSP (costs program-memory, needs tanf/powf/sqrtf)
#ifndef FX_GUITARAMP_SET_PARAMETERS
#define FX_GUITARAMP_SET_PARAMETERS	0
#endif

// biquads per channel
#define FX_GA_BQ_INPUT			0	// input-highpass (coupling-capacitor of the preamp)
#define FX_GA_BQ_BUZZ			1	// lowpass  -> low-band  for BUZZ
#define FX_GA_BQ_PUNCH			2	// bandpass -> mid-band  for PUNCH
#define FX_GA_BQ_CRUNCH			3	// highpass -> high-band for CRUNCH
#define FX_GA_BQ_LOW			4	// low-shelf  (LOW)
#define FX_GA_BQ_HIGH			5	// high-shelf (HIGH)
#define FX_GA_BQ_CAB			6	// first of FX_GA_CAB_SECTIONS biquads of the cabinet
#define FX_GA_CAB_SECTIONS		5
#define FX_GA_BIQUADS			(FX_GA_BQ_CAB + FX_GA_CAB_SECTIONS)

// clipper-stages per channel
#define FX_GA_CLIP_PRE			0	// preamp-tube
#define FX_GA_CLIP_BUZZ			1
#define FX_GA_CLIP_PUNCH		2
#define FX_GA_CLIP_CRUNCH		3
#define FX_GA_CLIP_POWER		4	// power-amp (DRIVE, EVEN, ODD)
#define FX_GA_CLIPPERS			5

// gains per channel (ramped over the block -> no zipper-noise)
#define FX_GA_G_PRE				0	// PREAMP
#define FX_GA_G_BUZZ			1	// BUZZ
#define FX_GA_G_PUNCH			2	// PUNCH
#define FX_GA_G_CRUNCH			3	// CRUNCH
#define FX_GA_G_DRIVE			4	// DRIVE
#define FX_GA_G_LEVEL			5	// LEVEL
#define FX_GA_G_BIAS			6	// EVEN (asymmetry of the power-amp)
#define FX_GA_GAINS				7

// rxData()-messages: data[0] = message-type, data[1] = channel (0 = left/A, 1 = right/B, 2 = both = stereo)
#define FX_GA_MSG_GAINS			0	// len 11: preGain, buzz, punch, crunch, drive, level (all linear), bias (EVEN), knee (ODD), cabinet (0/1)
#define FX_GA_MSG_PREAMP_COEFFS	1	// len 22: 4 biquads: input-HPF, buzz-LP, punch-BP, crunch-HP (5 coefficients each)
#define FX_GA_MSG_EQ_COEFFS		2	// len 12: 2 biquads: low-shelf, high-shelf
#define FX_GA_MSG_CAB_COEFFS	3	// len 27: 5 biquads of the cabinet

#define FX_GA_LEN_GAINS			11
#define FX_GA_LEN_PREAMP_COEFFS	(2 + (4 * 5))
#define FX_GA_LEN_EQ_COEFFS		(2 + (2 * 5))
#define FX_GA_LEN_CAB_COEFFS	(2 + (FX_GA_CAB_SECTIONS * 5))

// precalculated soft-knee-curve of a clipper (see fxOverdrive)
typedef struct {
	float a;			// end of the linear region (1 - w)
	float b;			// start of the saturation (1 + w)
	float inv4w;		// 1 / (4w)
	float inv12w;		// 1 / (12w)
	float FB;			// antiderivative at b
} sGaKnee;

// everything of one channel of the amp
typedef struct {
	// biquad-coefficients like helperFcn_calcBiquadCoeffs(): b0, b1, b2, -a1, -a2 (already normalized)
	float coeffs[FX_GA_BIQUADS][5];
	float states[FX_GA_BIQUADS][2];		// transposed direct form II

	float gain[FX_GA_GAINS];			// targets
	float gainApplied[FX_GA_GAINS];		// reached at the end of the last block

	sGaKnee kneePower;					// ODD
	bool cabinet;

	float clipX1[FX_GA_CLIPPERS];		// ADAA: last input of every clipper
	float dcPreX, dcPreY;				// DC-blocker after the preamp-tube
	float dcOutX, dcOutY;				// DC-blocker after the power-amp
} sGaChannel;

class fxGuitarAmp : public fx {
    public:
        fxGuitarAmp(int fxSlot, float* inBuf[], float* outBuf[], int channelMode);
        ~fxGuitarAmp();
		#if FX_GUITARAMP_SET_PARAMETERS == 1
        // knobs 0...10 like on the X32. channel: 0 = left/A, 1 = right/B, 2 = both (stereo)
        void setParameters(int channel, float preamp, float buzz, float punch, float crunch, float drive, float level,
                           float low, float high, float even, float odd, bool cabinet);
		#endif
        void rxData(float data[], int len);
        fxType getType() { return FX_GUITARAMP; };
        void process();
    private:
        float* __restrict _bufIn[2];
        float* __restrict _bufOut[2];

        sGaChannel _ch[2];
        sGaKnee _kneePre;		// fixed curve of the preamp-tube
        sGaKnee _kneeBand;		// fixed curve of the band-clippers

        void setKnee(sGaKnee* k, float w);
        void processChannel(sGaChannel* c, float* in, float* out);
};

#endif

#endif /* FXGUITARAMP_H_ */
