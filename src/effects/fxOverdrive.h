#ifndef __FXOVERDRIVE_H_
#define __FXOVERDRIVE_H_

#include "fxBase.h"

#if FX_USE_OVERDRIVE == 1

#define FX_OVERDRIVE_COEFF_LENGTH 69

class fxOverdrive : public fx {
    public:
        fxOverdrive(int fxSlot, float* inBuf[], float* outBuf[], int channelMode);
        ~fxOverdrive();
        // preGain [linear], Q [hardness: 0 = very soft ... -20 = almost hard-clip], bias [asymmetry, 0 = symmetrical],
        // hpfInputFreq [Hz, "tight": below this frequency the drive is reduced], lpfInputFreq [Hz], lpfOutputFreq [Hz, "tone"],
        // level [dB], mix [0..1, 1 = 100% effect]
        void setParameters(float preGain, float Q, float bias, float hpfInputFreq, float lpfInputFreq, float lpfOutputFreq, float level = 0.0f, float mix = 1.0f);
        void rxData(float data[], int len);
        fxType getType() { return FX_OVERDRIVE; };
        void process();
    private:
        float* __restrict _bufIn[2];
        float* __restrict _bufOut[2];

        // parameters (targets)
        float _preGain;
        float _bias;
        float _level;
        float _mix;
        float _hpfInputCoef;
        float _lpfInputCoef;
        float _lpfOutputCoef;

        // values reached at the end of the last block (for zipper-free ramps)
        float _preGainApplied;
        float _biasApplied;
        float _levelApplied;
        float _mixApplied;

        // precalculated shape of the soft-knee-clipper (derived from Q)
        float _kneeA;			// end of the linear region (1 - w)
        float _kneeB;			// start of the saturation (1 + w)
        float _kneeInv4w;		// 1 / (4w)
        float _kneeInv12w;		// 1 / (12w)
        float _kneeFB;			// antiderivative at _kneeB

        // filter- and ADAA-states per channel
        float _hpfInputStateIn[2];
        float _hpfInputStateOut[2];
        float _lpfInputState[2];
        float _lpfOutputState1[2];
        float _lpfOutputState2[2];
        float _hpfOutputStateIn[2];
        float _hpfOutputStateOut[2];
        float _adaaX1[2];		// last input of the clipper
        float _adaaF1[2];		// antiderivative of the last input

        void setShape(float Q);
        inline float shape(float x);
        inline float shapeAntiderivative(float x);
};

#endif

#endif /* FXOVERDRIVE_H_ */
