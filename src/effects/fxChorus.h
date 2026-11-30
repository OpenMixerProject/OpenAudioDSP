#ifndef __FXCHORUS_H_
#define __FXCHORUS_H_

#include "fxBase.h"

class fxChorus : public fx {
    public:
        fxChorus(int fxSlot, float* inBuf[], float* outBuf[], int channelMode);
        ~fxChorus();
        void setParameters(float depthA, float depthB, float delayA, float delayB, float freqA, float freqB, float phaseA, float phaseB, float mix);
        void rxData(float data[], int len);
        fxType getType() { return FX_CHORUS; };
        void process();
    private:
        float* __restrict _bufIn[2];
        float* __restrict _bufOut[2];

        int _delayLineLengthMaxMs;
        int _delayLineBufferSize;
        float* _delayLineA;
        float* _delayLineB;

        float _depthA;
    	float _depthB;
    	int _delayLineBaseLengthA;
    	int _delayLineBaseLengthB;

    	float _mix;

    	int _delayLineHeadA;
    	int _delayLineHeadB;

    	// the LFOs are rotating phasors (re, im), the LFO value is im = sin(phase)
    	float _lfoReA;
    	float _lfoImA;
    	float _lfoReB;
    	float _lfoImB;
    	// last start phases we got from OMC, so other parameter changes don't reset the LFOs
    	float _startReA;
    	float _startImA;
    	float _startReB;
    	float _startImB;
    	// rotation per sample: cos/sin of 2*pi*f/fs, precalculated by OMC
    	float _lfoStepCosA;
    	float _lfoStepSinA;
    	float _lfoStepCosB;
    	float _lfoStepSinB;
};

#endif /* FXCHORUS_H_ */
