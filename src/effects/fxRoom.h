#ifndef __FXROOM_H_
#define __FXROOM_H_

#include "fxBase.h"
#include "roomKernel.h"

// Room-effect: places close-miked sources on a medium to large stage.
// The early reflections (image-source model of a 12 x 9 x 6m room) are more important than the late reverb.
//
// rxData()-message: 35 values as float, calculated by OpenMixerControl (FxMath::fxCalcParameters_Room()), so the DSP
// needs neither powf() nor expf(). Values out of range are limited, messages with a different length are ignored.
//
// fs = samplerate, a(f) = 1 - exp(-2 * pi * f / fs) = coefficient of a one-pole low-pass
//
// data[0]       = size: 0.67 ... 1.67, scales all delays except predelay and diffusors
// data[1]       = predelay in samples: ms * fs / 1000 (0 ... 4800)
// data[2]       = coefficient of the allpasses: 0.7 * diffusion (0 ... 0.7)
// data[3]       = dry, linear (0 ... 1)
// data[4]       = early, linear: 10^(dB / 20), 0 for -inf
// data[5]       = late, linear: 10^(dB / 20), 0 for -inf
// data[6]       = width (0 = mono ... 1)
// data[7]       = a(low-cut)
// data[8]       = a(high-cut)
// data[9]       = a(200Hz), split between lows and mids in the FDN
// data[10]      = a(5kHz), split between mids and highs in the FDN
// data[11...18] = gain for the lows of line 0 ... 7:  10^(-3 * d / (fs * RT60 * bassFactor))
// data[19...26] = gain for the mids of line 0 ... 7:  10^(-3 * d / (fs * RT60))
// data[27...34] = gain for the highs of line 0 ... 7: 10^(-3 * d / (fs * RT60 * highFactor))
//                 with d = round(size * {887, 1013, 1151, 1303, 1483, 1669, 1873, 2111}). Highs are limited to the gain of the mids
//
// Used SDRAM: 41k words of the 458k words per slot

class fxRoom : public fx {
    public:
        fxRoom(int fxSlot, float* inBuf[], float* outBuf[], int channelMode);
        ~fxRoom();
        void rxData(float data[], int len);
        fxType getType() { return FX_ROOM; };
        void process();
    private:
        roomKernel _kernel;

        float* _extMem;
        int _extMemSize;
        int _extMemClearPos;
};

#endif /* FXROOM_H_ */
