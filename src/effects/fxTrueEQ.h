#ifndef __FXTRUEEQ_H_
#define __FXTRUEEQ_H_

#include "fxBase.h"

#if FX_USE_TRUEEQ == 1

#define FX_TRUEEQ_BANDS				31		// 1/3-octave: 20Hz ... 20kHz
#define FX_TRUEEQ_GAIN_DB_MAX		15.0f	// range of the 31 faders and of the master-fader: +/-15dB
#define FX_TRUEEQ_RAMP_MS			20		// new settings are faded in within this time (no zipper-noise)

// tuning of the TrueEQ-algorithm
#ifndef FX_TRUEEQ_INTERACTION
#define FX_TRUEEQ_INTERACTION		0.40f	// gain (in dB, relative to the center) of a single filter at the neighbour-bands
											// smaller = narrower filters = more ripple between the bands,
											// larger = wider filters = higher internal gains for neighbouring faders with opposite direction
#endif
#define FX_TRUEEQ_BAND_DB_MAX		30.0f	// limit for the internal (compensated) gain of a single filter
#define FX_TRUEEQ_TOLERANCE_DB		0.02f	// calculation is finished when all bands are closer to the fader than this
#define FX_TRUEEQ_MAX_SWEEPS		30		// upper limit if the desired curve cannot be reached (internal gains are limited)

// rxData()-message: all values as float
// data[0]      = mode: 0 = stereo, 1 = dual-mono
// data[1]      = channel: 0 = left/A, 1 = right/B (only relevant in dual-mono. Ignored in stereo: settings are used for both channels)
// data[2]      = master-fader in dB (-15 ... +15)
// data[3...33] = 31 faders in dB (-15 ... +15), starting with 20Hz
#define FX_TRUEEQ_MSG_HEADER		3
#define FX_TRUEEQ_MSG_LEN			(FX_TRUEEQ_MSG_HEADER + FX_TRUEEQ_BANDS)

#define FX_TRUEEQ_MODE_STEREO		0
#define FX_TRUEEQ_MODE_DUALMONO		1

// everything of one audio-channel
typedef struct {
	// settings
	float faderDb[FX_TRUEEQ_BANDS];		// desired gain at the center-frequencies
	float masterDb;
	bool dirty;							// settings have changed and filters have to be recalculated

	// result of the last calculation, is used as start-value for the next one
	float bandDb[FX_TRUEEQ_BANDS];		// compensated gains of the individual filters

	// filters (see processChannel())
	float a1[FX_TRUEEQ_BANDS];			// 1 / (1 + T * (T + D))
	float mix[FX_TRUEEQ_BANDS];			// N - D
	float state[FX_TRUEEQ_BANDS][2];
	float master;						// linear

	// ramps to new filter-settings, steps per block
	int rampBlocks;						// remaining blocks
	float a1Step[FX_TRUEEQ_BANDS];
	float mixStep[FX_TRUEEQ_BANDS];
	float masterStep;
} sTrueEqChannel;

class fxTrueEQ : public fx {
    public:
        fxTrueEQ(int fxSlot, float* inBuf[], float* outBuf[], int channelMode);
        ~fxTrueEQ();
        // mode: 0 = stereo, 1 = dual-mono | channel: 0 = left/A, 1 = right/B (ignored in stereo) | fadersDb: 31 values
        void setParameters(int mode, int channel, float masterDb, const float fadersDb[]);
        void rxData(float data[], int len);
        fxType getType() { return FX_TRUEEQ; };
        void process();
    private:
        int _mode;
        int _rampBlocks;						// number of blocks for FX_TRUEEQ_RAMP_MS
        sTrueEqChannel _ch[2];

        // constants of the bands
        float _T[FX_TRUEEQ_BANDS];				// tan(pi * f / fs)
        float _Tinv[FX_TRUEEQ_BANDS];			// 1 / T
        float _uNeighbour[FX_TRUEEQ_BANDS];		// squared, normalized distance to the neighbour-bands

        // solver: calculates one band per call of process()
        bool _solverActive;
        int _solverChannel;
        bool _solverStereo;						// result is used for both channels
        int _solverSweep;						// 0 = calculate curve of the start-values, >0 = iteration
        int _solverBand;
        float _solverError;						// maximum error within the current sweep in dB
        float _solverMasterDb;
        float _solverFaderDb[FX_TRUEEQ_BANDS];	// copy of the settings, so new data can be received during the calculation
        float _solverBandDb[FX_TRUEEQ_BANDS];
        float _solverPower[FX_TRUEEQ_BANDS];	// |H|^2 of the whole EQ at the center-frequencies
        float _solverN2[FX_TRUEEQ_BANDS];		// N^2 and D^2 of the filters
        float _solverD2[FX_TRUEEQ_BANDS];
        float _solverA1[FX_TRUEEQ_BANDS];
        float _solverMix[FX_TRUEEQ_BANDS];

        void solverStart(int channel);
        void solverStep();
        void solverApply(sTrueEqChannel* c);
        void processChannel(sTrueEqChannel* c, const float* in, float* out);
};

#endif

#endif /* FXTRUEEQ_H_ */
