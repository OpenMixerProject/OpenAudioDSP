#ifndef __FXROOMCAL_H_
#define __FXROOMCAL_H_

#include "fxBase.h"

#if FX_USE_ROOMCAL == 1

// ---------------------------------------------------------------------------
// compile-time configuration
// ---------------------------------------------------------------------------
#define RC_MAX_PEQ				12		// maximum number of PEQs. Must be a multiple of 4
#define RC_MAX_MICS				2

#define RC_N_LOG2				15		// period of the noise = FFT-length: 32768 samples = 683ms -> 1.5Hz resolution
#define RC_N					(1 << RC_N_LOG2)
#define RC_K_MIN				8		// first bin of the noise (12Hz @ 48kHz)
#define RC_K_MAX				14000	// last bin of the noise (20.5kHz @ 48kHz)

#define RC_NOISE_LEVEL_DB		-20.0f	// RMS-level of the noise in dBFS (peaks are ~12dB higher)
#define RC_SETTLE_PERIODS		2		// periods to wait until the room reached its steady state
#define RC_MIN_PERIODS			4		// minimum number of averaged periods per microphone (2.7s), must be even
#define RC_MAX_PERIODS			16		// maximum number of averaged periods per microphone (10.9s), must be even
#define RC_NSR_STOP				0.001f	// stop averaging if the noise of the averaged signal is 30dB below the signal
#define RC_CLIP_LEVEL			0.98f	// abort if the microphone-signal exceeds this value (1.0 = fullscale)

#define RC_CHECK_SECONDS		5		// listening-test after the calibration: noise without and with PEQs, this time each (0 = disabled)

#define RC_POINTS				128		// logarithmic frequency-grid for the PEQ-calculation
#define RC_GRID_F_MIN			20.0f
#define RC_GRID_OCTAVES			9.9657843f // log2(20kHz / 20Hz)
#define RC_POINTS_PER_OCT		((float)(RC_POINTS - 1) / RC_GRID_OCTAVES)

#define RC_GAIN_MIN_DB			-12.0f	// maximum cut
#define RC_GAIN_MAX_DB			4.0f	// maximum boost
#define RC_BOOST_F_MIN			40.0f	// no boost below this frequency to protect the loudspeakers
#define RC_CANCELLATION_DB		12.0f	// deeper dips are cancellations that cannot be filled by an EQ
#define RC_WEIGHT_BOOST			0.4f	// weight of dips. Resonances (peaks) have a weight of 1.0
#define RC_WEIGHT_IGNORE		0.15f	// weight of areas without correction. PEQs should have only small influence here
#define RC_LIMIT_DB				10.0f	// limits of the loudspeakers: first/last point above target-curve minus this value
#define RC_Q_MIN				0.5f
#define RC_Q_MAX				10.0f	// limit at low frequencies. Above 300Hz the limit falls with 3000/f ...
#define RC_Q_MAX_HF				2.0f	// ... down to this value, as narrow corrections are only valid at one position
#define RC_MIN_ERROR_DB			0.75f	// do not spend a PEQ on smaller errors

// work per audio-block for the background-calculations. These values limit the DSP-load
#define RC_FFT_PER_BLOCK		(2 * SAMPLES_IN_BUFFER)	// butterflies
#define RC_BINS_PER_BLOCK		(4 * SAMPLES_IN_BUFFER)	// FFT-bins for the smoothing
#define RC_ITEMS_PER_BLOCK		(2 * SAMPLES_IN_BUFFER)	// everything else

// rxData() message (len = 3 ... 5):
//   data[0] number of PEQs        1 ... 12 (default 8)
//   data[1] calibration active    0 = normal operation, 1 = calibration (starts on change from 0 to 1)
//   data[2] parameter-reset       change from 0 to 1 resets all PEQs
//   data[3] number of microphones 1 = left input, 2 = left and right input (default 1)
//   data[4] upper frequency-limit 100 ... 20000 Hz (default 16000)

class fxRoomCal : public fx {
    public:
		enum ePhase {
			RC_RUN,			// normal operation: PEQs are processing the audio
			// --- the outputs are muted until the calibration is switched off
			RC_PREP_TABLE,	// calculate cosine-table
			RC_PREP_NOISE,	// create spectrum of the noise ...
			RC_PREP_FFT,	// ... transform it to the time-domain ...
			RC_PREP_COPY,	// ... and copy it to the playback-buffer
			RC_CLEAR,		// clear measurement-buffers
			RC_MEASURE,		// play noise and record the microphone(s)
			RC_FFT,
			RC_POWER,		// power-spectra of signal and background-noise
			RC_BANDS,		// smoothing and conversion to logarithmic frequency-grid
			RC_COMBINE,		// average the microphones
			RC_LINE,		// find the target-curve
			RC_DESIRED,		// calculate desired correction
			RC_FIND,		// find the biggest remaining error and place a new PEQ
			RC_REFINE,		// optimize frequency, gain and Q of all PEQs
			RC_COEFFS,		// calculate biquad-coefficients
			RC_CHECK,		// listening-test: noise without PEQs, then noise with PEQs
			RC_DONE,		// calibration finished, waiting until the calibration is switched off
			RC_ERROR		// calibration failed (clipping or not enough signal)
		};

        fxRoomCal(int fxSlot, float* inBuf[], float* outBuf[], int channelMode);
        ~fxRoomCal();
        void setParameters(int numPeq, bool calibrate, bool reset, int numMics, float maxFrequency);
        void rxData(float data[], int len);
        fxType getType() { return FX_ROOMCAL; };
        void process();

        ePhase getPhase() { return _phase; };
        int getUsedPeqs() { return _used; };
        float getPeqFrequency(int i);
        float getPeqGain(int i) { return _peq[i].gain; };
        float getPeqQ(int i);

    private:
        // parameters of a single PEQ. Frequency and Q are logarithmic for the optimization
        struct sPeq {
        	float lf;		// log2(frequency)
        	float gain;		// dB
        	float lq;		// log2(Q)
        };
        enum eEval { EVAL_COST, EVAL_REMOVE, EVAL_APPLY };

        // audio
        float _states[2][2 * RC_MAX_PEQ];	// biquad-states for left/right
        float _coeffs[5 * RC_MAX_PEQ];		// coefficients, pairwise interleaved for biquad_trans()
        float _eqGain;						// fade for normal operation
        float _noiseGain;					// fade for the noise
        float _noiseLevel;
        int _coeffPos;						// next PEQ to calculate coefficients for

        // parameters
        int _numPeq;
        int _numMics;
        float _maxFrequency;
        bool _calibrate;
        bool _reset;

        // measurement
        ePhase _phase;
        bool _noiseReady;
        int _pos;							// position within the period of the noise
        int _period;						// negative while waiting for the steady state
        int _mic;
        int _micsUsed;						// number of microphones of the running calibration
        float _sumDiff;
        float _sumSum;

        // background-calculation
        int _i;								// position within the current phase
        int _k;
        int _fftHalf, _fftJ, _fftG;
        unsigned int _seed;
        float _accS, _accD, _accW;
        float _refSum[RC_MAX_MICS];			// mean level of each microphone between 300Hz and 3kHz
        int _refCount;
        int _valid;
        int _pass;
        float _lineA, _lineB;				// target-curve: a + b * octaves
        float _sumX, _sumY, _sumXX, _sumXY;
        int _idxLow, _idxHigh;				// corrected range within the grid

        // search for the biggest error
        float _areaSum, _areaPeak;			// current range with the same sign
        int _areaPos;
        float _maxSum, _maxPeak;			// biggest range
        int _maxPos;

        // PEQ-optimization
        sPeq _peq[RC_MAX_PEQ];
        sPeq _trial;
        int _used;							// number of used PEQs
        int _cur;							// PEQ that is being optimized
        int _try;							// number of current variation
        eEval _eval;
        bool _single;						// true = only one sweep, then continue with the next PEQ
        float _cost, _bestCost, _lastCost;
        float _step;						// step-size of the optimization
        int _sweep;
        float _invK2, _invQ2, _v2, _sign;	// prepared values of _trial

        // external memory
        float* _cosTab;						// [N/2 + 1]
        float* _noise;						// [N]
        float* _buf[RC_MAX_MICS];			// [2 * N] each: sum of even and odd periods = real- and imaginary-part of the FFT
        float* _pow;						// [N] power of signal and background-noise for each bin
        float* _sig[RC_MAX_MICS];			// [RC_POINTS] smoothed signal (linear power)
        float* _bg[RC_MAX_MICS];			// [RC_POINTS] smoothed background-noise (linear power)
        float* _db;							// [RC_POINTS] averaged room-response in dB
        float* _weight;						// [RC_POINTS]
        float* _tan2;						// [RC_POINTS] tan(pi * f / fs)^2
        float* _resid;						// [RC_POINTS] remaining correction in dB

        float gridFrequency(int i);
        float line(int i);
        void resetPeqs();
        void startCalibration();
        void setPhase(ePhase phase);
        void measure();
        void applyPeqs();
        void background();
        void updateCoeffs();
        bool fftStep();
        bool bandStep();
        bool lineStep();
        bool findStep();
        bool refineStep();
        void startRefine(bool single, int cur, eEval eval);
        void prepareTrial(const sPeq* p);
        void nextTrial();
        bool evalStep();

#ifdef RC_PC_TEST
        // debug-interface for the PC-testbench only (not compiled for the DSP)
        float* _hostMem;
    public:
        const float* debugDb() { return _db; }
        const float* debugWeight() { return _weight; }
        float debugLine(int i) { return line(i); }
        int debugPeriod() { return _period; }
        int debugMic() { return _mic; }
#endif
};

#endif

#endif /* __FXROOMCAL_H_ */
