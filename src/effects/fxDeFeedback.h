#ifndef __FXDEFEEDBACK_H_
#define __FXDEFEEDBACK_H_

/*
  fxDeFeedback v2 - feedback suppressor with adaptive notch-filter-bank

  Signal flow:
    output of the notch-bank (mono sum) -> ring buffer -> 1024-pt FFT (spread over several audio blocks)
      -> peak picking -> peak tracking over time -> 13 features per track
      -> small neural network (13-8-1) -> decision "howling yes/no"
      -> notch controller (allocate / verify / deepen / release up to 8 narrow notches)
    audio: input -> 8x biquad notch (stereo-linked) -> safety gain -> output

  CPU: the analysis is spread over 32 audio blocks (hop = 512 samples), so the
  load per block stays nearly constant (no peaks every n-th block).
*/

#include "fxBase.h"

#if FX_USE_DEFEEDBACK == 1

// ---------------------------------------------------------------------------
// compile-time configuration
// ---------------------------------------------------------------------------
#define DFB_FFT_LOG2          10                      // 1024 samples analysis-window
#define DFB_N                 (1 << DFB_FFT_LOG2)     // real FFT-length
#define DFB_NC                (DFB_N / 2)             // complex FFT-length (real-FFT via packing)
#define DFB_NC_LOG2           (DFB_FFT_LOG2 - 1)
#define DFB_NBINS             (DFB_N / 2 + 1)
#define DFB_HOP_BLOCKS        (512 / SAMPLES_IN_BUFFER) // 512 samples hop (50% overlap), e.g. 32 blocks x 16 samples

#define DFB_MAX_NOTCHES       8                       // number of notch-filters
#define DFB_MAX_TRACKS        8                       // number of simultaneously tracked spectral peaks
#define DFB_MAX_CAND          6                       // peak-candidates per analysis-frame
#define DFB_HIST              8                       // short history of tracks (frames, 8 x 10.7ms = 85ms)
#define DFB_HIST_LONG         32                      // long level-history (32 x 10.7ms = 340ms)

#define DFB_F_MIN             80.0f                   // analysis-range
#define DFB_F_MAX             12000.0f
#define DFB_MIN_LEVEL_DB      -60.0f                  // ignore peaks below this level (dBFS)
#define DFB_MIN_PNPR_DB       10.0f                   // minimum peak-to-neighbour-ratio for candidates
#define DFB_MIN_AGE           4                       // frames before a track may be classified
#define DFB_COOLDOWN_FRAMES   8                       // frames between two actions on the same track
#define DFB_CONSEC_FRAMES     3                       // consecutive positive decisions before acting

#define DFB_VERIFY_FRAMES     16                      // frames (170ms) after setting a notch until it is verified
#define DFB_STRIKE_MEM        4                       // memory of notches released by the verification
#define DFB_STRIKE_FRAMES     280                     // 3s: a second detection within this time is trusted
#define DFB_FAST_RELEASE_DB_BLOCK (150.0f * SAMPLES_IN_BUFFER / SAMPLERATE_MAX) // 150dB/s for notches that failed the verification
#define DFB_INITIAL_DEPTH_DB  -6.0f                   // depth of a new notch
#define DFB_DEPTH_STEP_DB     -3.0f                   // additional depth if howling persists
#define DFB_ATTACK_DB_BLOCK   (750.0f * SAMPLES_IN_BUFFER / SAMPLERATE_MAX) // 750dB/s (0.25dB per block of 16 samples)
#define DFB_COEFF_STEP_DB     0.25f                   // recalc coefficients only on this change
#define DFB_MAX_COEFF_UPDATES 2                       // limit coefficient-updates per block (CPU-limit)

#define DFB_SAFETY_DB         -6.0f                   // broadband reduction if notches are not enough
#define DFB_SAFETY_HOLD_BLOCKS (SAMPLERATE_MAX / SAMPLES_IN_BUFFER) // 1s
#define DFB_SAFETY_RELEASE_DB_BLOCK (6.0f * SAMPLES_IN_BUFFER / SAMPLERATE_MAX) // 6dB/s

#define DFB_NUM_FEATURES      13
#define DFB_NN_HIDDEN         8

// rxData() message (len = 8 or 9):
//   data[0] sensitivity       0.0 ... 1.0    (default 0.5)
//   data[1] max. depth        -30 ... -3 dB  (default -18)
//   data[2] notch-bandwidth   0.02 ... 0.5 octaves (default 0.1 = 1/10 octave)
//   data[3] number of filters 1 ... 8        (default 8)
//   data[4] fixed filters     0 ... 8        (default 0, latched filters, e.g. for "ringing out")
//   data[5] hold-time         0.5 ... 600 s  (default 5s, floating filters only)
//   data[6] release-rate      0.1 ... 20 dB/s(default 1dB/s)
//   data[7] safety-gain       0 = off, 1 = on (default 1)
//   data[8] (optional) 1 = reset/clear all filters

#ifdef DFB_PC_TEST
// debug-interface for the PC-testbench only (not compiled for the DSP)
typedef void (*dfbTrackHook_t)(void* ctx, int frame, float freqHz, const float* features, float score);
#endif

class fxDeFeedback : public fx {
    public:
#ifdef DFB_BOOT_TABLE
        static void initTable();
#endif
		fxDeFeedback(int fxSlot, float* inBuf[], float* outBuf[], int channelMode);
        ~fxDeFeedback();
        void rxData(float data[], int len);
        fxType getType() { return FX_DEFEEDBACK; };
        void process();

#ifdef DFB_PC_TEST
        dfbTrackHook_t debugHook;
        void* debugCtx;
        bool debugSuppress;            // false = analyse only, do not apply notches
        int debugFrame;
        const float* debugPower() { return _pow; }
        int debugActiveNotches();
        float debugNotchFreq(int i) { return _notch[i].active ? _notch[i].freq : 0.0f; }
        float debugNotchDepth(int i) { return _notch[i].active ? _notch[i].curDb : 0.0f; }
        float debugSafetyDb() { return _safetyDb; }
        void debugFftOnly(const float* x, float* powOut); // runs the complete analysis-FFT at once
#endif

    private:
        struct sNotch {
        	bool active;
        	bool fixed;
        	float freq;
        	float targetDb;
        	float curDb;
        	float appliedDb;
        	int holdBlocks;
        	bool dirty;
        	float refLevelDb;       // level of the howling when the notch was set / deepened
        	int verifyFrames;       // >0: notch is in verification
        	bool fastRelease;       // notch failed the verification
        	float coeffs[5];        // b0, b1, b2, -a1, -a2 (format of helperFcn_calcBiquadCoeffs)
        	float state[2][2];      // TDF-II states per channel
        };

        struct sTrack {
        	bool active;
        	float bin;              // fractional bin-position
        	float lvl[DFB_HIST_LONG]; // level-history in dBFS (index 0 = newest)
        	float binHist[DFB_HIST];
        	unsigned int hits;      // bit-history (32 frames): 1 = was a spectral peak in this frame
        	int age;
        	float lvlFast;          // level-EMA, tau = 100ms
        	float lvlSlow;          // level-EMA, tau = 1s
        	int consec;
        	int cooldown;
        	bool matched;
        };

        bool _stereo;               // true: both channels are filtered (stereo-linked), false: mono (left -> both)

        // analysis
        float _ring[DFB_N];         // mono input history (normalized to +/-1.0)
        float _work[2 * DFB_NC];    // complex FFT working buffer (interleaved re/im)
        float _pow[DFB_NBINS];      // power-spectrum of the last frame
#ifdef DFB_BOOT_TABLE
        static float _cosTab[DFB_NC + 1];
#else
        float _cosTab[DFB_NC + 1];
#endif
        int _ringPos;
        int _frameStart;
        int _phase;
        int _kMin, _kMax;
        float _binHz;
        float _meanPow;

        int _candBin[DFB_MAX_CAND];
        float _candPow[DFB_MAX_CAND];
        int _numCand;

        sTrack _track[DFB_MAX_TRACKS];
        sNotch _notch[DFB_MAX_NOTCHES];
        int _coeffRR;
        float _strikeFreq[DFB_STRIKE_MEM];
        int _strikeAge[DFB_STRIKE_MEM];
        int _frameCnt;

        // safety-gain
        float _safetyDb;
        float _safetyGainLin;
        int _safetyHold;

        // parameters
        float _threshold;
        float _maxDepthDb;
        float _Q;
        int _numFilters;
        int _numFixed;
        int _holdBlocks;
        float _releaseDbBlock;
        bool _safetyEnabled;

        inline float cosT(int i) { return _cosTab[i]; }                       // 0 <= i <= DFB_N/2
        inline float sinT(int i) { return _cosTab[(i >= (DFB_N / 4)) ? (i - (DFB_N / 4)) : ((DFB_N / 4) - i)]; } // 0 <= i <= DFB_N/2

        void analysisStep();
        void windowAndPack(int nStart, int nEnd);
        void fftStage(int stage);
        void unpackPower(int kStart, int kEnd);
        void findPeaks();
        void updateTracks();
        void computeFeatures(sTrack* t, float* x);
        float classify(const float* x);
        void triggerNotch(float freq, float levelDb);
        void verifyNotches();
        float levelAt(float freq);
        void updateNotches();
        void resetAll();
        float powToDb(float p);
};

#endif

#endif /* FXDEFEEDBACK_H_ */
