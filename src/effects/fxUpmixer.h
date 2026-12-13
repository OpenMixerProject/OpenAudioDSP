#ifndef __FXUPMIXER_H_
#define __FXUPMIXER_H_

/*
  Stereo -> 5.1 Surround-Upmixer
  ----------------------------------------------------------
   1. Bandaufteilung: L/R werden in UPMIX_NUM_BANDS Frequenzbaender zerlegt
      (subtraktive Biquad-Kaskade, Summe aller Baender = Eingang, d.h.
      perfekte Rekonstruktion bei gleichen Gewichten).
   2. Adaptive Primaer/Ambience-Trennung je Band (PCA / Wiener-Filter):
      Aus der gleitenden Kovarianzmatrix (LL, RR, LR) werden Richtung
      (Panning-Winkel) und Leistung der korrelierten Direktschallquelle sowie
      die Leistung des unkorrelierten Raumanteils geschaetzt.
   3. Rendering je Band:
        - Direktschall wird entsprechend seiner Richtung auf L/C/R verteilt
          (echter, signalabhaengiger Center statt (L+R)/2).
        - gegenphasiger Direktschall (z.B. matrixcodierte Surround-Infos)
          wird nach hinten gelenkt.
        - Raumanteil (Ambience) wird leistungserhaltend auf Front und Rear
          verteilt.
   4. Rear-Kette: Verzoegerung (Praezedenzeffekt), Bandbegrenzung,
      L/R-unterschiedliche Allpass-Dekorrelatoren und ein kleines
      4-Kanal-FDN-Raummodell fuer eine diffuse, umhuellende Raumwirkung.
   5. LFE: Tiefpass 4. Ordnung (Linkwitz-Riley) auf (L+R)/2.


	Front (L / C / R)
	===========================================================================
	UPMIX_CENTER_AMOUNT         0.8f        // 0 = kein Center (Phantommitte bleibt in L/R), 1 = Mitte voll in C
	UPMIX_FRONT_WIDTH           1.0f        // <1 = Quellen Richtung Mitte, >1 = breiter (max. sinnvoll ~1.3)
	UPMIX_PRIMARY_GAIN          1.0f        // Pegel Direktschall
	UPMIX_FRONT_AMBIENCE        0.7071f     // Anteil Raumanteil in L/R
	UPMIX_ANTIPHASE_TO_REAR     0.8f        // 0..1: Anteil gegenphasiger Quellen, der nach hinten wandert

	Rear (SL / SR)
	===========================================================================
	UPMIX_REAR_AMBIENCE         0.7071f     // Anteil Raumanteil in SL/SR
	UPMIX_REAR_DIRECT   		0.3f		// 0..1: Mindestanteil Direktschall in SL/SR
	UPMIX_REAR_DELAY_MS         12.0f       // Verzoegerung Rear (Praezedenzeffekt), 5..20 ms
	UPMIX_DECORR_GAIN           0.5f        // Allpass-Koeffizient der Dekorrelatoren (0..0.7)

	Raummodell (FDN), speist vor allem die Rears
	===========================================================================
	UPMIX_REVERB_SEND           0.5f        // Eingangspegel ins Raummodell (aus dem Rear-Signal)
	UPMIX_REVERB_RT60_S         0.8f        // Nachhallzeit in s
	UPMIX_REVERB_REAR           0.35f       // Nachhallpegel in SL/SR
	UPMIX_REVERB_FRONT          0.10f       // Nachhallpegel in L/R
*/

#include "fxBase.h"

#if FX_USE_UPMIXER == 1

// ---------------------------------------------------------------------------
// Biquad (Transposed Direct Form II)
// ---------------------------------------------------------------------------
typedef struct { float b0, b1, b2, a1, a2; } BiquadCoef;
typedef struct { float z1, z2; } BiquadState;

// ===========================================================================
// Analyse / Trennung / Parameter
// ===========================================================================
#define UPMIX_NUM_BANDS             8           // Anzahl Frequenzbaender (Trennfrequenzen = NUM_BANDS-1)
#define UPMIX_XOVER_FREQS           { 100.0f, 250.0f, 500.0f, 1000.0f, 2000.0f, 4000.0f, 8000.0f }
#define UPMIX_ANALYSIS_TAU_MS       30.0f       // Zeitkonstante der Kovarianz-Schaetzung (kleiner = schneller, unruhiger)
#define UPMIX_AMB_GAIN_MAX          2.0f        // max. Nachverstaerkung des extrahierten Raumanteils

#define UPMIX_REAR_HP_HZ            80.0f       // Hochpass Rear (kein Bass von hinten)
#define UPMIX_REAR_LP_HZ            9000.0f     // Tiefpass Rear (Entfernungs-/Luftdaempfung)
#define UPMIX_REVERB_DAMP_HZ        5000.0f     // Hochfrequenzdaempfung im Nachhall
#define UPMIX_LFE_FREQ_HZ           120.0f      // Trennfrequenz LFE (LR4)

// ---------------------------------------------------------------------------
// interne Konstanten
// ---------------------------------------------------------------------------
#define UPMIX_EPS               	1.0e-12f

#define NB                      	UPMIX_NUM_BANDS
#define NCOEF                   	10      // 5 Busse (L, R, C, SL, SR) x 2 Eingaenge (L, R)

#define UPMIX_REAR_DELAY_MS_MAX		20.0f
#define REAR_DELAY_LEN_MAX      	((int)(UPMIX_REAR_DELAY_MS_MAX * SAMPLERATE_MAX / 1000.0f) + 1)

// Dekorrelations-Allpaesse (Laengen in Samples, L/R bewusst verschieden)
#define AP_NUM                  	3
#define AP_L0 223
#define AP_L1 367
#define AP_L2 491
#define AP_R0 251
#define AP_R1 337
#define AP_R2 523

// FDN-Laengen (Primzahlen, ~30..58 ms bei 48 kHz)
// laengere Leitungen = hoehere Modendichte = weniger "blechern"
#define FDN_N                   	4
#define FDN_L0 1433
#define FDN_L1 1867
#define FDN_L2 2287
#define FDN_L3 2801

// Diffusor des Raummodells
#define UPMIX_CLEAR_PER_BLOCK       1024
#define UPMIX_DIFF_IN_G             0.70f       // Eingangs-Diffusion (0.5..0.75, 0 = aus)
#define UPMIX_DIFF_LOOP_G           0.50f       // Diffusion in der Rueckkopplung (0.3..0.6, 0 = aus)
#define DIFF_IN_N                   4
#define DIFF_IN_L0 139
#define DIFF_IN_L1 107
#define DIFF_IN_L2 379
#define DIFF_IN_L3 277
#define DIFF_LOOP_L0 233
#define DIFF_LOOP_L1 307
#define DIFF_LOOP_L2 389
#define DIFF_LOOP_L3 449

const int apLenL[AP_NUM] = { AP_L0, AP_L1, AP_L2 };
const int apLenR[AP_NUM] = { AP_R0, AP_R1, AP_R2 };
const int fdnLen[FDN_N] = { FDN_L0, FDN_L1, FDN_L2, FDN_L3 };
const int diffInLen[DIFF_IN_N] = { DIFF_IN_L0, DIFF_IN_L1, DIFF_IN_L2, DIFF_IN_L3 };
const int diffLoopLen[FDN_N] = { DIFF_LOOP_L0, DIFF_LOOP_L1, DIFF_LOOP_L2, DIFF_LOOP_L3 };

class fxUpmixer : public fx {
    public:
        fxUpmixer(int fxSlot, float* inBuf[], float* outBuf[], int channelMode);
        ~fxUpmixer();
        void rxData(float data[], int len);
        fxType getType() { return FX_UPMIXER; };
        void process();
        void computeTargets(float* t, float covLL, float covRR, float covLR, float coefCur[]);
    private:
        float* __restrict _bufIn[2];
        float* __restrict _bufOut[6];

        float* apBufL0;
		float* apBufL1;
		float* apBufL2;
        float* apBufR0;
        float* apBufR1;
        float* apBufR2;

		float* fdnBuf0;
		float* fdnBuf1;
		float* fdnBuf2;
		float* fdnBuf3;

		float* rearDelayL;
		float* rearDelayR;

		// Diffusor-Puffer (SDRAM)
		float* diffInBuf[DIFF_IN_N];
		float* diffLoopBuf[FDN_N];
		int diffInIdx[DIFF_IN_N];
		int diffLoopIdx[FDN_N];

		float* _extMem;
		int _extMemSize;
		int _extMemClearPos;

		int _delayLineHead;

		// ---------------------------------------------------------------------------
		// Zustaende
		// ---------------------------------------------------------------------------
		// Bandaufteilung
		BiquadCoef  xoverCoef[NB - 1];
		BiquadState xoverStL[NB - 1];
		BiquadState xoverStR[NB - 1];

		// Kovarianz je Band (geglaettet) und Akkumulatoren des laufenden Blocks
		float covLL[NB], covRR[NB], covLR[NB];
		float accLL[NB], accRR[NB], accLR[NB];
		float covAlpha;

		// Mischkoeffizienten je Band: aktuell (gerampt), Ziel und Schrittweite
		float coefCur[NB][NCOEF];
		float coefTgt[NB][NCOEF];
		float coefStep[NB][NCOEF];

		// Rear-Kette
		int   rearDelayIdx;
		BiquadCoef  rearHpCoef, rearLpCoef;
		BiquadState rearHpStL, rearHpStR, rearLpStL, rearLpStR;

		int apIdxL[AP_NUM], apIdxR[AP_NUM];

		// Raummodell (FDN)
		int   fdnIdx[FDN_N];
		float fdnGain[FDN_N];
		float fdnLp[FDN_N];
		float fdnDamp;

		// LFE (Linkwitz-Riley 4. Ordnung = 2x Butterworth 2. Ordnung)
		BiquadCoef  lfeCoef;
		BiquadState lfeSt1, lfeSt2;
		
		// upmixer-parameters
		float paramCenterAmount;
		float paramFrontWidth;
		float paramPrimaryGain;
		float paramFrontAmbience;
		float paramAntiphaseToRear;

		float paramRearAmbience;
		float paramRearDirect;
		int paramRearDelayLength;
		float paramDecorrelationGain;
		float paramReverbSend;

		float paramReverbRT60;
		float paramReverbRear;
		float paramReverbFront;
};
#endif

#endif /* __FXUPMIXER_H_ */
