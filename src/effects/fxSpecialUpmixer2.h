#ifndef __FXSPECIALUPMIXER2_H_
#define __FXSPECIALUPMIXER2_H_

/*
 * Stereo -> 5.1 Upmixer fuer ADI SHARC ADSP-21371 (266 MHz)
 * ----------------------------------------------------------
 * Machbarkeitsstudie. Verfahren (kein reiner Matrix-Upmix):
 *
 *  1. Bandaufteilung: L/R werden in UPMIX_NUM_BANDS Frequenzbaender zerlegt
 *     (subtraktive Biquad-Kaskade, Summe aller Baender = Eingang, d.h.
 *     perfekte Rekonstruktion bei gleichen Gewichten).
 *  2. Adaptive Primaer/Ambience-Trennung je Band (PCA / Wiener-Filter):
 *     Aus der gleitenden Kovarianzmatrix (LL, RR, LR) werden Richtung
 *     (Panning-Winkel) und Leistung der korrelierten Direktschallquelle sowie
 *     die Leistung des unkorrelierten Raumanteils geschaetzt.
 *  3. Rendering je Band:
 *       - Direktschall wird entsprechend seiner Richtung auf L/C/R verteilt
 *         (echter, signalabhaengiger Center statt (L+R)/2).
 *       - gegenphasiger Direktschall (z.B. matrixcodierte Surround-Infos)
 *         wird nach hinten gelenkt.
 *       - Raumanteil (Ambience) wird leistungserhaltend auf Front und Rear
 *         verteilt.
 *  4. Rear-Kette: Verzoegerung (Praezedenzeffekt), Bandbegrenzung,
 *     L/R-unterschiedliche Allpass-Dekorrelatoren und ein kleines
 *     4-Kanal-FDN-Raummodell fuer eine diffuse, umhuellende Raumwirkung.
 *  5. LFE: Tiefpass 4. Ordnung (Linkwitz-Riley) auf (L+R)/2.
 *
 * Alle klangrelevanten Einstellungen erfolgen ueber die Konstanten unten.
 */

#include "dsp2.h"

#if USE_SPECIAL_UPMIXER == 2

// ===========================================================================
// Allgemein
// ===========================================================================
#define UPMIX_FS                    48000.0f    // Abtastrate in Hz
#define UPMIX_BLOCKSIZE             16          // Samples pro Aufruf von fxUpmixerProcess()

// ===========================================================================
// Analyse / Trennung
// ===========================================================================
#define UPMIX_NUM_BANDS             8           // Anzahl Frequenzbaender (Trennfrequenzen = NUM_BANDS-1)
#define UPMIX_XOVER_FREQS           { 100.0f, 250.0f, 500.0f, 1000.0f, 2000.0f, 4000.0f, 8000.0f }
#define UPMIX_ANALYSIS_TAU_MS       30.0f       // Zeitkonstante der Kovarianz-Schaetzung (kleiner = schneller, unruhiger)
#define UPMIX_AMB_GAIN_MAX          2.0f        // max. Nachverstaerkung des extrahierten Raumanteils

// ===========================================================================
// Front (L / C / R)
// ===========================================================================
#define UPMIX_CENTER_AMOUNT         0.8f        // 0 = kein Center (Phantommitte bleibt in L/R), 1 = Mitte voll in C
#define UPMIX_FRONT_WIDTH           1.0f        // <1 = Quellen Richtung Mitte, >1 = breiter (max. sinnvoll ~1.3)
#define UPMIX_PRIMARY_GAIN          1.0f        // Pegel Direktschall
#define UPMIX_FRONT_AMBIENCE        0.7071f     // Anteil Raumanteil in L/R
#define UPMIX_ANTIPHASE_TO_REAR     0.8f        // 0..1: Anteil gegenphasiger Quellen, der nach hinten wandert

// ===========================================================================
// Rear (SL / SR)
// ===========================================================================
#define UPMIX_REAR_AMBIENCE         0.7071f     // Anteil Raumanteil in SL/SR
#define UPMIX_REAR_DELAY_MS         12.0f       // Verzoegerung Rear (Praezedenzeffekt), 5..20 ms
#define UPMIX_REAR_HP_HZ            80.0f       // Hochpass Rear (kein Bass von hinten)
#define UPMIX_REAR_LP_HZ            9000.0f     // Tiefpass Rear (Entfernungs-/Luftdaempfung)
#define UPMIX_DECORR_GAIN           0.5f        // Allpass-Koeffizient der Dekorrelatoren (0..0.7)

// ===========================================================================
// Raummodell (FDN), speist vor allem die Rears
// ===========================================================================
#define UPMIX_REVERB_ENABLE         1           // 0 = aus (spart ~14 kB RAM und Rechenzeit)
#define UPMIX_REVERB_SEND           0.5f        // Eingangspegel ins Raummodell (aus dem Rear-Signal)
#define UPMIX_REVERB_RT60_S         0.8f        // Nachhallzeit in s
#define UPMIX_REVERB_DAMP_HZ        5000.0f     // Hochfrequenzdaempfung im Nachhall
#define UPMIX_REVERB_REAR           0.35f       // Nachhallpegel in SL/SR
#define UPMIX_REVERB_FRONT          0.10f       // Nachhallpegel in L/R

// ===========================================================================
// LFE
// ===========================================================================
#define UPMIX_LFE_FREQ_HZ           120.0f      // Trennfrequenz LFE (LR4)
#define UPMIX_LFE_GAIN              0.5f        // Pegel LFE

// ===========================================================================
// Ausgangspegel
// ===========================================================================
#define UPMIX_GAIN_FRONT            1.0f
#define UPMIX_GAIN_CENTER           1.0f
#define UPMIX_GAIN_REAR             1.0f

// function prototypes
void fxUpmixerInit(float* inBuf[], float* outBuf[]);
void fxUpmixerProcess();

#endif

#endif /* __FXSPECIALUPMIXER2_H_ */
