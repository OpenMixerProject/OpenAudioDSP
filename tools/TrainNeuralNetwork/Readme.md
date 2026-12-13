# Training environment for fxDeFeedback v2

No PyTorch needed: only `g++` and `python3` with `numpy`.

The features are calculated by the **original plugin code** (`../src/fxDeFeedback.cpp`, compiled with
`-DDFB_PC_TEST`), so training and DSP always use exactly the same feature extraction.

## 1. Build the testbench

    sh build.sh          # creates ./dfb_sim

## 2. Create training data

Synthetic (music + simulated acoustic feedback loop, labels are generated automatically):

    ./dfb_sim synthfeatures train.csv 200
    ./dfb_sim synthfeatures val.csv 40 1000      # validation with other seeds

Your own recordings (pairs: clean audio / same audio with feedback, same length, same alignment):

    ./dfb_sim wavfeatures audio_ref.wav audio_500Hz.wav my.csv     # appends to my.csv
    ./dfb_sim wavfeatures audio_ref.wav audio_1000Hz.wav my.csv

Labels: a track is positive if the disturbed file is > 10 dB above the clean file at this frequency,
negative below 4 dB, in between it is skipped. Positive examples are limited to the first 1.5 s after the
feedback has risen above the music at this frequency, because the plugin has to act during the build-up phase.
For best results use **real feedback recordings**: record the mic signal while slowly raising the gain until it
starts to howl, plus a recording of the same performance at low gain (or the dry signal from the console).
Pure added sine beeps (like in v1) only teach "steady tone = feedback" and increase false triggers on music.

## 3. Train

    python3 trainFeatures.py train.csv my.csv --val val.csv --out fxDeFeedback_coeffs.h

`--negweight` (default 2) weights false triggers more strongly. Copy the generated `fxDeFeedback_coeffs.h` to
`src/effects/` in OpenAudioDSP and rebuild the testbench to check the result.

## 4. Test

    ./dfb_sim fftcheck                       # FFT of the plugin vs. reference DFT
    ./dfb_sim sweep 12                       # added stable gain in 12 simulated rooms
    ./dfb_sim music 10                       # false triggers in 10 minutes of music without feedback
    ./dfb_sim loop 5 3 out.wav [nosupp]      # one room, +5 dB above MSG, writes the speaker signal
    ./dfb_sim process in.wav out.wav         # open loop, like de_feedback_test of v1

Parameters for experiments via environment: `DFB_SENS=0.3 DFB_DEPTH=-12 DFB_HOLD=5 ./dfb_sim sweep 8`

## Files

- `dfb_sim.cpp` – testbench, WAV I/O, synthetic music, room simulation, feature export
- `trainFeatures.py` – numpy MLP training (Adam, class weighting) and header export
- `pc/` – PC stubs of `dsp2.h`/`defines.h`, plus copies of `fxBase` and `helperFcn` from OpenAudioDSP
