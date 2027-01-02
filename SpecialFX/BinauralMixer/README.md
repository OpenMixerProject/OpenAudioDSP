# DSP2_Neu: binaural mixer for the X32/M32 (ADSP-21371)

Replaces the effect-rack of DSP2. 16 input channels are placed around the listener and mixed to a
stereo signal **for headphones**. The original project in `targets/x32/dsp2` is not changed.

| Channels from DSP1 | Usage |
|---|---|
| 1-16 | sources 0-15 of the binaural mixer |
| 17-24 | as before (i.MX25, AES/EBU, RTA source) |

| Channels to DSP1 | Usage |
|---|---|
| 1-2 | binaural mix left / right (FX return 1-2) |
| 3-8 | silent |
| 9-16 | input 9-16 unchanged: these are the inserts (FX 5-8). The main bus is inserted into FX 8 by default and would be silent otherwise |
| 17-24 | as before (i.MX25, oscillators) |

**Feedback:** with the default routing of OpenMixerControl the sources 15 and 16 receive the main bus. If they are
turned on while the FX return 1 is sent to the main bus, this is a loop. Select other signals in the routing first.

## SPI commands

Same protocol as before: `*`, parameter, values, `#` (32 bit each) with
`parameter = valueCount << 24 | index << 16 | channel << 8 | classId`. All values are 32 bit floats.
The new class is `'b'`, index = first source (0-15). Several sources can follow in one message
(maximum 44 values, i.e. 14 positions).

| Class, channel | Values per source | Meaning |
|---|---|---|
| `'b','p'` | azimuth, elevation, distance | position. Azimuth in degrees: 0 = front, **90 = left**, 180 = back, -90 = right. Elevation -90 (below) ... 90 (above). Distance in meter |
| `'b','a'`, `'b','e'`, `'b','l'` | azimuth, elevation or distance | changes only this value, the others keep the state of a running rotation |
| `'b','v'` | volume | linear, 1.0 = 0 dB, 0 ... 4 |
| `'b','r'` | azimuth speed, elevation speed | automatic rotation in degrees per second (+-1440), 0 0 = stop. With an elevation speed the source moves over the head and under the feet |

| Class, channel | Values (index 0) | Meaning |
|---|---|---|
| `'b','m'` | volume | master volume, linear, 0 ... 4 |
| `'b','d'` | reference distance, rolloff, air absorption | distance model, default 1.0, 1.0, 1.0 |
| `'b','h'` | level, reverb time | room reverb. Level linear 0 (off, default) ... 2, reverb time 0.2 ... 10 seconds (default 1.2) |
| `'b','k'` | yaw, pitch, roll | orientation of the head in degrees, for a head-tracker. Positive = turned left, looking up, tilted to the right shoulder. Default 0, 0, 0 |

Volume = reference / (reference + rolloff * (distance - reference)). Sources closer than the reference
are not amplified. Air absorption 1.0 = 0.15 dB per meter at 10 kHz.

After the start all sources have volume 0 and are located on a circle (22.5 degrees steps, 1 m).
Values outside of the ranges are ignored. New positions are smoothed (time constant 20 ms), so 25-50
messages per second are enough for a movement. The orientation of the head turns the whole scene in
the opposite direction with the same smoothing. `'?','u'` (status, RTA) and `'a','o'` (oscillators) are
unchanged; the commands of the effect-rack (`'f'`) are ignored. DSP_VERSION starts at 2.00.

## Signal processing (src/binaural.cpp)

    in -> volume * distance -> air (lowpass) -+-> delay left  -> FIR 64 taps -> sum left
                                              +-> delay right -> FIR 64 taps -> sum right

- Impulse responses: 210 directions (15 degrees grid), minimum phase, 16 bit, bilinear interpolation
- Time difference of the ears: fractional delay (windowed sinc, 8 taps), maximum 689 us
- Every block the targets of one source are calculated; the values move linearly during 16 blocks (2.7 ms)
- Additional latency: 20 samples (0.4 ms) for a source in front of the listener
- Room (src/reverb.cpp): mono sum of all sources -> 4 allpass filters -> 8 delay lines with feedback
  (30 ... 74 ms), all in the external SDRAM. High frequencies decay faster. With a growing distance the
  signal for the room loses only half of the decibels of the direct sound, so distant sources sound
  more reverberant. The loudness is almost independent of the reverb time

Load in the simulator (44000 cycles per block of 8 samples at 264 MHz, all 16 sources moving):

| | cycles | load |
|---|---|---|
| binaural mixer with reverb | 28714 | 65.3 % |
| complete audio loop with RTA and oscillators (maximum) | 32348 | 73.5 % |

**The simulator does not model the wait states of the SDRAM.** The reverb reads and writes 192 words per
block there, so the load on the real DSP is higher. Check it with the load value of the status message.
Program memory: 3930 of 5290 instructions in block 0. The blocks 1 (signals), 2 (coefficients) and
3 (impulse responses) are data memory. The impulse responses are in the internal memory, because the
boot-kernel cannot initialize the SDRAM. The reverb uses 144 kB
of the 14 MB audio area of the SDRAM.

## Build

Import the folder in CCES as an existing project (`dsp2_binaural`), select **Release** and build.
The result is `Release/dsp2_binaural.ldr`. The messages about `increaseVersion.bat` and `CCES_MMV.exe` can
be ignored (copy both files into `Release` to use them as in the original project).

## Tests

See `tests/run_sim.py` and `tests/check.py`: the complete firmware runs in the CCES simulator, the
output is compared with the original measurements of the dummy head.

    python run_sim.py bench_binaural
    python run_sim.py test_directions -DSMOOTHING_SECONDS=0.004f -DUSE_RTA=0 > directions.txt
    python run_sim.py test_movement -DPART=1 -DUSE_RTA=0 > move1.txt
    python run_sim.py test_reverb -DTIME=0.5f > reverb.txt

## Head-related impulse responses

`src/hrtf_data.*` is generated by `tools/make_hrtf.py` from the SADIE II database, subject D1 (Neumann
KU100), Copyright 2018 University of York, Apache License 2.0
(https://www.york.ac.uk/sadie-project/database.html, doi:10.3390/app8112029). Other SOFA files with
48 kHz, for example D2 (KEMAR) or a real person, can be converted with the same script.
