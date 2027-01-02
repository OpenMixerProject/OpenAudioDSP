#!/usr/bin/env python3
"""Generates src/hrtf_data.cpp/.h from a SOFA file (SimpleFreeFieldHRIR, 48 kHz).

  python make_hrtf.py D1_48K_24bit_256tap_FIR_SOFA.sofa [output directory]

Needs numpy, scipy and h5py. Source of the default data: SADIE II database, subject D1
(Neumann KU100), https://www.york.ac.uk/sadie-project/database.html

Processing:
  1. diffuse-field equalisation (the average over all directions becomes flat -> neutral sound)
  2. head made symmetrical: only the left ear is stored, right ear(az) = left ear(-az)
  3. minimum phase, 64 taps. The interaural delay is removed and calculated by the DSP:
     ITD = r/c * (theta + sin(theta)), theta = lateral angle. r is fitted to the measured data
  4. 16 bit, two taps per word, time-reversed (the FIR reads the input samples forwards)
Conventions: azimuth counterclockwise (90 = left), elevation 90 = above.
"""

import sys
from pathlib import Path
import h5py
import numpy as np
from scipy.optimize import minimize_scalar

FS, TAPS, NFFT, C = 48000, 64, 1024, 343.0
RINGS = [
    (-90, 1),
    (-75, 8),
    (-60, 12),
    (-45, 24),
    (-30, 24),
    (-15, 24),
    (0, 24),
    (15, 24),
    (30, 24),
    (45, 24),
    (60, 12),
    (75, 8),
    (90, 1),
]
FREQ = np.fft.rfftfreq(NFFT, 1 / FS)


def min_phase(mag, taps=TAPS):
    """minimum phase impulse response of a magnitude response (cepstral method)"""
    cep = np.fft.irfft(np.log(np.maximum(mag, 1e-5)))
    cep[1 : NFFT // 2] *= 2
    cep[NFFT // 2 + 1 :] = 0
    h = np.fft.irfft(np.exp(np.fft.rfft(cep)))[:taps].copy()
    fade = 12
    h[-fade:] *= 0.5 + 0.5 * np.cos(np.pi * (np.arange(fade) + 1) / (fade + 1))
    return h


def smooth(power, octaves):
    """fractional octave smoothing of a power spectrum"""
    out = power.copy()
    for i, f in enumerate(FREQ[1:], 1):
        sel = (FREQ >= f * 2 ** (-octaves / 2)) & (FREQ <= f * 2 ** (octaves / 2))
        out[i] = power[sel].mean()
    return out


class Hrtf:
    def __init__(self, sofa):
        with h5py.File(sofa, "r") as f:
            assert float(f["Data.SamplingRate"][0]) == FS, "48 kHz data needed"
            self.ir = f["Data.IR"][()]
            pos = f["SourcePosition"][()]
            self.title = (
                f.attrs["DatabaseName"].decode()
                + " "
                + f.attrs["ListenerShortName"].decode()
            )
        az, el = np.radians(pos[:, 0]), np.radians(pos[:, 1])
        self.xyz = np.stack(
            [np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], 1
        )
        power = np.abs(np.fft.rfft(self.ir, NFFT)) ** 2
        # diffuse field: every measurement is weighted with the area it represents
        probe = np.random.default_rng(1).normal(size=(4000, 3))
        probe /= np.linalg.norm(probe, axis=1)[:, None]
        weight = np.bincount(
            np.argmax(probe @ self.xyz.T, axis=1), minlength=len(pos)
        ) / len(probe)
        diffuse = smooth(np.einsum("m,mef->f", weight, power) / 2, 1 / 3)
        self.eq = 1 / np.sqrt(diffuse)
        self.eq = np.minimum(self.eq, 4 * np.median(self.eq))
        self.power = power

    def nearest(self, az, el):
        a, e = np.radians(az), np.radians(el)
        return int(
            np.argmax(
                self.xyz @ [np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)]
            )
        )

    def magnitude(self, az, el):
        """left ear of the symmetrical, equalised head"""
        p = (
            self.power[self.nearest(az, el), 0] + self.power[self.nearest(-az, el), 1]
        ) / 2
        mag = np.sqrt(p) * self.eq
        # the short measurement is not valid at low frequencies: the head is acoustically small there
        lf = np.clip((FREQ - 100) / 150, 0, 1)
        i = np.searchsorted(FREQ, 250)
        return mag * lf + (1 - lf) * (0.5 + 0.5 * mag[i])

    def itd(self, az, el):
        """measured ITD in seconds that remains besides the minimum phase filters (+ = left ear first)"""
        n = 8192
        band = np.fft.rfftfreq(n, 1 / FS)
        band = (band > 300) & (band < 3000)
        delay = []
        m = self.nearest(az, el)
        for ear in (0, 1):
            h = self.ir[m, ear]
            mp = min_phase(np.abs(np.fft.rfft(h, NFFT)), 256)
            x = np.fft.irfft(
                np.fft.rfft(h, n) * np.conj(np.fft.rfft(mp, n)) * band, 8 * n
            )
            k = int(np.argmax(x))
            delay.append((k if k < 4 * n else k - 8 * n) / (8 * FS))
        return delay[1] - delay[0]


def lateral(az, el):
    return np.arcsin(np.cos(np.radians(el)) * np.sin(np.radians(az)))


def interpolate(table, az, el):
    """same bilinear interpolation as binauralUpdate() on the DSP"""
    pos = (el + 90) / 15
    ring = min(int(pos), len(RINGS) - 2)
    out = np.zeros(TAPS)
    for r, w in ((ring, 1 - (pos - ring)), (ring + 1, pos - ring)):
        count = RINGS[r][1]
        a = (az % 360) / 360 * count
        i = int(a)
        out += w * (
            (1 - (a - i)) * table[r][i % count] + (a - i) * table[r][(i + 1) % count]
        )
    return out


def main():
    data = Hrtf(sys.argv[1])
    out = (
        Path(sys.argv[2])
        if len(sys.argv) > 2
        else Path(__file__).resolve().parents[1] / "src"
    )
    table = [
        [min_phase(data.magnitude(i * 360 / n, el)) for i in range(n)]
        for el, n in RINGS
    ]

    # head radius
    dirs = [
        (az, el)
        for el in (-45, -30, -15, 0, 15, 30, 45, 60)
        for az in range(0, 360, 15)
    ]
    meas = np.array([data.itd(*d) for d in dirs])
    theta = np.array([lateral(*d) for d in dirs])
    model = theta + np.sin(theta)
    radius = minimize_scalar(
        lambda r: np.abs(meas - r / C * model).mean(),
        bounds=(0.05, 0.12),
        method="bounded",
    ).x
    err = (meas - radius / C * model) * 1e6
    print(
        f"{data.title}: head radius {radius * 1000:.1f} mm, max. ITD {radius / C * (np.pi / 2 + 1) * 1e6:.0f} us, "
        f"ITD error median {np.median(np.abs(err)):.0f} us, 95% {np.percentile(np.abs(err), 95):.0f} us"
    )

    # quality of the grid + truncation: error of the magnitude in third octave bands, 200 Hz ... 16 kHz
    centers = 200 * 2 ** (np.arange(20) / 3)
    bands = [(FREQ >= c * 2 ** (-1 / 6)) & (FREQ < c * 2 ** (1 / 6)) for c in centers]
    rng = np.random.default_rng(2)
    for name, pts in (
        ("grid points", [(i * 360 / n, e) for e, n in RINGS for i in range(n)]),
        (
            "random directions",
            [
                (rng.uniform(0, 360), np.degrees(np.arcsin(rng.uniform(-1, 1))))
                for _ in range(300)
            ],
        ),
    ):
        errors = []
        for az, el in pts:
            got = np.abs(np.fft.rfft(interpolate(table, az, el), NFFT)) ** 2
            ref = data.magnitude(az, el) ** 2
            errors.append(
                [10 * np.log10(got[b].mean() / ref[b].mean()) for b in bands if b.any()]
            )
        errors = np.abs(errors)
        print(
            f"{name}: level error in third octaves: mean {errors.mean():.2f} dB, 95% {np.percentile(errors, 95):.2f} dB"
        )

    flat = np.array([h for ring in table for h in ring])
    scale = np.abs(flat).max() / 32767
    ints = np.round(flat / scale).astype(int)[:, ::-1]  # time-reversed
    words = (ints[:, 0::2] & 0xFFFF) | ((ints[:, 1::2] & 0xFFFF) << 16)
    starts = np.cumsum([0] + [n for _, n in RINGS])
    head = (
        "/* Generated by tools/make_hrtf.py - do not edit.\n"
        f" * Head-related impulse responses derived from: {data.title} (KU100 = D1, KEMAR = D2).\n"
        " * Copyright 2018, University of York, licensed under the Apache License, Version 2.0\n"
        " * http://www.apache.org/licenses/LICENSE-2.0   doi:10.3390/app8112029\n"
        " * Modified: diffuse-field equalised, symmetrical, minimum phase, 64 taps, 16 bit. */\n"
    )
    (out / "hrtf_data.h").write_text(
        head
        + f"""#ifndef HRTF_DATA_H_
#define HRTF_DATA_H_

#define HRTF_TAPS			{TAPS}
#define HRTF_RINGS			{len(RINGS)}		// elevation -90 ... 90 degrees
#define HRTF_RING_STEP		15.0f	// degrees between two rings
#define HRTF_DIRECTIONS		{starts[-1]}
#define HRTF_SCALE			{scale:.9e}f
#define HRTF_HEAD_RADIUS	{radius:.5f}f	// meter

typedef struct {{
	int start;	// first direction of the ring in hrtfData
	int count;	// directions per ring, azimuth 0 = front, counterclockwise
}} sHrtfRing;

extern const sHrtfRing hrtfRings[HRTF_RINGS];
// left ear, two 16 bit taps per word (first tap in the lower half), last tap first
extern const int hrtfData[HRTF_DIRECTIONS][HRTF_TAPS / 2];

#endif
"""
    )
    body = (
        head + '#include "hrtf_data.h"\n\nconst sHrtfRing hrtfRings[HRTF_RINGS] = {\n'
    )
    body += (
        "".join(
            f"\t{{{starts[i]}, {n}}},\t// {el} degrees\n"
            for i, (el, n) in enumerate(RINGS)
        )
        + "};\n\n"
    )
    body += '#pragma section("seg_hrtf")\nconst int hrtfData[HRTF_DIRECTIONS][HRTF_TAPS / 2] = {\n'
    for row in words:
        body += "\t{" + ",".join(f"(int)0x{w:08X}" for w in row) + "},\n"
    (out / "hrtf_data.cpp").write_text(body + "};\n")
    print(f"{starts[-1]} directions, {words.size} words, peak {np.abs(flat).max():.3f}")


if __name__ == "__main__":
    main()
