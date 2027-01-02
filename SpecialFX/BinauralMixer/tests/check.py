#!/usr/bin/env python3
"""Compares the output of the simulator with the original measurements of the dummy head.

  python run_sim.py test_directions > directions.txt
  python check.py directions directions.txt D1_48K_24bit_256tap_FIR_SOFA.sofa
  python run_sim.py test_movement -DPART=1 > move1.txt        (PART = 0 ... 5)
  python check.py movement move1.txt -60      (PART 3-5: -45)
  python run_sim.py test_reverb -DTIME=0.5f > reverb.txt
  python check.py reverb reverb.txt 0.5

The last value of "movement" is the limit in dB for noise beside the sine. Continuous movements must be below -60 dB.
Jumps of a source (PART 3-5) produce about -50 dB during the 100 ms of the fast movement.

Needs numpy, scipy and h5py."""

import struct, sys
from pathlib import Path
import numpy as np

POS = [
    (0, 0, 1),
    (90, 0, 1),
    (-90, 0, 1),
    (180, 0, 1),
    (0, 90, 1),
    (0, -90, 1),
    (30, 0, 1),
    (-30, 0, 1),
    (37, 22, 1),
    (-128, -33, 1),
    (157, 51, 1),
    (-8, -67, 1),
    (285, 8, 1),
    (30, 0, 2),
    (30, 0, 10),
    (0, 0, 0.3),
]


def load(name):
    rows = [l.split() for l in Path(name).read_text().splitlines()]
    rows = [r for r in rows if len(r) == 16 and all(len(x) == 8 for x in r)]
    blocks = np.array(
        [[struct.unpack(">f", bytes.fromhex(x))[0] for x in r] for r in rows]
    )
    return blocks.reshape(-1, 2, 8).transpose(0, 2, 1).reshape(-1, 2)


def directions(name, sofa):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
    import make_hrtf as mk

    data = mk.Hrtf(sofa)
    ir = load(name).reshape(16, 128, 2)
    centers = 200 * 2 ** (np.arange(19) / 3)  # up to 12.7 kHz
    bands = [
        b
        for b in (
            (mk.FREQ >= c * 2 ** (-1 / 6)) & (mk.FREQ < c * 2 ** (1 / 6))
            for c in centers
        )
        if b.any()
    ]
    ok = True
    print(" az   el  dist | error left / right [dB rms] | ITD DSP / measured [us]")
    for i, (az, el, dist) in enumerate(POS):
        gain = (1 / max(dist, 1)) * (0.5 if i == 12 else 1)
        air = 10 ** (-0.015 * max(dist - 1, 0))
        c = np.cos(2 * np.pi * 10000 / 48000)
        if air < 1:
            k = (1 - c * air) / (1 - air)
            p = k - np.sqrt(k * k - 1)
        else:
            p = 0
        w = 2 * np.pi * mk.FREQ / mk.FS
        lp = (1 - p) ** 2 / (1 - 2 * p * np.cos(w) + p * p)
        rms, delay = [], []
        for ear, a in ((0, az), (1, -az)):
            got = np.abs(np.fft.rfft(ir[i, :, ear], mk.NFFT)) ** 2
            ref = (data.magnitude(a, el) * gain) ** 2 * lp
            err = np.array(
                [10 * np.log10(got[b].mean() / ref[b].mean()) for b in bands]
            )
            rms.append(np.sqrt((err**2).mean()))
            # delay besides the minimum phase part, same method as for the measurement
            n = 8192
            f = np.fft.rfftfreq(n, 1 / mk.FS)
            mp = mk.min_phase(np.abs(np.fft.rfft(ir[i, :, ear], mk.NFFT)), 256)
            x = np.fft.irfft(
                np.fft.rfft(ir[i, :, ear], n)
                * np.conj(np.fft.rfft(mp, n))
                * ((f > 300) & (f < 3000)),
                8 * n,
            )
            delay.append(np.argmax(x) / (8 * mk.FS))
        itd, ref = (delay[1] - delay[0]) * 1e6, data.itd(az, el) * 1e6
        good = max(rms) < 2.0 and abs(itd - ref) < 80
        ok &= good
        print(
            f"{az:4} {el:4} {dist:5} | {rms[0]:5.2f} / {rms[1]:5.2f} | {itd:6.0f} / {ref:6.0f} {'' if good else '  <-- FAILED'}"
        )
    return ok


def movement(name, limit):
    y = load(name)
    assert len(y) == 3200 and np.isfinite(y).all()
    ok = True
    for ear in (0, 1):
        # energy outside of 1 kHz +- 400 Hz compared with the sine: clicks are broadband
        spec = np.abs(np.fft.rfft(y[:, ear] * np.blackman(len(y)))) ** 2
        f = np.fft.rfftfreq(len(y), 1 / 48000)
        noise = 10 * np.log10(spec[abs(f - 1000) > 400].sum() / spec.sum())
        level = [
            20 * np.log10(np.sqrt(2) * np.std(y[i : i + 480, ear]))
            for i in range(0, 3200 - 479, 480)
        ]
        ok &= noise < limit
        print(
            f"{'left ' if ear == 0 else 'right'}: distortion {noise:6.1f} dB, level {' '.join(f'{x:.1f}' for x in level)} dB, max. step {np.abs(np.diff(y[:, ear])).max():.3f}"
        )
    return ok


def reverb(name, time):
    """Compares the decay with the design: 8 lines with a lowpass each, see reverb.cpp"""
    rows = np.array(
        [
            [float(x) for x in l.split()[2:]]
            for l in Path(name).read_text().splitlines()
            if l.startswith("section")
        ]
    )
    first = 10  # the noise ends at section 4, the longest line is 74 ms
    decay = 10 * np.log10(rows[first:, 0] + rows[first:, 1])
    t = np.arange(len(decay)) * 0.01
    measured = -60 / np.polyfit(t, decay, 1)[0]

    w = np.linspace(0.001, np.pi, 1000)
    delays = np.array([1433, 1637, 1871, 2113, 2411, 2741, 3121, 3557])
    exponent = -6.9077553 * delays / (time * 48000)
    ratio = np.exp(exponent * (1 / 0.4 - 1))
    damp = ((1 - ratio) / (1 + ratio))[:, None]
    gain = (
        np.exp(exponent)[:, None]
        * (1 - damp)
        / np.sqrt(1 - 2 * damp * np.cos(w) + damp**2)
    )
    per_second = (
        20 * np.log10(gain).sum(axis=0) / delays.sum() * 48000
    )  # dB/s for every frequency
    noise = 10 * np.log10(
        np.mean(10 ** (per_second * (t[:, None] + first * 0.01 - 0.04) / 10), axis=1)
    )
    expected = -60 / np.polyfit(t, noise, 1)[0]

    c = abs(rows[4:, 2].sum()) / np.sqrt(rows[4:, 0].sum() * rows[4:, 1].sum())
    print(
        f"parameter {time:.2f} s; white noise: reverb time {measured:.2f} s, by design {expected:.2f} s; correlation left/right {c:.2f}"
    )
    return abs(measured / expected - 1) < 0.15 and c < 0.3


if __name__ == "__main__":
    if sys.argv[1] == "directions":
        result = directions(*sys.argv[2:4])
    elif sys.argv[1] == "reverb":
        result = reverb(sys.argv[2], float(sys.argv[3]))
    else:
        result = movement(sys.argv[2], float(sys.argv[3]))
    print("PASSED" if result else "FAILED")
    sys.exit(not result)
