"""Realistic test noise for the ANC (played on the PC, recorded with sweep_capture.py --noise).

    python3 make_noise.py                 -> snore.wav + room.wav (and a .json layout each)
    python3 make_noise.py --seed 2        -> different breaths / noise, same layout

Both files are about 30 s, so a dual-ANC capture (mode 8, 4 channels, max 32 s) holds
the whole file. 48 kHz, 16 bit, mono, peak about -6 dBFS.

snore.wav  Synthetic snoring, one breath every 3.6-4.6 s. Each snore (inhale, 1.2-1.8 s)
           is a buzz at 60-120 Hz (changing from breath to breath and wobbling within
           one) with harmonics shaped by three throat resonances (~250, 500, 1000 Hz),
           plus turbulent noise that pulses with the buzz: the "breathy" part. A soft
           breath-noise exhale follows. Most energy is below 400 Hz, as in real snoring.
room.wav   Three 8 s segments with 1.5 s silence between them:
             fan     motor hum at 120 Hz + harmonics over low broadband noise
             pink    pink noise, 30 Hz-4 kHz (equal energy per octave)
             rumble  brown noise below ~250 Hz with slow swells, like traffic

The .json next to each file lists its segments; sweep_capture.py --noise reads it (with
--play, or --layout) to report the reduction per segment and per frequency band.

Needs numpy.
"""
import argparse
import json
import wave

import numpy as np

FS = 48000
LEAD_S = 1.0


def shape(n, mag_fn, rng):
    """White noise of n samples through the magnitude response mag_fn(freqs) (FFT
    filtering), scaled to unit RMS."""
    spec = np.fft.rfft(rng.standard_normal(n))
    f = np.fft.rfftfreq(n, 1.0 / FS)
    spec *= mag_fn(f)
    x = np.fft.irfft(spec, n)
    return x / (np.sqrt(np.mean(x ** 2)) + 1e-12)


def resonance(f, fc, q):
    """Magnitude of a 2nd-order band-pass (peak 1 at fc)."""
    f = np.maximum(f, 1e-3)
    return 1.0 / np.sqrt(1.0 + q * q * (f / fc - fc / f) ** 2)


def throat(f):
    """Spectral shape of a snore: tilt above 150 Hz plus three resonances."""
    tilt = 1.0 / np.sqrt(1.0 + (f / 150.0) ** 2)
    return tilt * (1.0 + 2.5 * resonance(f, 250, 2.0) + 1.5 * resonance(f, 500, 3.0)
                   + 0.8 * resonance(f, 1000, 4.0))


def fade(n, attack, release):
    env = np.ones(n)
    a, r = int(attack * FS), int(release * FS)
    env[:a] = 0.5 - 0.5 * np.cos(np.pi * np.arange(a) / a)
    env[n - r:] = 0.5 + 0.5 * np.cos(np.pi * np.arange(r) / r)
    return env


def snore_breath(dur, rng):
    n = int(dur * FS)
    t = np.arange(n) / FS
    f0 = rng.uniform(60, 120)
    # Pitch wobble (2-5 Hz, a few %) and slow drift: snoring is never a steady tone.
    f_inst = f0 * (1.0 + 0.04 * np.sin(2 * np.pi * rng.uniform(2, 5) * t + rng.uniform(0, 6.28))
                   + 0.06 * (t / dur - 0.5))
    phase = 2 * np.pi * np.cumsum(f_inst) / FS
    buzz = np.zeros(n)
    for k in range(1, int(2000 / f0) + 1):
        buzz += throat(np.array(k * f0)) * np.sin(k * phase + rng.uniform(0, 6.28))
    buzz /= np.sqrt(np.mean(buzz ** 2)) + 1e-12
    # Turbulence: band-limited noise, louder at each pulse of the buzz (flutter).
    turb = shape(n, lambda f: throat(f) * resonance(f, 600, 0.7), rng)
    turb *= 0.6 + 0.4 * np.cos(phase)
    mix = buzz + rng.uniform(0.35, 0.7) * turb
    return mix * fade(n, 0.25, 0.35) * rng.uniform(0.6, 1.0)


def make_snore(total_s, rng):
    x = np.zeros(int(total_s * FS))
    t = LEAD_S
    while True:
        period = rng.uniform(3.6, 4.6)
        snore = rng.uniform(1.2, 1.8)
        if t + period > total_s:
            break
        i = int(t * FS)
        b = snore_breath(snore, rng)
        x[i:i + len(b)] += b
        # Exhale: soft breath noise, ~20 dB below the snore.
        ex_n = int(1.0 * FS)
        j = i + len(b) + int(0.3 * FS)
        ex = shape(ex_n, lambda f: resonance(f, 900, 0.5), rng) * fade(ex_n, 0.3, 0.5) * 0.1
        m = max(0, min(ex_n, len(x) - j))
        x[j:j + m] += ex[:m]
        t += period
    return x, [{"name": "snore", "start_s": LEAD_S, "end_s": t}]


def make_room(rng, seg_s=8.0, gap_s=1.5):
    segs = []
    parts = [np.zeros(int(LEAD_S * FS))]
    t = LEAD_S
    n = int(seg_s * FS)
    tt = np.arange(n) / FS

    hum = sum(a * np.sin(2 * np.pi * 120 * k * tt + rng.uniform(0, 6.28))
              for k, a in ((1, 1.0), (2, 0.5), (3, 0.35), (4, 0.2), (6, 0.1)))
    hum /= np.sqrt(np.mean(hum ** 2))
    air = shape(n, lambda f: 1.0 / np.sqrt(1.0 + (f / 300.0) ** 2) * (f > 30), rng)
    fan = 0.8 * hum + 0.6 * air
    pink = shape(n, lambda f: np.where((f > 30) & (f < 4000), 1.0 / np.sqrt(np.maximum(f, 1.0)), 0.0), rng)
    rumble = shape(n, lambda f: (1.0 / np.maximum(f, 15.0)) / np.sqrt(1.0 + (f / 250.0) ** 4) * (f > 20), rng)
    rumble *= 0.55 + 0.45 * np.sin(2 * np.pi * 0.25 * tt + rng.uniform(0, 6.28))   # passing traffic

    for name, sig in (("fan", fan), ("pink", pink), ("rumble", rumble)):
        sig = sig / (np.sqrt(np.mean(sig ** 2)) + 1e-12) * fade(n, 0.3, 0.3)
        parts += [sig, np.zeros(int(gap_s * FS))]
        segs.append({"name": name, "start_s": t, "end_s": t + seg_s})
        t += seg_s + gap_s
    return np.concatenate(parts), segs


def write(path, x, segs, desc):
    x = x / (np.max(np.abs(x)) + 1e-12) * 0.5       # peak -6 dBFS
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(FS)
        w.writeframes((x * 32767).astype("<i2").tobytes())
    with open(path + ".json", "w") as fh:
        json.dump({"file": path, "description": desc, "segments": segs}, fh, indent=1)
    print(f"wrote {path} ({len(x) / FS:.1f} s) and {path}.json: "
          + ", ".join(f"{s['name']} {s['start_s']:.1f}-{s['end_s']:.1f} s" for s in segs))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--snore", default="snore.wav")
    ap.add_argument("--room", default="room.wav")
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)
    x, segs = make_snore(30.0, rng)
    write(args.snore, x, segs, "synthetic snoring")
    x, segs = make_room(rng)
    write(args.room, x, segs, "room noises")


if __name__ == "__main__":
    main()
