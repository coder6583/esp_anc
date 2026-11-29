# ANC firmware: trade-offs and test results

Single-channel feedforward FxLMS ANC on the ESP32-S3 (XIAO) + ADAU1372, mode 4:
reference mic AIN0, error mic AIN1, anti-noise on the R speaker, 48 kHz, 8-sample blocks
(167 µs, budget 40 000 CPU cycles per block = 5 000 per sample).

Changes were added one at a time on top of commit `afa31c0` (the last known-good
version), each tested on the board before the next. Status as of 2026-11-29.

| Step | Change | Commit | Board result |
|---|---|---|---|
| 3a | `lp N`: low-pass the reference, ANC only below N Hz (default 400) | `d16a92b`, `f747b15` | Better on tones 200 Hz – 2 kHz; 400 Hz best overall |
| 3b | DC blocker corner 38 Hz → 3.8 Hz | `e8808cf` | No problems; keeps the 50–100 Hz band |
| 3b′ | Step-size normalization over the low-pass band | `e8808cf` | Converges in < 1 s, not ~12 s |
| 3d | Dilated filter: 128 taps × 8 samples (21 ms), updated every 8 samples; `dil N` | uncommitted | Works; 200 Hz tone ~10–15 dB, same as the old filter; 40 % less CPU |
| — | ANC per-sample code in internal RAM (IRAM) | uncommitted | Audio overruns fixed |
| — | `cap` / `dump` capture + `tools/sweep_capture.py` | uncommitted | Built and checked offline; not yet run on the board |

---

## 1. System measurements

### Speaker → error mic path (from `path`)

| Frequency | 20 Hz | 50 Hz | 100 Hz | 200 Hz | 300 Hz | 500 Hz | 800 Hz | 1 kHz |
|---|---|---|---|---|---|---|---|---|
| Gain (dB) | −38.1 | −34.9 | −29.0 | −19.9 | −13.8 | −6.4 | −1.6 | −0.9 |

The small speaker is 20–35 dB weaker at 50–200 Hz than at 1 kHz. That shapes most of
the trade-offs below: the anti-noise has to work hardest exactly where snoring is.

### Latency

| Stage | Latency | How it is known |
|---|---|---|
| I2S DMA buffering (3 × 8-sample blocks) | 0.50 ms | Firmware design (24 frames) |
| DSP (ANC filter) | < 0.01 ms per sample | ~1 000–1 800 of 5 000 cycles per sample |
| Codec ADC/DAC filters + speaker + air | ~0.75 ms | Remainder of the total |
| **Total (reference mic → anti-noise at error mic)** | **~1.25 ms (60 samples)** | Peak of the calibrated path model |

Consequence: random (broadband) noise can only be cancelled if it reaches the reference
mic > 1.25 ms (≈ 43 cm) before the error mic. Periodic sound (tones, hum, the pitched
part of snoring) is cancelled regardless, by prediction. This matched every test: tones
cancel well, breathy noise does not.

The 60-sample figure is from an earlier calibration; a `?` readout of the path delay
has not been added yet.

### CPU (`TIME` lines, cycles per sample, budget 5 000)

| Configuration | Average | Max per sample | Audio overruns |
|---|---|---|---|
| ANC paused | ~270 | ~1 300 | — |
| 64 adjacent taps (`dil 1`), code in IRAM | ~1 815 | ~2 900 | Slowly rising (~1 per s) |
| 128 × 8 dilated (`dil 8`), code in flash | — | 22 138 | **~60 per s** (93 → 4 738 in 80 s) |
| 128 × 8 dilated (`dil 8`), code in IRAM | **~1 040** | ~3 300 | **Flat** (2 → 2 over 60 s) |

### Power (whole system, from the laptop battery)

`DischargeRate` (Windows, mW) with the board connected vs. not: 34 489 vs. 33 846 mW,
a difference of **~0.64 W**. Single readings only, and the laptop's own draw varies by
±0.5 W, so this is a ballpark, not a measurement. Averaging 2 min per state, repeated
2–3 times, or a USB meter / multimeter in series with VBUS, would give a reliable
figure (method in section 4).

---

## 2. Changes, results and trade-offs

### 3a — Frequency limit (`lp N`, default 400 Hz)

2nd-order Butterworth low-pass on the reference, so W (and the anti-noise) has no
content above the cutoff.

**Results**
- `lp 200` was best for a 200 Hz tone; 400 Hz was best across 200 Hz – 1 kHz tones.
- Tones up to 2 kHz cancelled well.
- Real audio (snoring) was worse than tones: ~2.5 dB on paper, within measurement
  noise. 3 s level windows on a snore recording swing by up to 15 dB, so the result
  was inconclusive.

**Trade-offs**
- Lower cutoff: a single dominant frequency is learned more cleanly, and the ANC stops
  adding sound where it cannot cancel (the source of the earlier "cave" effect). But
  it cuts the harmonics of real sounds.
- Higher cutoff: covers more of a broadband sound, but above ~500 Hz the reference
  rarely leads by enough (causality), so the anti-noise mostly adds sound.
- 400 Hz is the compromise: it covers the snore's fundamental and its first harmonics.

### 3b — DC blocker 38 Hz → 3.8 Hz

The old blocker took ~2 dB off 50 Hz and shifted the phase below ~100 Hz.

**Results:** no rumble, no instability. Calibration afterwards: cal SNR 41–46 dB and
residual −25 to −28 dB, against 22 dB / −7 dB before. The room was also quieter in
those runs, so not all of the improvement can be credited to this change.

**Trade-offs:** small gain on its own, since the speaker is −29 to −35 dB at 50–100 Hz.
It is needed for 3d, which can use that band. Other costs:
- More sensitive to low-frequency bumps and handling noise.
- The blocker settles 10× slower (42 ms), so the calibration's silent background
  measurement now starts later (250 ms, not 125 ms).

### 3b′ — In-band step normalization

The step size was normalized with the speaker path's all-band gain. With `lp 400` the
filter only sees 50–400 Hz, where the path is 15–25 dB weaker, so every step was
~13× too small.

**Results: 50–400 Hz steady noise test**

| | Before | After |
|---|---|---|
| `xf` vs. floor | −37.3 / −26.2 dB (11 dB below) | −30.3 / −35.9 dB (above) |
| Convergence | No effect for ~12 s, then ~5 dB | Immediate |
| Reduction (error mic) | ~5 dB after 12 s | ~0 dB in level, 2.5 dB vs. ref |
| Anti-noise / clipping | — | −34.1 dBFS / 0 % |
| By ear | — | Sounded better: pitched parts cancelled, breathy parts did not |

In the host simulation (200 Hz tone, weak low-frequency path, `lp 400`), the reduction
2–3 s after start went from 9.9 dB to 41.6 dB.

**Trade-offs**
- At low frequencies each step is now 10–30× larger: fast convergence, but more
  filter jitter on random noise, which can cancel out the gain.
- Still worth keeping: once convergence was fast, the remaining limit was clearly
  causality / filter length, not speed.
- The floor depends on how quiet the room is during calibration. One calibration in a
  louder room set it to −53 dB, against −61 to −68 dB normally. If a test sound is
  quiet, `xf` can sit below the floor and learning slows. Check that `xf` > floor in
  `?`; if not, recalibrate (`cal`) in a quiet moment.

### 3d — Dilated filter (128 taps × 8 samples, 21 ms)

- The taps are 8 samples apart, so the filter spans 21 ms instead of 1.3 ms. That is
  long enough to shape 50–400 Hz through the weak speaker and to predict quasi-periodic
  sound (snore harmonics repeat every 7–20 ms).
- The filter is updated every 8 samples, so the filtered reference is only computed
  on those samples.
- The spacing follows `lp`:
  - `lp 400`/`lp 1000` → 8; `lp 2000` → 6; `lp 3000` → 4.
  - `lp 0` → the original 64 adjacent taps.
- `dil N` caps the spacing (`dil 1` = the original filter) for A/B tests.

**Results**

*Host simulation:* snore-like sound (95 Hz with ±3 % pitch wobble, 6 harmonics, breath
envelope, breathy noise), weak low-frequency path, reference too late for causal
cancellation.

| Filter | Reduction |
|---|---|
| 64 adjacent taps | −2.6 dB (worse than off) |
| 128 × 8 dilated | **+10.3 dB**, no resets |

*Board, 200 Hz tone (mic1 ≈ −41 dBFS), ANC on:*

| Filter | Error mic relative to reference |
|---|---|
| `dil 1` | −15.5 dB |
| `dil 8` | −15.1 / −16.6 dB |

The two filters are equal on a pure tone. That is expected: one tone only needs a gain
and a phase, which the short filter already provides.

*Board, ANC paused vs. on, same 200 Hz tone.* Error and reference levels are in dBFS;
"rel" is error minus reference.

| | ANC on: ref / error (rel) | ANC paused: ref / error (rel) | Reduction (rel off − rel on) |
|---|---|---|---|
| `dil 1` | −41.0 / −56.5 (−15.5) | −37.8 / −38.0 (−0.2); −37.9 / −42.9 (−5.0) | **~10–15 dB** |
| `dil 8` | −41.2 / −57.8 (−16.6); −40.2 / −55.3 (−15.1) | −40.6 / −44.6 (−4.0); −40.5 / −45.0 (−4.5) | **~11–12 dB** |

**Conclusion: on a pure 200 Hz tone the two filters perform the same, ~10–15 dB.** The
difference between them is smaller than the spread of the measurement.

**Caveats**
- The paused readings vary by ~5 dB within one run (−38.0 to −42.9 dBFS at the error
  mic, at the same reference level). With ANC paused the filter does nothing, so this
  is the acoustics changing: the tone source, a standing wave, or someone moving. That
  spread limits how finely the filters can be compared this way.
- `?` reported "reduction 23.7 dB" (`dil 1`) and "17.1 dB" (`dil 8`). Both used the
  same stored ON level, −61.7 dBFS, which is the last ON window of the `dil 8` run,
  so the `dil 1` figure compares against a different run. Its `vs ref` (−0.9 to
  −5.7 dB) has the same problem. The numbers in the table are worked out from readings
  taken in the same run as each other.
- For a cleaner comparison, use the sweep script with `dil 1` and then `dil 8`
  back-to-back, without moving anything in between: same tone order, automatic on/off.

**Trade-offs**
- **Good:**
  - Long enough for low frequencies and quasi-periodic sound.
  - ~40 % less CPU (1 040 vs. 1 815 cycles per sample).
  - No overruns once in IRAM.
- **Bad:**
  - Taps 8 samples apart only work on a band-limited reference. Without `lp` it falls
    back to the 64-tap filter.
  - Convergence is somewhat slower on a new sound (simulation: ~0.35 s time constant).
  - Changing `dil` or `lp` restarts the filter from zero.
- **Untested on the board:** real snoring and broadband noise, the cases it is designed
  for (deferred; see section 5).

### IRAM — per-sample ANC code in internal RAM

With 3d, about 1 block in 100 overran its 167 µs. Both cores share the flash cache, and
whenever core 0 logged (`TIME`, `ANC,on`, `?`) it evicted the ANC code, so the next
sample stalled while that code reloaded.

**Fix:** the ANC per-sample functions are marked `IRAM_ATTR` (`ANC_RAMFUNC` in
`anc.c`).

| | Before | After |
|---|---|---|
| Overruns | ~60 per s | Flat |
| Slowest ANC sample | 22 138 cycles | 4 217–7 403 cycles |
| Slowest calibration sample | 22 768 cycles | 15 340 cycles |

**Trade-off:** ~4 KB more internal RAM (DIRAM 33 % used). The audio task's own frame
code is still in flash, so the 64-tap path (`dil 1`) still overruns occasionally, as
it always did (~110 per run before these changes).

### Capture tool (`cap N` / `dump`, `tools/sweep_capture.py`)

Records the reference and error mic while ANC runs, toggling ANC every 2 s, then sends
the data to the PC. The script turns it into WAV files and a reduction-per-frequency
table.

**Trade-offs**
- 24 kHz (pairs of samples averaged, −0.5 dB at 5 kHz) and 16-bit, to fit 64 s in
  ~6 MB of PSRAM.
- The main loop is blocked during the dump (~10–30 s); audio keeps running.
- Not yet run on the board. The analysis recovered known reductions exactly on
  synthetic data, and the firmware's encoding matched the script's decoder.

---

## 3. Physical limits (not fixable in firmware)

- **Causality.** Random noise needs the reference mic ~43 cm upstream of the error mic.
  The current layout cannot do this, so only predictable (periodic) sound is
  cancelled. The steady-noise test showed the typical signature: fast convergence, very
  little anti-noise, ~0 dB.
- **Speaker size.** −20 to −35 dB at 50–200 Hz. Loud low-frequency sound needs more
  anti-noise than the −12 dBFS output limit (`max_out` 0.25) allows. That limit is
  kept for hearing safety.
- **Quiet zone.** At 400 Hz it is only a few cm around the error mic. The error mic
  reading and what an ear nearby hears can differ.

---

## 4. How to test

All commands are typed into the serial monitor. `?` prints the status; the important
lines are `ANC filter`, `mic2 on / paused`, `reduction (vs ref)`, `anti-noise`,
`clipping`, `xf / floor`, `resets` and `overruns`.

**Basic health check after flashing**
1. Let it calibrate. Check cal SNR > ~20 dB and residual < ~−10 dB.
2. Type `?` twice, a minute apart: `overruns` must not climb.
3. With sound playing, `xf` must be above `floor`.

**Tone test**
1. Play a tone loud enough that mic1 reads ~−40 dBFS or more. At −55 dBFS it is at
   the room background and nothing can be measured.
2. Wait 5 s. Press **D6** (pause) and wait for 2–3 `ANC,off` lines. Press D6 again and
   wait for 2–3 `ANC,on` lines. Then type `?`.
3. `ANC,off` / `ANC,on` lines are in tenths of a dB (−611 = −61.1 dBFS).
4. Compare filters with `dil 1` vs. `dil 8`, and cutoffs with `lp N`.

**Frequency sweep** (5 000, 4 000, 2 000, 1 000, 500, 200, 50 Hz)
1. Make the tone file once: `python tools/sweep_capture.py --make-wav sweep_tones.wav`.
2. Close the serial monitor, then run (from WSL, using the ESP-IDF Python, which has
   pyserial):
   `~/.espressif/tools/python/v6.1.1/venv/bin/python tools/sweep_capture.py /dev/ttyACM0 --play sweep_tones.wav --out <name>`
3. Press Enter. The board starts recording and the laptop plays the sweep about 2 s
   later. Without `--play`, start the file yourself straight after Enter.
4. Outputs: `_ref.wav`, `_err.wav`, `_both.wav`, `_events.csv`, `_summary.csv`, and
   `_plot.png` if matplotlib is installed.
5. Run it once with `lp 400` and once with `lp 0`. With `lp 400` the ANC deliberately
   does almost nothing above ~400 Hz.
6. If a transfer fails, `--dump-only` fetches it again; `--analyze <prefix>` re-runs
   the analysis.

**Steady broadband test**
- Play `noise_50-400Hz_60s.wav` (generated, not committed), alternating ANC every
  30 s with D6.
- Use the power-average of the readings, not single windows.

**Power**
- Easiest: a USB meter, or a multimeter in series with the cable's red (VBUS) wire,
  current range, 10 A jack first. W = V × A.
- Software only: average `DischargeRate` for 2 min with the board plugged in and
  2 min unplugged, on battery, repeated 2–3 times.

**Host simulation (no board)**
```
gcc -O2 -Wall -Wextra -Imain test/host/anc_test.c main/anc.c -lm -o build/anc_test && build/anc_test
```

---

## 5. Open items

- Run the sweep on the board, with `lp 400` and with `lp 0` (and `dil 1` vs. `dil 8`).
- `dil 1` vs. `dil 8` on tones: both ~10–15 dB at 200 Hz. A back-to-back sweep would
  settle smaller differences.
- Snoring test with `dil 1` vs. `dil 8`: deferred. The sample recording is short and
  impractical to test with.
- Next algorithm steps, one at a time:
  - 3c: error weighting (penalise anti-noise where it cannot cancel).
  - 3e: lower leak and a noise gate for gaps between sounds.
  - 3f: band-limited calibration.
- Optional: a `?` readout of the measured path delay (latency) for the slides.
- Commit the 3d + IRAM + capture changes once the sweep confirms them.
