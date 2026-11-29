"""Frequency sweep test for the ANC (mode 4): record the reference mic ("incoming") and
the error mic while test tones play, with ANC switching off and on, and measure the
reduction at each frequency.

1. Make the sweep file once (7 tones, 8 s each, 0.5 s gaps, 1 s silence first):
       python sweep_capture.py --make-wav sweep_tones.wav
2. Board in mode 4, calibrated. Close the idf.py / VS Code serial monitor (it holds the
   port), then:
       python sweep_capture.py /dev/ttyACM0            (Windows: COM5 or similar)
   Press Enter, then start playing sweep_tones.wav straight away. The board records
   64 s; ANC starts paused and toggles every 2 s, so every tone gets off and on stretches.
3. Results, named sweep_<date-time> unless --out is given:
       <out>_ref.wav, <out>_err.wav   each mic alone (24 kHz, 16 bit)
       <out>_both.wav                 stereo: left = reference, right = error mic
       <out>_events.csv               ANC on/off changes (time in s)
       <out>_summary.csv              per frequency: levels with ANC off / on, reduction
       <out>_plot.png                 if matplotlib is installed

   --dump-only fetches the last capture again (if a transfer failed); --analyze PREFIX
   re-runs the analysis on saved WAVs + events.

Needs pyserial (capture only). numpy and matplotlib are used if installed, not required.
"""
import argparse
import base64
import csv
import math
import struct
import sys
import time
import wave

FREQS = [5000, 4000, 2000, 1000, 500, 200, 50]
TONE_S = 8.0
GAP_S = 0.5
LEAD_S = 1.0
WIN_S = 0.25       # analysis window
SETTLE_S = 0.75    # ignored after each ANC on/off change (convergence, fades)

try:
    import numpy as np
except ImportError:
    np = None


def make_wav(path, fs=48000, amp=0.5):
    fade = int(0.02 * fs)
    frames = bytearray()
    frames += b"\0\0" * int(LEAD_S * fs)
    for f in FREQS:
        n = int(TONE_S * fs)
        for i in range(n):
            g = min(1.0, i / fade, (n - 1 - i) / fade)
            v = int(32767 * amp * g * math.sin(2 * math.pi * f * i / fs))
            frames += struct.pack("<h", v)
        frames += b"\0\0" * int(GAP_S * fs)
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(fs)
        w.writeframes(bytes(frames))
    print(f"wrote {path}: {len(FREQS)} tones {FREQS} Hz, {TONE_S:g} s each, "
          f"{len(frames) / 2 / fs:.1f} s total")


def open_port(port, timeout):
    """Open the ESP32-S3 USB Serial/JTAG port without resetting the chip (DTR/RTS low)."""
    import serial
    s = serial.Serial()
    s.port = port
    s.baudrate = 115200
    s.timeout = timeout
    s.dtr = False
    s.rts = False
    s.open()
    return s


def start_playback(path):
    """Play a WAV on the PC's speakers without waiting. Windows: winsound; WSL: the
    Windows player through powershell.exe; Linux/macOS: aplay / afplay."""
    import os
    import platform
    import shutil
    import subprocess
    if not os.path.exists(path):
        sys.exit(f"--play: {path} not found (make it with --make-wav)")
    if platform.system() == "Windows":
        import winsound
        winsound.PlaySound(os.path.abspath(path), winsound.SND_FILENAME | winsound.SND_ASYNC)
        return None
    if shutil.which("powershell.exe"):   # WSL
        win = subprocess.run(["wslpath", "-w", os.path.abspath(path)], capture_output=True,
                             text=True, check=True).stdout.strip()
        return subprocess.Popen(["powershell.exe", "-NoProfile", "-Command",
                                 f"(New-Object Media.SoundPlayer '{win}').PlaySync()"],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for cmd in (["aplay", "-q", path], ["afplay", path]):
        if shutil.which(cmd[0]):
            return subprocess.Popen(cmd)
    sys.exit("--play: no audio player found; play the file yourself instead")


_rx = bytearray()   # bytes received but not yet returned as a line


def read_line(s, deadline):
    """Next complete line, or None at the deadline. pyserial's readline() returns half a
    line when its timeout expires mid-line (the USB link, especially through WSL, pauses
    now and then), so lines are assembled here and only whole ones are returned."""
    while True:
        i = _rx.find(b"\n")
        if i >= 0:
            line = bytes(_rx[:i])
            del _rx[:i + 1]
            return line.decode("ascii", "replace").strip()
        if time.time() >= deadline:
            return None
        chunk = s.read(max(1, s.in_waiting))
        if chunk:
            _rx.extend(chunk)


class DumpError(Exception):
    pass


def wait_for(s, key, seconds):
    deadline = time.time() + seconds
    while True:
        line = read_line(s, deadline)
        if line is None:
            sys.exit(f"timed out waiting for {key}")
        if key in line:
            return line
        if "W (" in line or "E (" in line:
            print("board:", line)


def fetch(s):
    """Send "dump" and decode the capture. Returns (rate, ref, err, events, info)."""
    time.sleep(0.5)            # let anything still arriving (logs, a cut-off dump) land
    s.reset_input_buffer()
    _rx.clear()
    s.write(b"dump\r\n")
    # A retry can arrive while the board is still sending the previous dump: it answers
    # once that one ends, so allow for a full transfer before the new header.
    deadline = time.time() + 120
    header = None
    while header is None:
        line = read_line(s, deadline)
        if line is None:
            sys.exit("no CAP,begin from the board (is it in mode 4 with a capture?)")
        if line.startswith("CAP,begin"):
            header = line.split(",")
        elif "W (" in line:
            sys.exit("board: " + line)
    rate, nch, frames, nev = (int(header[2]), int(header[3]), int(header[4]), int(header[5]))
    info = {"lp_hz": int(header[6]), "taps": int(header[7]), "stride": int(header[8])}
    events, data, total = [], bytearray(), 0
    seq = 0
    t0 = time.time()
    while True:
        line = read_line(s, time.time() + 10)
        if line is None:
            raise DumpError(f"transfer stalled after {len(data) // 4} of {frames} frames")
        if line.startswith("CAP,ev,"):
            p = line.split(",")
            events.append((int(p[2]), int(p[3])))
        elif line.startswith("D,"):
            p = line.split(",", 2)
            try:
                n = int(p[1])
                chunk = base64.b64decode(p[2], validate=True)
            except (ValueError, IndexError, base64.binascii.Error):
                raise DumpError(f"damaged line at {len(data) / 4 / rate:.1f} s")
            if n != seq:
                raise DumpError(f"line {seq} missing at {len(data) / 4 / rate:.1f} s (got {n})")
            seq += 1
            data += chunk
            total += sum(chunk)
            if (len(data) // 4) % (rate * 4) < 48:
                print(f"\r  received {len(data) / 4 / rate:5.1f} / {frames / rate:.1f} s", end="")
        elif line.startswith("CAP,end"):
            p = line.split(",")
            print(f"\r  received {len(data) / 4 / rate:5.1f} s in {time.time() - t0:.1f} s      ")
            if int(p[2]) != len(data) // 4 or int(p[3]) != (total & 0xFFFFFFFF):
                raise DumpError("checksum mismatch")
            break
    if len(events) != nev:
        print(f"warning: expected {nev} events, got {len(events)}")
    samples = struct.unpack(f"<{len(data) // 2}h", bytes(data))
    return rate, list(samples[0::2]), list(samples[1::2]), events, info


def write_wavs(out, rate, ref, err, events):
    for name, ch in (("ref", ref), ("err", err)):
        with wave.open(f"{out}_{name}.wav", "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(rate)
            w.writeframes(struct.pack(f"<{len(ch)}h", *ch))
    with wave.open(f"{out}_both.wav", "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(2)
        w.setframerate(rate)
        inter = [v for pair in zip(ref, err) for v in pair]
        w.writeframes(struct.pack(f"<{len(inter)}h", *inter))
    with open(f"{out}_events.csv", "w", newline="") as fh:
        wr = csv.writer(fh)
        wr.writerow(["time_s", "anc_on"])
        for idx, on in events:
            wr.writerow([f"{idx / rate:.4f}", on])


def load(prefix):
    chans = []
    for name in ("ref", "err"):
        with wave.open(f"{prefix}_{name}.wav", "rb") as w:
            rate = w.getframerate()
            raw = w.readframes(w.getnframes())
            chans.append(list(struct.unpack(f"<{len(raw) // 2}h", raw)))
    events = []
    with open(f"{prefix}_events.csv") as fh:
        for row in csv.DictReader(fh):
            events.append((round(float(row["time_s"]) * rate), int(row["anc_on"])))
    return rate, chans[0], chans[1], events


def tone_power(x, f, rate):
    """Squared peak amplitude (full scale = 1) of the sine at f: Hann-windowed DFT bin at
    exactly f (Goertzel), so db() of it is the tone's level in dBFS, as the firmware's."""
    n = len(x)
    if np is not None:
        a = np.asarray(x, dtype=float) / 32768.0
        wnd = np.hanning(n)
        t = np.arange(n)
        c = np.sum(a * wnd * np.exp(-2j * np.pi * f * t / rate))
        return float(4.0 * abs(c) ** 2 / np.sum(wnd) ** 2)
    coeff = 2.0 * math.cos(2.0 * math.pi * f / rate)
    s1 = s2 = 0.0
    wsum = 0.0
    for i, v in enumerate(x):
        wv = 0.5 - 0.5 * math.cos(2.0 * math.pi * i / (n - 1))
        wsum += wv
        s0 = v / 32768.0 * wv + coeff * s1 - s2
        s2, s1 = s1, s0
    mag2 = s1 * s1 + s2 * s2 - coeff * s1 * s2
    return 4.0 * mag2 / (wsum * wsum)


def db(p):
    return 10.0 * math.log10(p) if p > 1e-14 else -140.0


def analyze(out, rate, ref, err, events, info=None):
    win = int(WIN_S * rate)
    settle = int(SETTLE_S * rate)
    nwin = len(ref) // win
    ev = sorted(events)

    def state_at(i0, i1):
        """ANC state over [i0, i1) if it does not change there and the last change is
        at least SETTLE_S earlier; None otherwise."""
        st, last = None, -10 ** 9
        for idx, on in ev:
            if idx <= i0:
                st, last = on, idx
            elif idx < i1:
                return None
        if st is None or i0 - last < settle:
            return None
        return st

    print(f"analysing {nwin} windows of {WIN_S:g} s ({'numpy' if np else 'pure Python, ~30 s'}) ...")
    tone_of = []
    rows = []
    for k in range(nwin):
        seg = ref[k * win:(k + 1) * win]
        p = [tone_power(seg, f, rate) for f in FREQS]
        best = max(range(len(FREQS)), key=lambda j: p[j])
        others = max([p[j] for j in range(len(FREQS)) if j != best] + [1e-20])
        # A tone is "present" if it is clearly the strongest test frequency and audible.
        tone_of.append(best if (p[best] > 4.0 * others and db(p[best]) > -75.0) else None)
        rows.append(p)

    res = {f: {"off": [], "on": []} for f in FREQS}
    for k in range(1, nwin - 1):
        j = tone_of[k]
        # Skip tone edges: the neighbouring windows must have the same tone.
        if j is None or tone_of[k - 1] != j or tone_of[k + 1] != j:
            continue
        st = state_at(k * win, (k + 1) * win)
        if st is None:
            continue
        f = FREQS[j]
        e = tone_power(err[k * win:(k + 1) * win], f, rate)
        res[f]["on" if st else "off"].append((rows[k][j], e))

    print()
    if info:
        print(f"ANC settings: lp {info['lp_hz'] or 'off'} Hz, filter {info['taps']} taps x {info['stride']}")
    hdr = f"{'freq Hz':>8} {'ref dBFS':>9} {'err off':>8} {'err on':>8} {'reduction':>10} {'vs ref':>7}   windows off/on"
    print(hdr)
    print("-" * len(hdr))
    summary = []
    for f in FREQS:
        off, on = res[f]["off"], res[f]["on"]
        if not off or not on:
            print(f"{f:>8} {'':>9} {'(not enough clean off+on windows: tone missing or too quiet)'}")
            summary.append([f, "", "", "", "", "", len(off), len(on)])
            continue
        ref_off = sum(r for r, _ in off) / len(off)
        ref_on = sum(r for r, _ in on) / len(on)
        e_off = sum(e for _, e in off) / len(off)
        e_on = sum(e for _, e in on) / len(on)
        red = db(e_off) - db(e_on)
        red_ref = (db(e_off) - db(ref_off)) - (db(e_on) - db(ref_on))
        print(f"{f:>8} {db((ref_off + ref_on) / 2):>9.1f} {db(e_off):>8.1f} {db(e_on):>8.1f} "
              f"{red:>9.1f} dB {red_ref:>6.1f}   {len(off)}/{len(on)}")
        summary.append([f, f"{db((ref_off + ref_on) / 2):.1f}", f"{db(e_off):.1f}", f"{db(e_on):.1f}",
                        f"{red:.1f}", f"{red_ref:.1f}", len(off), len(on)])
    print("\nLevels are of the tone's own frequency (sine peak, dBFS). reduction = error mic with ANC off"
          " minus on;\nvs ref = the same after correcting for any change in the reference mic level.")
    with open(f"{out}_summary.csv", "w", newline="") as fh:
        wr = csv.writer(fh)
        wr.writerow(["freq_hz", "ref_dbfs", "err_off_dbfs", "err_on_dbfs", "reduction_db",
                     "reduction_vs_ref_db", "windows_off", "windows_on"])
        wr.writerows(summary)
    print(f"wrote {out}_summary.csv")
    plot(out, rate, ref, err, ev, summary, win)


def plot(out, rate, ref, err, ev, summary, win):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("(matplotlib not installed: no plot)")
        return

    def level(x):
        lv = []
        for k in range(len(x) // win):
            seg = x[k * win:(k + 1) * win]
            ms = sum(v * v for v in seg) / len(seg) / (32768.0 ** 2)
            lv.append(db(2.0 * ms))
        return lv

    lr, le = level(ref), level(err)
    t = [(k + 0.5) * win / rate for k in range(len(lr))]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(11, 7))
    a1.plot(t, lr, label="reference mic (incoming)")
    a1.plot(t, le, label="error mic")
    end = len(ref) / rate
    for i, (idx, on) in enumerate(ev):
        if on:
            nxt = ev[i + 1][0] / rate if i + 1 < len(ev) else end
            a1.axvspan(idx / rate, nxt, color="tab:green", alpha=0.12, lw=0)
    a1.set_xlabel("time (s)   [green = ANC on]")
    a1.set_ylabel("level (dBFS, 0.25 s)")
    a1.legend(loc="lower left")
    a1.grid(alpha=0.3)
    ok = [r for r in summary if r[4] != ""]
    labels = [str(r[0]) for r in ok]
    a2.bar(labels, [float(r[4]) for r in ok], color="tab:blue")
    a2.axhline(0, color="k", lw=0.8)
    a2.set_xlabel("tone frequency (Hz)")
    a2.set_ylabel("reduction at error mic (dB)")
    a2.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(f"{out}_plot.png", dpi=120)
    print(f"wrote {out}_plot.png")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", default="/dev/ttyACM0")
    ap.add_argument("--make-wav", metavar="PATH", help="write the sweep tone file and exit")
    ap.add_argument("--seconds", type=int, default=64, help="capture length (max 64)")
    ap.add_argument("--manual", action="store_true", help="you toggle ANC (D6 / a) instead of every 2 s")
    ap.add_argument("--out", help="output name prefix (default sweep_<date-time>)")
    ap.add_argument("--play", metavar="WAV", help="play this file on the PC's speakers when recording starts")
    ap.add_argument("--dump-only", action="store_true", help="fetch the last capture again, no new one")
    ap.add_argument("--analyze", metavar="PREFIX", help="analyse saved files, no board needed")
    args = ap.parse_args()

    if args.make_wav:
        make_wav(args.make_wav)
        return
    if args.analyze:
        rate, ref, err, events = load(args.analyze)
        analyze(args.analyze, rate, ref, err, events)
        return

    out = args.out or time.strftime("sweep_%Y%m%d_%H%M%S")
    s = open_port(args.port, timeout=0.5)
    if not args.dump_only:
        if args.play:
            input(f"Press Enter to start: the board records {args.seconds} s and {args.play} plays...")
        else:
            input(f"Press Enter, then start playing the sweep file straight away ({args.seconds} s capture)...")
        s.reset_input_buffer()
        s.write(f"{'capm' if args.manual else 'cap'} {args.seconds}\r\n".encode())
        wait_for(s, "CAP,started", 5)
        player = start_playback(args.play) if args.play else None
        print("Playing the sweep. Recording" if player else "GO: play the sweep now. Recording",
              end="", flush=True)
        t0 = time.time()
        deadline = t0 + args.seconds + 15
        while True:
            line = read_line(s, deadline)
            if line is None:
                sys.exit("\ncapture did not finish")
            if "CAP,done" in line:
                break
            if int(time.time() - t0) % 5 == 0:
                print(".", end="", flush=True)
        print(" done")
        if player is not None and player.poll() is None:
            player.terminate()
    for attempt in range(1, 5):
        try:
            rate, ref, err, events, info = fetch(s)
            break
        except DumpError as e:
            print(f"\n  transfer problem: {e}; fetching again (try {attempt + 1} of 4)")
    else:
        sys.exit("transfer failed 4 times; the capture is still on the board: try --dump-only")
    s.close()
    write_wavs(out, rate, ref, err, events)
    print(f"wrote {out}_ref.wav, {out}_err.wav, {out}_both.wav, {out}_events.csv")
    analyze(out, rate, ref, err, events, info)


if __name__ == "__main__":
    main()
