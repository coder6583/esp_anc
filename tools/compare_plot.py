"""Compare the STM32 ADC mic inputs with the ADAU1372 inputs (stream_mode = 3).

The firmware sends two kinds of lines:
    LVL,<s0>,<s1>,<s2>,<s3>          peak amplitude of each source over 50 ms, raw counts
                                     (0..8388608 = full scale), about every 0.1 s
    FFT,<source>,<v0>,...,<v255>     spectrum of one source (bin k at k * 93.75 Hz, each
                                     value in -dBFS), cycling through the four sources
Sources: 0 = ADC mic 1 (PA3), 1 = ADC mic 2 (PA2), 2 = codec AIN0, 3 = codec AIN1.

Top plot: each source's peak amplitude over the last 10 s (linear; add --db for dBFS).
Bottom plot: the latest spectrum of each source. ADC sources are solid lines, codec
sources dashed, mic 1 / AIN0 in blue and mic 2 / AIN1 in orange.

Usage:
    python compare_plot.py /dev/ttyACM0 [--db]      (Linux / WSL)
    python compare_plot.py COM5 [--db]              (Windows)

Needs pyserial and matplotlib.
"""
import argparse
import math
import time
from collections import deque

import matplotlib.pyplot as plt
import serial


def open_port(port, timeout):
    """Open the ESP32-S3 USB Serial/JTAG port without touching DTR/RTS.

    pyserial normally changes DTR/RTS when it opens a port, and on the ESP32-S3's
    USB Serial/JTAG those lines reset the chip (that is how idf.py resets it). Clearing
    them before opening leaves the running firmware alone. The baud rate is ignored
    (the link is USB).
    """
    s = serial.Serial()
    s.port = port
    s.baudrate = 115200
    s.timeout = timeout
    s.dtr = False
    s.rts = False
    s.open()
    return s
from matplotlib.animation import FuncAnimation

FULL_SCALE = 8388608
FS = 48000
BINS = 256
FREQS = [k * FS / 512 for k in range(BINS)]
HISTORY_S = 10.0
FLOOR_DB = -120.0
NAMES = ["ADC mic 1 (PA3)", "ADC mic 2 (PA2)", "codec AIN0", "codec AIN1"]
STYLES = [("tab:blue", "-"), ("tab:orange", "-"), ("tab:blue", "--"), ("tab:orange", "--")]

parser = argparse.ArgumentParser()
parser.add_argument("port", nargs="?", default="/dev/ttyACM0")
parser.add_argument("--db", action="store_true", help="plot levels in dBFS instead of raw counts")
args = parser.parse_args()


def to_dbfs(peak):
    return 20 * math.log10(peak / FULL_SCALE) if peak > 0 else FLOOR_DB


def parse_lvl(parts):
    if parts[0] != "LVL" or len(parts) != 5:
        return None
    try:
        return [int(v) for v in parts[1:]]
    except ValueError:
        return None


def parse_fft(parts):
    if parts[0] != "FFT" or len(parts) != BINS + 2 or parts[1] not in ("0", "1", "2", "3"):
        return None
    try:
        return int(parts[1]), [-int(v) for v in parts[2:]]
    except ValueError:
        return None


ser = open_port(args.port, 0)
pending = b""
start = time.monotonic()
times = deque()
levels = [deque() for _ in range(4)]
spectra = [None] * 4

fig, (ax_lvl, ax_fft) = plt.subplots(2, 1, figsize=(10, 8))
lvl_lines = []
fft_lines = []
for i in range(4):
    color, style = STYLES[i]
    lvl_lines.append(ax_lvl.plot([], [], color=color, linestyle=style, label=NAMES[i])[0])
    fft_lines.append(ax_fft.plot([], [], color=color, linestyle=style, label=NAMES[i])[0])
ax_lvl.set_xlabel("Time (s)")
ax_lvl.set_ylabel("Peak level (dBFS)" if args.db else "Peak amplitude (counts, full scale 8388608)")
if args.db:
    ax_lvl.set_ylim(FLOOR_DB, 0)
ax_lvl.grid(True)
ax_lvl.legend(loc="upper left", fontsize="small")
ax_fft.set_xlabel("Frequency (Hz)")
ax_fft.set_ylabel("Level (dBFS)")
ax_fft.set_xlim(0, FREQS[-1])
ax_fft.set_ylim(-140, 0)
ax_fft.grid(True)
ax_fft.legend(loc="upper right", fontsize="small")
fig.suptitle(f"STM32 ADC vs ADAU1372 inputs from {args.port}")
fig.tight_layout()


def update(_frame):
    global pending
    pending += ser.read(ser.in_waiting or 1)
    *complete, pending = pending.split(b"\n")
    now = time.monotonic() - start
    for raw in complete:
        text = raw.decode(errors="replace").strip()
        if not text:
            continue
        parts = text.split(",")
        peaks = parse_lvl(parts)
        if peaks is not None:
            times.append(now)
            for i in range(4):
                levels[i].append(to_dbfs(peaks[i]) if args.db else peaks[i])
            print("  ".join(f"{NAMES[i]} {peaks[i]:8d}" for i in range(4)))
            continue
        fft = parse_fft(parts)
        if fft is not None:
            src, db = fft
            spectra[src] = db
            continue
        print(text)                # anything else the board sends

    while times and times[0] < now - HISTORY_S:
        times.popleft()
        for lv in levels:
            lv.popleft()

    if times:
        for i in range(4):
            lvl_lines[i].set_data(times, levels[i])
        ax_lvl.set_xlim(max(0.0, now - HISTORY_S), max(now, HISTORY_S))
        if not args.db:
            top = max(max(lv) for lv in levels)
            ax_lvl.set_ylim(0, max(top, 1) * 1.1)
    for i in range(4):
        if spectra[i] is not None:
            fft_lines[i].set_data(FREQS, spectra[i])
    return lvl_lines + fft_lines


anim = FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)
try:
    plt.show()
finally:
    ser.close()
