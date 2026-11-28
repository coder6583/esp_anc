"""Live mic level plot on a linear scale (stream_mode = 1).

Same input as mic_plot.py: the firmware sends "MIC,<peak1>,<peak2>[,<anc>]" every
50 ms, where each peak is the largest sample deviation in that period in raw 24-bit
counts (0..8388608 = full scale). This plots those peaks directly, without dB, over
the last 10 seconds. The y axis rescales to fit the data, so small changes are visible.
Other lines from the board (ANC, XTALK, ...) are printed as they arrive.

Usage:
    python mic_plot_linear.py /dev/ttyACM0      (Linux / WSL)
    python mic_plot_linear.py COM5              (Windows)

Needs pyserial and matplotlib.
"""
import sys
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

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
FULL_SCALE = 8388608
PERIOD_S = 0.05            # one reading every 50 ms
HISTORY = 200              # 10 s of readings


def parse_mic(text):
    """Return [peak1, peak2] for a MIC line, else None."""
    parts = text.split(",")
    if parts[0] != "MIC" or len(parts) not in (3, 4):
        return None
    try:
        return [int(parts[1]), int(parts[2])]
    except ValueError:
        return None


ser = open_port(PORT, 0)
times = deque(maxlen=HISTORY)
levels = [deque(maxlen=HISTORY), deque(maxlen=HISTORY)]
pending = b""
count = 0

fig, ax = plt.subplots()
lines = [ax.plot([], [], label=label)[0] for label in ("Mic 1 (reference)", "Mic 2 (error)")]
ax.set_xlabel("Time (s)")
ax.set_ylabel("Peak amplitude (counts, full scale = 8388608)")
ax.grid(True)
ax.legend(loc="upper left")
ax.set_title(f"Mic levels (linear) from {PORT}")


def update(_frame):
    global pending, count
    pending += ser.read(ser.in_waiting or 1)
    *complete, pending = pending.split(b"\n")
    for raw in complete:
        text = raw.decode(errors="replace").strip()
        if not text:
            continue
        peaks = parse_mic(text)
        if peaks is None:
            print(text)
            continue
        times.append(count * PERIOD_S)
        for ch in range(2):
            levels[ch].append(peaks[ch])
        count += 1
        print(f"mic1 {peaks[0]:8d} ({peaks[0] / FULL_SCALE:7.4f} FS)   "
              f"mic2 {peaks[1]:8d} ({peaks[1] / FULL_SCALE:7.4f} FS)")

    if times:
        for ch in range(2):
            lines[ch].set_data(times, levels[ch])
        ax.set_xlim(max(0.0, times[-1] - HISTORY * PERIOD_S), max(times[-1], HISTORY * PERIOD_S))
        top = max(max(levels[0]), max(levels[1]), 1)
        ax.set_ylim(0, top * 1.1)
        ax.set_title(f"Mic levels (linear) from {PORT}\n"
                     f"mic 1 {levels[0][-1]}   mic 2 {levels[1][-1]}")
    return lines


anim = FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)
try:
    plt.show()
finally:
    ser.close()
