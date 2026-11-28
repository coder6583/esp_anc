"""Live mic level plot for the esp_anc firmware (stream_mode = 1).

The firmware sends "MIC,<peak1>,<peak2>[,<anc>]" every 50 ms, where each peak is the
largest sample deviation in that period (0..8388608 = full scale). While the ANC
demo runs (audio_mode = 4) it adds the ANC phase: 0 = calibrating, 1 = off, 2 = on.
It also sends (all in tenths of a dB):
    ANC,cal,<snr>,<ok>[,<leak>]   after calibration; ok = 0 means ANC was kept off; leak =
                                  how much of the anti-noise leaking into mic 1 is removed
    ANC,on,<level>                every 3 s in continuous mode (mic 2 level)
    ANC,on,<level>,<reduction>    after each ON period in alternating mode
    XTALK,<on|off>,<mic1>,<mic2>  crosstalk test (audio_mode = 6): level of the test tone at
                                  each mic with the anti-noise speaker playing it (on) and
                                  silent (off)

The script turns the stream on itself (it sends the command "s1" when it starts and
"s0" when the window is closed), so the firmware can keep streaming off by default.
Close idf.py monitor first: only one program can have the port open.

This prints each reading and plots both mics in dBFS over the last 10 seconds.
ANC ON periods are shaded green, calibration grey, and the title shows the
calibration result and the latest ANC numbers for the error mic (mic 2).

Usage:
    python tools/mic_plot.py /dev/ttyACM0      (Linux / WSL)
    python tools/mic_plot.py COM5              (Windows)

Needs pyserial and matplotlib (pip install pyserial matplotlib).
"""
import math
import sys
from collections import deque

import matplotlib.pyplot as plt
import serial
from matplotlib.animation import FuncAnimation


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


PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
FULL_SCALE = 8388608
PERIOD_S = 0.05            # one reading every 50 ms
HISTORY = 200              # 10 s of readings
FLOOR_DB = -100.0
ANC_NAMES = {0: "calibrating", 1: "ANC off", 2: "ANC ON"}
ANC_SHADE = {0: "lightgray", 2: "palegreen"}


def to_dbfs(peak):
    return 20 * math.log10(peak / FULL_SCALE) if peak > 0 else FLOOR_DB


def parse_mic(text):
    """Return ([peak1, peak2], anc_phase or None) for a MIC line, else None."""
    parts = text.split(",")
    if parts[0] != "MIC" or len(parts) not in (3, 4):
        return None
    try:
        peaks = [int(parts[1]), int(parts[2])]
        anc = int(parts[3]) if len(parts) == 4 else None
    except ValueError:
        return None
    return peaks, anc


def parse_anc(text):
    """Return a short summary for the plot title from an ANC line, else None."""
    parts = text.split(",")
    if len(parts) < 3 or parts[0] != "ANC":
        return None
    try:
        values = [int(v) / 10.0 for v in parts[2:]]
    except ValueError:
        return None
    if parts[1] == "cal" and len(parts) in (4, 5):
        state = "ANC on" if parts[3] == "1" else "ANC KEPT OFF: mic 2 hears the speaker too poorly"
        leak = f", leak into mic 1 removed {values[2]:.1f} dB" if len(parts) == 5 else ""
        return f"calibration SNR {values[0]:.1f} dB, {state}{leak}"
    if parts[1] == "on" and len(parts) == 4:
        return f"mic 2 {values[0]:.1f} dBFS, reduction {values[1]:.1f} dB"
    if parts[1] == "on" and len(parts) == 3:
        return f"mic 2 with ANC: {values[0]:.1f} dBFS"
    return None


ser = open_port(PORT, 0)
ser.write(b"s1\n")         # start the MIC stream
times = deque(maxlen=HISTORY)
levels = [deque(maxlen=HISTORY), deque(maxlen=HISTORY)]
phases = deque(maxlen=HISTORY)
pending = b""
count = 0
cal_summary = None
anc_summary = None
xtalk = {}                 # "on" / "off" -> [mic1 dB, mic2 dB]
shades = []

fig, ax = plt.subplots()
lines = [ax.plot([], [], label=label)[0] for label in ("Mic 1 (reference)", "Mic 2 (error)")]
ax.set_xlabel("Time (s)")
ax.set_ylabel("Peak level (dBFS)")
ax.set_ylim(FLOOR_DB, 0)
ax.grid(True)
ax.legend(loc="upper left")
ax.set_title(f"Mic levels from {PORT}")


def redraw_shading():
    """Shade each run of calibration / ANC-on readings in the visible window."""
    for patch in shades:
        patch.remove()
    shades.clear()
    start = None
    for i, (t, phase) in enumerate(zip(times, phases)):
        prev = phases[i - 1] if i > 0 else None
        if phase in ANC_SHADE and phase != prev:
            start = t
        nxt = phases[i + 1] if i + 1 < len(phases) else None
        if phase in ANC_SHADE and phase != nxt:
            shades.append(ax.axvspan(start, t + PERIOD_S, color=ANC_SHADE[phase], alpha=0.5, zorder=0))


def update(_frame):
    global pending, count, cal_summary, anc_summary
    pending += ser.read(ser.in_waiting or 1)
    *complete, pending = pending.split(b"\n")
    for raw in complete:
        text = raw.decode(errors="replace").strip()
        if not text:
            continue
        parts = text.split(",")
        if parts[0] == "XTALK" and len(parts) == 4 and parts[1] in ("on", "off"):
            try:
                xtalk[parts[1]] = [int(parts[2]) / 10.0, int(parts[3]) / 10.0]
            except ValueError:
                pass
            print(text)
            continue
        parsed = parse_mic(text)
        if parsed is None:
            summary = parse_anc(text)
            if summary is not None:
                if text.startswith("ANC,cal"):
                    cal_summary = summary
                else:
                    anc_summary = summary
            print(text)              # ANC results and anything else the board sends
            continue
        peaks, anc = parsed
        db = [to_dbfs(p) for p in peaks]
        times.append(count * PERIOD_S)
        for ch in range(2):
            levels[ch].append(db[ch])
        phases.append(anc)
        count += 1
        state = f"   [{ANC_NAMES.get(anc, anc)}]" if anc is not None else ""
        print(f"mic1 {peaks[0]:8d} ({db[0]:6.1f} dBFS)   mic2 {peaks[1]:8d} ({db[1]:6.1f} dBFS){state}")

    if times:
        for ch in range(2):
            lines[ch].set_data(times, levels[ch])
        ax.set_xlim(max(0.0, times[-1] - HISTORY * PERIOD_S), max(times[-1], HISTORY * PERIOD_S))
        redraw_shading()
        title = f"Mic levels from {PORT}"
        if phases and phases[-1] is not None:
            title += f"  |  {ANC_NAMES.get(phases[-1], phases[-1])}"
            if cal_summary:
                title += f"\n{cal_summary}"
            if anc_summary:
                title += f"  |  {anc_summary}"
        if "on" in xtalk and "off" in xtalk:
            on, off = xtalk["on"], xtalk["off"]
            title += ("\nanti-noise speaker test tone: mic 1 {:.1f} dBFS ({:+.1f} dB over background), "
                      "mic 2 {:.1f} dBFS ({:+.1f} dB)").format(on[0], on[0] - off[0], on[1], on[1] - off[1])
        ax.set_title(title)
    return lines


anim = FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)
try:
    plt.show()
finally:
    try:
        ser.write(b"s0\n")     # stop the stream again
        ser.flush()
    except serial.SerialException:
        pass
    ser.close()
