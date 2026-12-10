"""Live level plot of all four codec inputs (AIN0-AIN3) for the STM32 firmware.

Ported from esp_anc/tools/mic4_plot.py; the line format and commands are the same, so
either board works with either copy.

Uses the four-mic monitor (audio_mode 7): the script sends the commands "7" (four-mic
monitor) and "s1" (stream on) when it starts, and "s0" when the window is closed. The
board then leaves the speakers silent and sends, every 50 ms,

    MIC4,<p0>,<p1>,<p2>,<p3>

where each value is the largest deviation of that input in the period (0..8388608 =
full scale). All four inputs arrive together over the 4-slot SAI TDM link.

With --keep the script does not change the mode, only turns the stream on. The STM32
firmware sends MIC4 lines in modes 5 (speaker identification), 7 and 8. Dual ANC
(mode 8) adds each loop's phase,

    MIC4,<p0>,<p1>,<p2>,<p3>,<A>,<B>      0 = calibrating, 1 = off / paused, 2 = on

and the title then shows them.

This prints each reading and plots the four inputs in dBFS over the last 10 seconds.
The link is the ST-LINK virtual COM port (USART1, 115200 baud). Close any other serial
monitor first: only one program can have the port open. Without --keep the board stays
in the four-mic monitor afterwards; send another mode ("1", "4", ...) to leave it.

Usage:
    python3 Tests/mic4_plot.py /dev/ttyACM0           four-mic monitor (Linux)
    python3 Tests/mic4_plot.py /dev/ttyACM0 --keep    keep the current mode (e.g. 5)
    python3 Tests/mic4_plot.py --mode 8               dual ANC: calibrates A then B (7 s),
                                                      then both loops run
    python3 Tests/mic4_plot.py --mode 5               speaker identification: 1 s low tone
                                                      on the left output (SPK,1,left,low),
                                                      1 s high tone on the right, repeating
    python Tests/mic4_plot.py COM5                    (Windows; WSL has no COM ports
                                                       unless passed through usbipd)

Needs pyserial and matplotlib.
"""
import math
import sys
import time
from collections import deque

import matplotlib.pyplot as plt
import serial
from matplotlib.animation import FuncAnimation


def open_port(port, timeout):
    """Open the ST-LINK virtual COM port at the firmware's 115200 baud.

    DTR/RTS are cleared before opening, as in the esp_anc version (where they reset the
    chip); the ST-LINK ignores them, so this is harmless here.
    """
    s = serial.Serial()
    s.port = port
    s.baudrate = 115200
    s.timeout = timeout
    s.dtr = False
    s.rts = False
    s.open()
    return s


MODE = "7"                 # four-mic monitor; --mode N picks another (5 = speaker test, 8 = dual ANC)
ARGS = []
_argv = sys.argv[1:]
while _argv:
    a = _argv.pop(0)
    if a == "--mode":
        if not _argv or _argv[0] not in ("5", "7", "8"):
            sys.exit("--mode takes 5 (speaker identification), 7 (four-mic monitor) or 8 (dual ANC)")
        MODE = _argv.pop(0)
    elif not a.startswith("--"):
        ARGS.append(a)
PORT = ARGS[0] if ARGS else "/dev/ttyACM0"
KEEP_MODE = "--keep" in sys.argv[1:]
FULL_SCALE = 8388608
WINDOW_S = 10.0            # seconds of history shown
FLOOR_DB = -100.0
# Which mic is the reference / error one depends on the board's wiring (main.c mic_slot),
# so the inputs are labelled by codec pin only.
LABELS = ("AIN0", "AIN1", "AIN2", "AIN3")
SHORT = ("AIN0", "AIN1", "AIN2", "AIN3")
PHASES = {0: "calibrating", 1: "off", 2: "ON"}


def to_dbfs(peak):
    return 20 * math.log10(peak / FULL_SCALE) if peak > 0 else FLOOR_DB


def parse_mic4(text):
    """Return ([p0, p1, p2, p3], [phase A, phase B] or None) for a MIC4 line, else None."""
    parts = text.split(",")
    if parts[0] != "MIC4" or len(parts) not in (5, 7):
        return None
    try:
        values = [int(v) for v in parts[1:]]
    except ValueError:
        return None
    return values[:4], (values[4:] if len(values) == 6 else None)


ser = open_port(PORT, 0)
START_COMMANDS = b"s1\n" if KEEP_MODE else f"{MODE}\ns1\n".encode()   # (mode,) stream on
RESEND_S = 2.0               # re-send them this often until data arrives (the board may
                             # still be starting up, e.g. if opening the port reset it)
ser.write(START_COMMANDS)
start = time.monotonic()
last_send = start
got_data = False
times = deque()
levels = [deque() for _ in LABELS]
pending = b""
phases = None

fig, ax = plt.subplots()
lines = [ax.plot([], [], label=label)[0] for label in LABELS]
ax.set_xlabel("Time (s)")
ax.set_ylabel("Peak level (dBFS)")
ax.set_ylim(FLOOR_DB, 0)
ax.set_xlim(0, WINDOW_S)
ax.grid(True)
ax.legend(loc="upper left")
ax.set_title(f"Four codec inputs from {PORT}")


def update(_frame):
    global pending, last_send, got_data, phases
    if not got_data and time.monotonic() - last_send >= RESEND_S:
        last_send = time.monotonic()
        print(f"No MIC4 data after {last_send - start:.0f} s, sending the start commands again "
              "(is the new firmware flashed? is every other serial monitor closed?)")
        ser.write(START_COMMANDS)
    pending += ser.read(ser.in_waiting or 1)
    *complete, pending = pending.split(b"\n")
    for raw in complete:
        text = raw.decode(errors="replace").strip()
        if not text:
            continue
        parsed = parse_mic4(text)
        if parsed is None:
            print(text)              # log lines and anything else the board sends
            continue
        peaks, phases = parsed
        got_data = True
        db = [to_dbfs(p) for p in peaks]
        now = time.monotonic() - start
        times.append(now)
        for ch, value in enumerate(db):
            levels[ch].append(value)
        while times and times[0] < now - WINDOW_S:
            times.popleft()
            for ch_levels in levels:
                ch_levels.popleft()
        state = ""
        if phases is not None:
            state = f"   [A {PHASES.get(phases[0], phases[0])}, B {PHASES.get(phases[1], phases[1])}]"
        print("   ".join(f"{SHORT[ch]} {db[ch]:6.1f}" for ch in range(4)) + "  dBFS" + state)

    if times:
        for ch in range(4):
            lines[ch].set_data(times, levels[ch])
        ax.set_xlim(max(0.0, times[-1] - WINDOW_S), max(times[-1], WINDOW_S))
        latest = "   ".join(f"{SHORT[ch]} {levels[ch][-1]:.1f}" for ch in range(4))
        title = f"Four codec inputs from {PORT}\n{latest} dBFS"
        if phases is not None:
            title += (f"\nANC A (AIN0/AIN1 -> R): {PHASES.get(phases[0], phases[0])}   "
                      f"ANC B (AIN2/AIN3 -> L): {PHASES.get(phases[1], phases[1])}")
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
