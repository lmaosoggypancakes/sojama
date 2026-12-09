"""Live plot of firmware variables read over the debug cable (SWD), no UART needed.

Starts OpenOCD on the ST-LINK, then reads variables from the running STM32 about
20 times a second and plots them. Addresses are looked up in the .elf, so rebuild
and flash first, then run this. The program keeps running while it is read.

By default it plots the peak level of the four codec inputs, mic_meter[0..3].peak
(raw 24-bit counts, updated every 100 ms; full scale = 8388608).

The ST-LINK can only be used by one program at a time: stop the VS Code debug
session first (flash, then press Stop; the board keeps running).

Usage:
    python3 Tests/swd_plot.py                       # mic_meter[0..3].peak
    python3 Tests/swd_plot.py rec_peak app_state    # any uint32 globals
    python3 Tests/swd_plot.py rec_play_gain:f       # :f = float, :i = int32
    python3 Tests/swd_plot.py --db                  # mic meters in dBFS

Needs matplotlib, openocd and arm-none-eabi-nm.
"""
import argparse
import glob
import math
import socket
import struct
import subprocess
import sys
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

FULL_SCALE = 8388608
HISTORY_S = 10.0
METER_SIZE = 32          # sizeof(Audio_Meter)
METER_PEAK_OFS = 4       # offsetof(Audio_Meter, peak)
TCL_PORT = 6666

parser = argparse.ArgumentParser()
parser.add_argument("vars", nargs="*", help="global variables to plot (name[:u|i|f])")
parser.add_argument("--elf", default=None, help="firmware .elf (default: build/Debug/*.elf)")
parser.add_argument("--db", action="store_true", help="plot the mic meters in dBFS")
parser.add_argument("--no-openocd", action="store_true", help="use an OpenOCD that is already running")
args = parser.parse_args()

elf = args.elf or (glob.glob("build/Debug/*.elf") + [None])[0]
if elf is None:
    sys.exit("No .elf found; pass --elf path/to/firmware.elf")

symbols = {}
for line in subprocess.run(["arm-none-eabi-nm", elf], capture_output=True, text=True, check=True).stdout.splitlines():
    parts = line.split()
    if len(parts) == 3:
        symbols[parts[2]] = int(parts[0], 16)

# Each trace: (label, address, struct format, scale to dB?)
traces = []
if not args.vars:
    base = symbols["mic_meter"]
    for i in range(4):
        traces.append((f"mic_meter[{i}].peak", base + i * METER_SIZE + METER_PEAK_OFS, "<I", args.db))
else:
    for spec in args.vars:
        name, _, kind = spec.partition(":")
        if name not in symbols:
            sys.exit(f"Symbol {name} not found in {elf}")
        fmt = {"": "<I", "u": "<I", "i": "<i", "f": "<f"}[kind]
        traces.append((name, symbols[name], fmt, False))

openocd = None
if not args.no_openocd:
    openocd = subprocess.Popen(
        ["openocd", "-f", "interface/stlink.cfg", "-f", "target/stm32u5x.cfg",
         "-c", "init"],
        stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)

sock = None
for _ in range(300):             # OpenOCD can take ~20 s to give up on a stuck ST-LINK
    try:
        sock = socket.create_connection(("localhost", TCL_PORT), timeout=2)
        break
    except OSError:
        if openocd is not None and openocd.poll() is not None:
            sys.exit("OpenOCD exited:\n" + openocd.stderr.read()
                     + "\nIs the VS Code debug session still running? Stop it first.")
        time.sleep(0.1)
if sock is None:
    sys.exit("Could not connect to OpenOCD")


def tcl(cmd):
    sock.sendall(cmd.encode() + b"\x1a")
    data = b""
    while not data.endswith(b"\x1a"):
        chunk = sock.recv(4096)
        if not chunk:
            raise ConnectionError("OpenOCD closed the connection")
        data += chunk
    return data[:-1].decode()


def read_word(addr):
    return int(tcl(f"read_memory 0x{addr:08x} 32 1").split()[0], 16)


def read_value(addr, fmt):
    return struct.unpack(fmt, struct.pack("<I", read_word(addr)))[0]


start = time.monotonic()
times = deque()
values = [deque() for _ in traces]

fig, ax = plt.subplots(figsize=(10, 5))
lines = [ax.plot([], [], label=t[0])[0] for t in traces]
ax.set_xlabel("Time (s)")
ax.set_ylabel("dBFS" if args.db else "Value")
ax.grid(True)
ax.legend(loc="upper left", fontsize="small")
title = ax.set_title("")


def update(_frame):
    now = time.monotonic() - start
    try:
        sample = [read_value(addr, fmt) for _, addr, fmt, _ in traces]
    except (ValueError, IndexError):
        return lines                 # target busy or reset; try again next frame
    times.append(now)
    for i, (_, _, _, db) in enumerate(traces):
        v = sample[i]
        if db:
            v = 20 * math.log10(v / FULL_SCALE) if v > 0 else -140.0
        values[i].append(v)
    while times and times[0] < now - HISTORY_S:
        times.popleft()
        for vals in values:
            vals.popleft()
    for line, vals in zip(lines, values):
        line.set_data(times, vals)
    ax.set_xlim(max(0.0, now - HISTORY_S), max(now, HISTORY_S))
    if args.db:
        ax.set_ylim(-140, 0)
    else:
        lo = min(min(v) for v in values)
        hi = max(max(v) for v in values)
        pad = (hi - lo) * 0.1 or 1
        ax.set_ylim(min(lo - pad, 0), hi + pad)
    title.set_text("   ".join(f"{t[0]} {v[-1]:.4g}" for t, v in zip(traces, values)))
    return lines


anim = FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)
try:
    plt.show()
finally:
    sock.close()
    if openocd is not None:
        openocd.terminate()
