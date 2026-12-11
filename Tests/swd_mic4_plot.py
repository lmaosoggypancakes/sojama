"""Live level plot of the four codec inputs (AIN0-AIN3) over SWD, for a board with no
serial console (the PCB). Same plot and printout as Tests/mic4_plot.py, but the values
are read from the running firmware's RAM through the ST-LINK, without halting it.

What it reads: mic4_report[4] (the last 50 ms peak of each input, 0..8388608 = full
scale), which the firmware updates in modes 5, 7 and 8 while stream_mode is 1, plus
dbg.loop (each ANC loop's state) in mode 8. On start it writes stream_mode = 1 and,
unless --keep, the mode as a command in dbg.cmd (100 + mode), as the serial script
sends "7" / "s1".

The probe can only be used by one program: stop the VS Code debug session first
(Shift+F5). The firmware is in flash and keeps running (if the board stopped, press
reset or power-cycle it). The ELF only gives the addresses: it must be the build that
is on the board.

Usage, from the project root:
    python3 Tests/swd_mic4_plot.py                    four-mic monitor (mode 7)
    python3 Tests/swd_mic4_plot.py --mode 5           speaker identification
    python3 Tests/swd_mic4_plot.py --mode 8           dual ANC
    python3 Tests/swd_mic4_plot.py --keep             leave the mode as it is
    --elf build/Debug/sojama_pajama_rajama.elf        another build (default Debug-PCB)
    --target stm32u575zitxq                           pyOCD's own target, if its pack is
                                                      installed (default: generic Cortex-M)

Needs pyocd and matplotlib, and arm-none-eabi-gdb on the PATH (the toolchain's). Install
pyocd once, in a venv that also sees the system matplotlib:
    python3 -m venv --system-site-packages ~/.venvs/swd
    ~/.venvs/swd/bin/pip install pyocd
    ~/.venvs/swd/bin/python Tests/swd_mic4_plot.py
"""
import math
import os
import re
import subprocess
import sys
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

try:
    from pyocd.core.helpers import ConnectHelper
except ImportError:
    sys.exit("needs pyocd (see the top of this file for a venv to put it in)")

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def option(name, default=None):
    if name not in sys.argv:
        return default
    i = sys.argv.index(name)
    if i + 1 >= len(sys.argv):
        sys.exit(f"{name} needs a value")
    value = sys.argv[i + 1]
    del sys.argv[i:i + 2]
    return value


MODE = option("--mode", "7")
if MODE not in ("5", "7", "8"):
    sys.exit("--mode takes 5 (speaker identification), 7 (four-mic monitor) or 8 (dual ANC)")
ELF = option("--elf", os.path.join(ROOT, "build", "Debug-PCB", "sojama_pajama_rajama.elf"))
TARGET = option("--target", "cortex_m")
KEEP_MODE = "--keep" in sys.argv[1:]

FULL_SCALE = 8388608
WINDOW_S = 10.0
FLOOR_DB = -100.0
POLL_S = 0.05              # the firmware updates mic4_report every 50 ms
LABELS = ("AIN0", "AIN1", "AIN2", "AIN3")
LOOP_STATES = {0: "idle", 1: "calibrating", 2: "ON", 3: "paused", 4: "kept off"}


def addresses(elf):
    """Address (and size) of each variable used, from the ELF's debug info via gdb."""
    exprs = {
        "mic4": "&mic4_report",
        "mode": "&audio_mode",
        "stream": "&stream_mode",
        "blocks": "&audio_blocks",
        "cmd": "&dbg.cmd",
        "loop": "&dbg.loop",
        "loop_size": "sizeof(dbg.loop[0])",
    }
    cmd = ["arm-none-eabi-gdb", "-batch", "-nx"]
    for e in exprs.values():
        cmd += ["-ex", f"print/x {e}"]
    cmd.append(elf)
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, check=True).stdout
    except FileNotFoundError:
        sys.exit("arm-none-eabi-gdb not found: put the Arm toolchain's bin folder on the PATH")
    except subprocess.CalledProcessError as e:
        sys.exit(f"gdb could not read {elf}:\n{e.stderr}")
    values = re.findall(r"^\$\d+ = .*?(0x[0-9a-f]+)", out, re.M)
    if len(values) != len(exprs):
        sys.exit(f"could not find the variables in {elf} (is it a build with the dbg panel?):\n{out}")
    return {k: int(v, 16) for k, v in zip(exprs, values)}


if not os.path.exists(ELF):
    sys.exit(f"{ELF} not found: build it, or give the one on the board with --elf")
A = addresses(ELF)

session = ConnectHelper.session_with_chosen_probe(
    blocking=False, target_override=TARGET, connect_mode="attach",
    options={"resume_on_disconnect": True})
if session is None:
    sys.exit("no probe found (is the ST-LINK attached to WSL with usbipd, and the debug "
             "session stopped?)")
session.open()
target = session.board.target


def read8(addr):
    return target.read8(addr)


def read32s(addr, n):
    return target.read_memory_block32(addr, n)


target.write8(A["stream"], 1)
if not KEEP_MODE:
    target.write32(A["cmd"], 100 + int(MODE))
print(f"connected; audio_mode {read8(A['mode'])}, audio_blocks {read32s(A['blocks'], 1)[0]}")

start = time.monotonic()
last_poll = 0.0
last_blocks = None
stalled_since = None
times = deque()
levels = [deque() for _ in LABELS]
loop_text = ""

fig, ax = plt.subplots()
lines = [ax.plot([], [], label=label)[0] for label in LABELS]
ax.set_xlabel("Time (s)")
ax.set_ylabel("Peak level (dBFS)")
ax.set_ylim(FLOOR_DB, 0)
ax.set_xlim(0, WINDOW_S)
ax.grid(True)
ax.legend(loc="upper left")
ax.set_title("Four codec inputs over SWD")


def to_dbfs(peak):
    return 20 * math.log10(peak / FULL_SCALE) if peak > 0 else FLOOR_DB


def read_loops():
    size = A["loop_size"]
    raw = target.read_memory_block8(A["loop"], 2 * size)
    return [int.from_bytes(bytes(raw[i * size:(i + 1) * size]), "little") for i in range(2)]


def update(_frame):
    global last_poll, last_blocks, stalled_since, loop_text
    now = time.monotonic() - start
    if now - last_poll < POLL_S:
        return lines
    last_poll = now
    peaks = read32s(A["mic4"], 4)
    mode = read8(A["mode"])
    blocks = read32s(A["blocks"], 1)[0]
    if blocks == last_blocks:
        if stalled_since is None:
            stalled_since = now
        elif now - stalled_since > 1.0:
            print("audio is not running (audio_blocks not counting): board halted or no codec clock?")
            stalled_since = now
    else:
        stalled_since = None
    last_blocks = blocks
    loop_text = ""
    if mode == 8:
        st = read_loops()
        loop_text = (f"   [A {LOOP_STATES.get(st[0], st[0])}, "
                     f"B {LOOP_STATES.get(st[1], st[1])}]")
    elif mode not in (5, 7):
        loop_text = f"   (mode {mode}: mic4_report only updates in modes 5, 7, 8)"

    db = [to_dbfs(p) for p in peaks]
    times.append(now)
    for ch, value in enumerate(db):
        levels[ch].append(value)
    while times and times[0] < now - WINDOW_S:
        times.popleft()
        for ch_levels in levels:
            ch_levels.popleft()
    print("   ".join(f"{LABELS[ch]} {db[ch]:6.1f}" for ch in range(4)) + "  dBFS" + loop_text)

    for ch in range(4):
        lines[ch].set_data(times, levels[ch])
    ax.set_xlim(max(0.0, now - WINDOW_S), max(now, WINDOW_S))
    latest = "   ".join(f"{LABELS[ch]} {db[ch]:.1f}" for ch in range(4))
    ax.set_title(f"Four codec inputs over SWD (mode {mode})\n{latest} dBFS{loop_text}")
    return lines


anim = FuncAnimation(fig, update, interval=20, blit=False, cache_frame_data=False)
try:
    plt.show()
finally:
    session.close()
