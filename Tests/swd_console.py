"""Serial-console stand-in over SWD, for a board with no UART (the PCB).

Type the firmware's serial commands as on the dev board ("7", "cal", "save", "side A",
"lp 300", "probe A 20", "saved", ...): each is written into the running firmware's
dbg.line through the ST-LINK, and the log lines it prints (dbg.log) are shown here as
they come. The board is not halted.

The probe can only be used by one program: stop the VS Code debug session first
(Shift+F5); the firmware keeps running from flash (press reset if it stopped). Close
this before starting Tests/swd_mic4_plot.py, and the other way round. The ELF only gives
the addresses: it must be the build that is on the board.

Usage, from the project root:
    ~/.venvs/swd/bin/python Tests/swd_console.py
    --elf build/Debug/sojama_pajama_rajama.elf     another build (default Debug-PCB)
    --target stm32u575zitxq                        pyOCD's own target (default generic)
Ctrl+C or "quit" to leave. Setup (pyocd): see Tests/swd_mic4_plot.py.
"""
import os
import re
import subprocess
import sys
import threading
import time

try:
    from pyocd.core.helpers import ConnectHelper
except ImportError:
    sys.exit("needs pyocd (see the top of Tests/swd_mic4_plot.py for a venv to put it in)")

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


ELF = option("--elf", os.path.join(ROOT, "build", "Debug-PCB", "sojama_pajama_rajama.elf"))
TARGET = option("--target", "cortex_m")


def addresses(elf):
    exprs = {
        "line": "&dbg.line",
        "line_size": "sizeof(dbg.line)",
        "log": "&dbg.log",
        "log_lines": "sizeof(dbg.log) / sizeof(dbg.log[0])",
        "log_chars": "sizeof(dbg.log[0])",
        "log_seq": "&dbg.log_seq",
        "blocks": "&audio_blocks",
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
        sys.exit(f"could not find dbg.line / dbg.log in {elf} (flash a build with them):\n{out}")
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
lock = threading.Lock()          # one probe access at a time (reader thread + input)
stop = threading.Event()


def read_lines(n):
    """The newest n log lines, oldest first."""
    raw = bytes(target.read_memory_block8(A["log"], A["log_lines"] * A["log_chars"]))
    rows = [raw[i * A["log_chars"]:(i + 1) * A["log_chars"]] for i in range(A["log_lines"])]
    out = [r.split(b"\0", 1)[0].decode("ascii", "replace") for r in rows[:n]]
    return list(reversed(out))


def reader():
    with lock:
        seen = target.read32(A["log_seq"])
    while not stop.is_set():
        try:
            with lock:
                seq = target.read32(A["log_seq"])
                new = (seq - seen) & 0xFFFFFFFF
                lines = read_lines(min(new, A["log_lines"])) if new else []
        except Exception as e:      # probe unplugged, board reset, ...
            print(f"\n(probe read failed: {e})")
            stop.wait(1.0)
            continue
        if new > A["log_lines"]:
            print(f"({new - A['log_lines']} older lines missed)")
        for text in lines:
            print(text)
        seen = seq
        stop.wait(0.1)


with lock:
    blocks0 = target.read32(A["blocks"])
time.sleep(0.2)
with lock:
    running = target.read32(A["blocks"]) != blocks0
print("connected" + ("" if running else " (audio is not running: board halted? press reset)")
      + "; type commands as on the serial console, \"quit\" to leave")
print("newest log lines:")
with lock:
    for text in read_lines(A["log_lines"]):
        if text:
            print("  " + text)

t = threading.Thread(target=reader, daemon=True)
t.start()
try:
    while True:
        cmd = input().strip()
        if cmd in ("quit", "exit"):
            break
        if not cmd:
            continue
        data = cmd.encode("ascii", "replace")
        if len(data) >= A["line_size"]:
            print(f"too long (at most {A['line_size'] - 1} characters)")
            continue
        with lock:
            # The rest first, the first character last: the firmware runs the line as soon
            # as dbg.line[0] is set.
            buf = list(data) + [0]
            target.write_memory_block8(A["line"] + 1, buf[1:])
            target.write8(A["line"], buf[0])
        deadline = time.time() + 1.0
        while time.time() < deadline:
            with lock:
                if target.read8(A["line"]) == 0:
                    break
            time.sleep(0.02)
        else:
            print("(not taken within 1 s: is the firmware running, and is it this build?)")
except (KeyboardInterrupt, EOFError):
    pass
finally:
    stop.set()
    t.join(timeout=1.0)
    session.close()
