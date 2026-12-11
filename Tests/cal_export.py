"""Copy the ANC calibrations saved on a board into the firmware source.

The board keeps saved calibrations ("save" in mode 4 / 8) in flash. A programmer that
erases the whole chip loses them. This script reads them over the ST-LINK serial port
("cal export") and writes Core/Src/cal_builtin_<board>.c; rebuilt and flashed, the
firmware then starts from them whenever its flash has none saved (and the "saved"
command lists them as built-in). A calibration saved on the board later still takes
priority over the built-in one.

Per board, from the project root, after saving the calibrations you want:
    python3 Tests/cal_export.py                       dev board (NUCLEO), /dev/ttyACM0
    python3 Tests/cal_export.py /dev/ttyACM1 --board pcb
then rebuild and flash. Close any other serial monitor first (one program per port).
Only the slots saved on the board are written; a slot not saved stays empty
(that ear calibrates on its own as before).

Without a serial port (the PCB: SWD only), dump the calibration flash page with the
debugger instead and give the file to the script. In a debug session, pause, then in
the DEBUG CONSOLE:
    -exec dump binary memory cal_page.bin 0x081FE000 0x08200000
(some debug set-ups take it without "-exec "; the file lands in the debugger's working
folder, usually the project root; give a full path to put it elsewhere). Then:
    python3 Tests/cal_export.py --bin cal_page.bin --board pcb
"""
import base64
import struct
import datetime
import os
import sys
import time
import zlib

def option(name):
    """Value of --name (removed from argv), or None."""
    if name not in sys.argv:
        return None
    i = sys.argv.index(name)
    if i + 1 >= len(sys.argv):
        sys.exit(f"{name} needs a value")
    value = sys.argv[i + 1]
    del sys.argv[i:i + 2]
    return value

BOARD = (option("--board") or "nucleo").lower()
if BOARD not in ("nucleo", "pcb"):
    sys.exit("--board takes nucleo or pcb")
BIN = option("--bin")
ARGS = [a for a in sys.argv[1:] if not a.startswith("--")]
PORT = ARGS[0] if ARGS else "/dev/ttyACM0"

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "Core", "Src", f"cal_builtin_{BOARD}.c")
NAMES = "AB"

# Flash page layout (cal_store.c): one slot every SLOT_STRIDE bytes, each
#   magic u32, version u16, size u16, taps u32, seq u32, Anc_Cal, crc u32
# with the CRC-32 over everything before it.
SLOT_STRIDE = 1024
CAL_MAGIC = 0x43434E41
CAL_VERSION = 1
HEADER = 16

def from_bin(path):
    with open(path, "rb") as f:
        page = f.read()
    if len(page) < SLOT_STRIDE * len(NAMES):
        sys.exit(f"{path}: {len(page)} bytes; dump 0x081FE000 to 0x08200000 (8192 bytes)")
    cals = {}
    for i, n in enumerate(NAMES):
        raw = page[i * SLOT_STRIDE:(i + 1) * SLOT_STRIDE]
        magic, version, size, taps, seq = struct.unpack_from("<IHHII", raw, 0)
        if magic != CAL_MAGIC:
            print(f"slot {n}: nothing saved")
            continue
        if version != CAL_VERSION or size > SLOT_STRIDE or size < HEADER + 4:
            sys.exit(f"slot {n}: layout version {version}, size {size}: not what this "
                     "script knows (update it with cal_store.c)")
        crc_at = size - 4
        (crc,) = struct.unpack_from("<I", raw, crc_at)
        if zlib.crc32(raw[:crc_at]) != crc:
            sys.exit(f"slot {n}: bad CRC (was the page dumped whole, from 0x081FE000?)")
        cals[n] = raw[HEADER:crc_at]
        print(f"slot {n}: save #{seq}, {crc_at - HEADER} bytes")
    return cals

def from_serial():
    try:
        import serial
    except ImportError:
        sys.exit("needs pyserial: python3 -m pip install pyserial (or use --bin)")
    with serial.Serial(PORT, 115200, timeout=0.2) as port:
        port.reset_input_buffer()
        port.write(b"s0\ncal export\n")   # stream off so the export is not interleaved
        chunks = {n: {} for n in NAMES}
        ends = {}
        deadline = time.time() + 15.0
        done = False
        while time.time() < deadline and not done:
            raw = port.readline().decode("ascii", "replace").strip()
            k = raw.find("CALX,")
            if k < 0:
                if "cal export" in raw or "nothing saved" in raw:
                    print(raw)
                continue
            f = raw[k:].split(",")
            if f[1] == "done":
                done = True
            elif f[1] in NAMES and f[2] == "end":
                ends[f[1]] = (int(f[3]), int(f[4], 16))
            elif f[1] in NAMES:
                chunks[f[1]][int(f[2])] = base64.b64decode(f[3])
        if not done:
            sys.exit("no complete answer from the board (is the new firmware on it, and the "
                     "port free?)")

    cals = {}
    for n in NAMES:
        if n not in ends:
            continue
        size, crc = ends[n]
        data = b"".join(chunks[n][o] for o in sorted(chunks[n]))
        if len(data) != size or zlib.crc32(data) != crc:
            sys.exit(f"slot {n}: got {len(data)} of {size} bytes or a bad CRC; run it again")
        if size % 4:
            sys.exit(f"slot {n}: {size} bytes is not whole words")
        cals[n] = data
    return cals

cals = from_bin(BIN) if BIN else from_serial()
if not cals:
    sys.exit("nothing saved on the board: \"save\" the calibrations first")
size = len(next(iter(cals.values())))

def words(data):
    w = [int.from_bytes(data[i:i + 4], "little") for i in range(0, len(data), 4)]
    lines = []
    for i in range(0, len(w), 6):
        lines.append("        " + ", ".join(f"0x{v:08X}U" for v in w[i:i + 6]) + ",")
    return "\n".join(lines)

slots = []
for n in NAMES:
    if n in cals:
        slots.append(f"    {{ .w = {{  /* {n} */\n{words(cals[n])}\n    }} }},")
    else:
        slots.append(f"    {{ .w = {{ 0 }} }},  /* {n}: not saved, it calibrates */")
macro = "BOARD_NUCLEO" if BOARD == "nucleo" else "BOARD_PCB"
have = ", ".join("1" if n in cals else "0" for n in NAMES)
src = f"""/* Built-in ANC calibrations for the {BOARD.upper()} board (A = right, B = left), copied
 * from the calibrations saved on it by Tests/cal_export.py on {datetime.date.today()}.
 * Used when the board's flash has none saved (see cal_store.h). To replace them: save
 * new ones on the board, run the script again, rebuild and flash. */
#include "board.h"
#include "cal_store.h"

#if defined({macro})

_Static_assert(sizeof(Anc_Cal) == {size}U,
               "Anc_Cal changed since this was made: save again and rerun Tests/cal_export.py");

const Cal_Builtin cal_builtin_board = {{
  .have = {{ {have} }},
  .slot = {{
{chr(10).join(slots)}
  }},
}};

#endif /* {macro} */
"""
with open(OUT, "w") as f:
    f.write(src)
print(f"wrote {os.path.relpath(OUT, ROOT)} with {', '.join(sorted(cals))}; rebuild and flash")
