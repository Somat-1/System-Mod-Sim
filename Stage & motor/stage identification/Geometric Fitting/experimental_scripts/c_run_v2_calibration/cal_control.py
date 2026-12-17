#!/usr/bin/env python3
"""Host terminal for longterm_v1 (MODE=CAL).  Holds the port for the whole
session: opening the ESP32-S3 port resets the board, and a reset after HOME
voids the calibration (open-loop stage, the homing is lost).

    python cal_control.py [--port P] [--cmd-file PATH] [--data-dir DIR]

Commands come from the keyboard and, with --cmd-file, from lines appended to
that file.  Every line received is time-stamped into
DIR/cal_terminal_<stamp>.log (flushed per line).
  <anything>               sent to the board as one line (CAL, CHECK, STATUS, ...)
  ^C                       byte 0x03 (= ABORT on the board)
  UPLOAD <file> [name]     TABLE BEGIN <name> <n_lines> <crc32>, the lines paced
                           by the board's "# TL,<n>" acks, TABLE END; waits for
                           TABLE_OK / TABLE_ERR (name default: the file's stem)
  SAVELOG [n]              LOGDUMP [n] into DIR/board_log_<stamp>.log, checks
                           the byte count and the byte sum (n default: current)
  SETTIME                  SETTIME <unix_s.mmm> <utc_offset_min> with the PC clock at the
                           moment of sending (longterm_v2); --settime-every repeats it
  QUIT                     close the port and exit (do not, between CAL and CHECK)
"""
import argparse
import datetime as dt
import queue
import signal
import sys
import threading
import time
import zlib
from pathlib import Path

import serial

HERE = Path(__file__).resolve().parent
stop = False


def on_signal(signum, frame):
    global stop
    stop = True


ap = argparse.ArgumentParser()
ap.add_argument("--port", default="/dev/cu.usbmodem3101")
ap.add_argument("--baud", type=int, default=921600)        # ignored by the USB CDC port
ap.add_argument("--cmd-file", type=Path)
ap.add_argument("--data-dir", type=Path, default=HERE / "data")
ap.add_argument("--log-name", default="cal_terminal", help="terminal log file prefix")
ap.add_argument("--utc-offset-min", type=int, default=60, help="for SETTIME (60 = CET)")
ap.add_argument("--settime-every", type=float, default=0, help="send SETTIME every N s (0 = never)")
a = ap.parse_args()
signal.signal(signal.SIGINT, on_signal)
signal.signal(signal.SIGTERM, on_signal)
a.data_dir.mkdir(exist_ok=True)
stamp = f"{dt.datetime.now():%Y%m%d_%H%M%S}"
logp = a.data_dir / f"{a.log_name}_{stamp}.log"
log = logp.open("x", buffering=1)


def note(text: str) -> None:
    line = f"{dt.datetime.now():%Y-%m-%d %H:%M:%S.%f}"[:23] + " " + text
    log.write(line + "\n")
    print(line, flush=True)


commands: "queue.Queue[str]" = queue.Queue()
if sys.stdin.isatty():
    def keyboard():
        for l in sys.stdin:
            commands.put(l.strip())
    threading.Thread(target=keyboard, daemon=True).start()
if a.cmd_file:
    a.cmd_file.touch()
    offset = a.cmd_file.stat().st_size            # only lines added from now on


def poll_cmd_file() -> None:
    global offset
    if not a.cmd_file:
        return
    text = a.cmd_file.read_text()
    cut = text.rfind("\n") + 1                    # complete lines only
    if cut > offset:
        for c in text[offset:cut].splitlines():
            if c.strip():
                commands.put(c.strip())
        offset = cut


s = serial.Serial()
s.port, s.baudrate, s.timeout, s.exclusive = a.port, a.baud, 0.05, True
s.dtr = s.rts = False
s.open()
note(f"# CONTROL,start,port={a.port},log={logp.name}")
buf = b""
dump = None                                       # (file, path, bytes, sum) while a LOGDUMP arrives


def lines():
    """Read the port; yields complete lines (bytes, without the newline)."""
    global buf
    data = s.read(s.in_waiting or 1)
    if data:
        buf += data
    while b"\n" in buf:
        raw, buf = buf.split(b"\n", 1)
        yield raw.rstrip(b"\r")


def handle(raw: bytes) -> str:
    """Log one received line; returns it decoded."""
    global dump
    t = raw.decode(errors="replace")
    if dump is not None:
        if t.startswith("# DUMP_END,"):
            f, path, n, total = dump
            f.close()
            want = dict(kv.split("=") for kv in t.split(",")[1:])
            ok = int(want["bytes"]) == n and int(want["sum"]) == total
            note(t)
            note(f"# CONTROL,saved,{path.name},bytes={n},sum={total},{'OK' if ok else 'MISMATCH'}")
            dump = None
        else:
            data = raw + b"\n"
            dump[0].write(data)
            dump[2] += len(data)
            dump[3] += sum(data)
        return t
    if t.startswith("# DUMP_BEGIN,") and dump_requested:
        name = t.split(",")[1].strip("/").replace(".log", "")
        path = a.data_dir / f"board_{name}_{stamp}_{dt.datetime.now():%H%M%S}.log"
        dump = [path.open("wb"), path, 0, 0]
    if not t.startswith("# TL,"):
        note(t)
    return t


def send(line: str) -> None:
    s.write((line + "\n").encode())
    s.flush()


def wait_for(prefixes: tuple[str, ...], timeout: float) -> str | None:
    t_end = time.time() + timeout
    while time.time() < t_end and not stop:
        for raw in lines():
            t = handle(raw)
            if t.startswith(prefixes):
                return t
    return None


def upload(path: Path, name: str) -> None:
    data = path.read_bytes()
    if not data.endswith(b"\n") or b"\r" in data:
        note(f"# CONTROL,upload_refused,{path.name}: lines must end in LF only")
        return
    rows = data.decode().split("\n")[:-1]
    crc = zlib.crc32(data)
    note(f"# >>> UPLOAD {path} as {name}: {len(rows)} lines, crc32 0x{crc:08X}")
    send(f"TABLE BEGIN {name} {len(rows)} 0x{crc:08X}")
    if not (r := wait_for(("# TABLE_BEGIN,", "TABLE_ERR"), 5)) or r.startswith("TABLE_ERR"):
        note("# CONTROL,upload_aborted,no TABLE_BEGIN")
        return
    for i, row in enumerate(rows, 1):
        send(row)
        r = wait_for((f"# TL,{i}", "TABLE_ERR"), 5)
        if r is None or r.startswith("TABLE_ERR"):
            note(f"# CONTROL,upload_aborted,line {i}")
            return
    send("TABLE END")
    r = wait_for(("TABLE_OK", "TABLE_ERR"), 15)
    note(f"# CONTROL,upload_result,{r or 'no answer'}")


dump_requested = True                              # every LOGDUMP is saved
next_settime = time.time() + a.settime_every if a.settime_every else float("inf")


def settime() -> None:
    line = f"SETTIME {time.time():.3f} {a.utc_offset_min}"
    send(line)
    note(f"# >>> {line}")


try:
    while not stop:
        if time.time() >= next_settime:
            settime()
            next_settime += a.settime_every
        for raw in lines():
            handle(raw)
        poll_cmd_file()
        while not commands.empty():
            c = commands.get()
            if c == "QUIT":
                note("# CONTROL,quit")
                stop = True
                break
            if c == "^C":
                s.write(b"\x03"); s.flush()
                note("# >>> ^C")
            elif c.upper().startswith("UPLOAD "):
                parts = c.split()
                p = Path(parts[1]).expanduser()
                if not p.is_absolute():
                    p = (HERE / p) if (HERE / p).exists() else p
                if not p.exists():
                    note(f"# CONTROL,no_such_file,{p}")
                    continue
                upload(p, parts[2] if len(parts) > 2 else p.stem)
            elif c.upper() == "SETTIME":
                settime()
            elif c.upper().startswith("SAVELOG"):
                n = c.split()[1] if len(c.split()) > 1 else ""
                dump_requested = True
                send(f"LOGDUMP {n}".strip())
                note(f"# >>> LOGDUMP {n}".rstrip())
                if not wait_for(("# DUMP_END,", "# ERR,no_log"), 120):
                    note("# CONTROL,logdump_no_answer")
            else:
                send(c)
                note(f"# >>> {c}")
    if not log.closed:
        note("# CONTROL,stopped")
except serial.SerialException as e:
    note(f"# CONTROL,port_lost,{e}")
    sys.exit(1)
finally:
    s.close()
    log.close()
