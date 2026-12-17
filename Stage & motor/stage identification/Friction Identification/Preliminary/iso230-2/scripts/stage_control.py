#!/usr/bin/env python3
"""Keep the drift_hold board's port open and pass commands to it (non-interactive).

    python scripts/stage_control.py --cmd-file PATH [--init "HOME" "END NEG"] [--port P]

Opening the ESP32-S3's USB serial port restarts the board, which forgets the
homing, so this process holds the port for the whole session. Commands come
from --init (in order) and then from lines appended to --cmd-file:

  any firmware command   HOME, END NEG, END POS 0.5, SWEEP 1.0, STATUS, OFF, ...
  ^C                     sends the byte 0x03 at once (aborts a move)
  QUIT                   closes the port and exits (the board keeps its state
                         while powered; reopening the port restarts it)

The firmware discards anything typed while the stage moves, so each command
is sent only after the previous one has finished (HOMED, AT_END, PARKED,
SWEEP_DONE, STAT, an error, ...). Everything the board sends is logged with a
timestamp to data/stage_terminal_<stamp>.log and echoed to stdout.
"""
from __future__ import annotations

import argparse
import collections
import datetime as dt
import glob
import re
import signal
import sys
import time
from pathlib import Path

import serial

LOG_DIR = Path(__file__).resolve().parent.parent / "data"
DONE = re.compile(r"^(HOMED|AT_END|PARKED|SWEEP_DONE|HOLD |MOTOR_ON|MOTOR_OFF|STAT,"
                  r"|# ERR|# UNKNOWN|# IGNORED"
                  r"|EV,|STOP,|FAULT,|# CMD,|# REFUSED|PLAN,)")   # thermal_slope_v2 queues commands
stop = False


def on_signal(signum, frame):  # noqa: ARG001
    global stop
    stop = True


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--cmd-file", type=Path, required=True)
    ap.add_argument("--init", nargs="*", default=[])
    a = ap.parse_args()
    port = a.port or (sorted(glob.glob("/dev/cu.usbmodem*")) or [None])[0]
    if not port:
        raise SystemExit("no /dev/cu.usbmodem* port")
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    a.cmd_file.write_text("")                      # start with an empty queue
    offset = 0

    LOG_DIR.mkdir(exist_ok=True)
    logp = LOG_DIR / f"stage_terminal_{dt.datetime.now():%Y%m%d_%H%M%S}.log"
    log = logp.open("a", buffering=1)

    def note(text: str) -> None:
        line = f"{dt.datetime.now():%Y-%m-%d %H:%M:%S} {text}"
        log.write(line + "\n")
        print(line, flush=True)

    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, 115200, 0.1
    s.dtr = s.rts = False
    s.open()
    note(f"# CONTROL,start,port={port},cmd_file={a.cmd_file},log={logp.name}")

    queue = collections.deque(a.init)
    busy = True                                    # until the boot banner
    boot_deadline = time.time() + 10
    buf = b""
    try:
        while not stop:
            buf += s.read(4096)
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                ln = raw.decode(errors="replace").rstrip("\r")
                note(ln)
                if ln.startswith("# No motion on boot") or DONE.match(ln):
                    busy = False
            if busy and boot_deadline and time.time() > boot_deadline:
                note("# CONTROL,no_boot_banner (assuming the board is idle)")
                busy = False
            # new lines in the command file
            text = a.cmd_file.read_text()
            if len(text) > offset:
                new, offset = text[offset:], len(text)
                for c in new.splitlines():
                    c = c.strip()
                    if not c:
                        continue
                    if c == "^C":
                        s.write(b"\x03"); s.flush(); note("# >>> Ctrl+C")
                    elif c.upper() == "QUIT":
                        note("# CONTROL,quit")
                        return 0
                    else:
                        queue.append(c)
            if not busy and queue:
                c = queue.popleft()
                s.write((c + "\n").encode()); s.flush()
                note(f"# >>> {c}")
                busy = True
                boot_deadline = 0
        note("# CONTROL,signal")
        return 0
    finally:
        s.close()
        log.close()


if __name__ == "__main__":
    sys.exit(main())
