#!/usr/bin/env python3
"""Interferometer alignment sweep with the drift_hold firmware (non-interactive).

    python scripts/alignment_sweep.py [--speed 1.0] [--port /dev/cu.usbmodem3101]
                                      [--stop-file PATH] [--no-home]

Opens the port with DTR and RTS low (the ESP32-S3 still restarts on open, and
drift_hold never moves on boot), sends HOME, then SWEEP <speed>: the stage
shuttles between the two soft limits until this script is stopped. Stop it
with Ctrl+C, SIGTERM, or by creating the stop file; the script then sends the
byte 0x03, waits for SWEEP_DONE and exits with the stage standing still and
the driver enabled.

Everything the board sends is logged with a timestamp to
data/alignment_terminal_<stamp>.log and echoed to stdout.
"""
from __future__ import annotations

import argparse
import datetime as dt
import glob
import signal
import sys
import time
from pathlib import Path

import serial

LOG_DIR = Path(__file__).resolve().parent.parent / "data"
stop = False


def on_signal(signum, frame):  # noqa: ARG001
    global stop
    stop = True


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--stop-file", type=Path, default=None)
    ap.add_argument("--no-home", action="store_true")
    a = ap.parse_args()
    port = a.port or (sorted(glob.glob("/dev/cu.usbmodem*")) or [None])[0]
    if not port:
        raise SystemExit("no /dev/cu.usbmodem* port")
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    if a.stop_file and a.stop_file.exists():
        a.stop_file.unlink()

    LOG_DIR.mkdir(exist_ok=True)
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    logp = LOG_DIR / f"alignment_terminal_{stamp}.log"
    log = logp.open("a", buffering=1)

    def note(text: str) -> None:
        line = f"{dt.datetime.now():%Y-%m-%d %H:%M:%S} {text}"
        log.write(line + "\n")
        print(line, flush=True)

    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, 115200, 0.1
    s.dtr = s.rts = False
    s.open()
    note(f"# RUNNER,start,port={port},speed_mm_s={a.speed},log={logp.name}")
    buf = b""

    def lines():
        nonlocal buf
        buf += s.read(4096)
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            yield raw.decode(errors="replace").rstrip("\r")

    def wait_for(prefixes, timeout, fail=("# ERR",)):
        t0 = time.time()
        while time.time() - t0 < timeout:
            for ln in lines():
                note(ln)
                if ln.startswith(prefixes):
                    return ln
                if ln.startswith(fail):
                    return ln
            if stop:
                return None
        return None

    def send(cmd: bytes, text: str) -> None:
        s.write(cmd)
        s.flush()
        note(f"# >>> {text}")

    try:
        if not wait_for(("# No motion on boot",), 10):
            note("# RUNNER,no_boot_banner (continuing; board may not have restarted)")
        if not a.no_home:
            send(b"HOME\n", "HOME")
            r = wait_for(("HOMED",), 600)
            if not r or not r.startswith("HOMED"):
                note(f"# RUNNER,abort,homing_failed,{r}")
                if r is None:
                    send(b"\x03", "Ctrl+C")
                return 1
        send(f"SWEEP {a.speed:.3f}\n".encode(), f"SWEEP {a.speed:.3f}")
        r = wait_for(("SWEEP_BEGIN",), 5)
        if not r or not r.startswith("SWEEP_BEGIN"):
            note(f"# RUNNER,abort,sweep_not_started,{r}")
            return 1
        while not stop and not (a.stop_file and a.stop_file.exists()):
            for ln in lines():
                note(ln)
                if ln.startswith("SWEEP_DONE"):
                    note("# RUNNER,sweep_ended_by_board")
                    return 1
        send(b"\x03", "Ctrl+C (stop requested)")
        r = wait_for(("SWEEP_DONE",), 10, fail=())
        note(f"# RUNNER,stopped,{'ok' if r else 'no SWEEP_DONE seen'}")
        return 0
    finally:
        s.close()
        log.close()


if __name__ == "__main__":
    sys.exit(main())
