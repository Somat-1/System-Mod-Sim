#!/usr/bin/env python3
"""PC logger for the scale-tracking campaign (ESP32-S3 + TMC2209 stage).

Runs on the IDS PC, next to the IDS logger, for as long as the campaign runs.

- Opens the ESP32 port with DTR and RTS low (no reset on connect) and
  reconnects automatically when the port drops.
- Prefixes every line with the PC time and writes one file per hour:
      <outdir>/<prefix>_YYYY-MM-DD_HH.csv     line = pc_time,<ESP32 line>
- Keeps the ESP32 clock set: SETTIME at connect, at every full hour, and at
  once when a BOOT line arrives.
- Loses nothing to a disconnect: on every connect it sends
  HELLO <boot> <last_seq> <tag> and the ESP32 re-sends what is missing from
  its log ring. Lines are de-duplicated by (boot, seq) and written in order.
- Writes <outdir>/heartbeat.txt every 10 s (last line, its age, counters).
- Operator commands: type them into this console (sent as typed), or put them
  into <outdir>/inbox.txt (one per line; sent, then moved to inbox_sent/).
  Ctrl+C stops this logger only; type ABORT to abort the ESP32.

    pip install pyserial
    python scale_logger.py --port COM5 --outdir D:/scale_tracking_logs
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import queue
import re
import sys
import threading
import time
from pathlib import Path

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover
    sys.exit("pyserial is required: pip install pyserial")

LINE_RE = re.compile(r"^(-?\d+),(\d+),(\d+),([A-Z][A-Z0-9_]*)(?:,(.*))?$")
REPLAY_RE = re.compile(r"^#REPLAY,boot=(\d+),tag=([0-9A-Fa-f]+),from=(\d+)")
BOOT_TAG_RE = re.compile(r"(?:^|,)boot_no=(\d+),tag=([0-9A-Fa-f]+)")
KNOWN_VIDS = (0x303A, 0x10C4, 0x1A86)          # Espressif USB, CP210x, CH34x
ECHO_TYPES = {"EV", "STOP", "ERR", "OK", "INFO", "SCHED", "STATUS", "HELP", "CMD"}

HEADER = (
    "# scale-tracking campaign log (scale_logger.py)\n"
    "# line: pc_time,<ESP32 line>; ESP32 line: wall_ms,boot,seq,type,fields...\n"
    "# wall_ms: ESP32 epoch time in ms (UTC); negative = ESP32 clock not set yet "
    "(minus the ms since boot)\n"
    "# STOP: block_no,run_id,stop_id,target_mm,dir,step_count,MSCNT,settle_start_ms,"
    "record_start_ms,record_end_ms,run_date,phase,mscnt_err,drv_status\n"
    "# STAT: enabled,step_count,MSCNT,CS_ACTUAL,stst,otpw,ot,GSTAT,uv_cp,state,pos_valid,"
    "armed,drv_status\n"
    "# EV: name,key=value,...    pc_time,PC,... = notes of this logger    "
    "pc_time,#REPLAY,... = ESP32 replay marker\n"
)


def now_local() -> dt.datetime:
    return dt.datetime.now().astimezone()


def iso(t: dt.datetime) -> str:
    return t.isoformat(timespec="milliseconds")


def utc_offset_min(t: dt.datetime | None = None) -> int:
    off = (t or now_local()).utcoffset()
    return int(off.total_seconds() // 60) if off else 0


class HourlyFiles:
    """One file per local hour; every line flushed as it is written."""

    def __init__(self, outdir: Path, prefix: str):
        self.outdir, self.prefix = outdir, prefix
        self.key: str | None = None
        self.fh = None
        self.path: Path | None = None

    def write(self, text: str, t: dt.datetime) -> None:
        key = t.strftime("%Y-%m-%d_%H")
        if key != self.key:
            self.close()
            self.path = self.outdir / f"{self.prefix}_{key}.csv"
            new = not self.path.exists()
            self.fh = open(self.path, "a", encoding="utf-8", newline="\n")
            if new:
                self.fh.write(HEADER)
            self.key = key
        self.fh.write(text + "\n")
        self.fh.flush()

    def close(self) -> None:
        if self.fh:
            self.fh.close()
            self.fh = None


class PeerState:
    """(boot, tag, last seq written), kept on disk so a logger restart resumes."""

    def __init__(self, path: Path):
        self.path = path
        self.boot, self.tag, self.seq = 0, "", 0
        self._dirty, self._saved = False, 0.0
        try:
            d = json.loads(path.read_text(encoding="utf-8"))
            self.boot, self.tag, self.seq = int(d["boot"]), str(d["tag"]).upper(), int(d["seq"])
        except (OSError, ValueError, KeyError):
            pass

    def set(self, boot: int, tag: str, seq: int) -> None:
        self.boot, self.tag, self.seq = boot, tag.upper(), seq
        self._dirty = True

    def save(self, force: bool = False) -> None:
        if not self._dirty or (not force and time.monotonic() - self._saved < 2.0):
            return
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps({"boot": self.boot, "tag": self.tag, "seq": self.seq}),
                       encoding="utf-8")
        os.replace(tmp, self.path)
        self._dirty, self._saved = False, time.monotonic()


class Logger:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.outdir = Path(args.outdir)
        self.outdir.mkdir(parents=True, exist_ok=True)
        (self.outdir / "inbox_sent").mkdir(exist_ok=True)
        self.files = HourlyFiles(self.outdir, args.prefix)
        self.state = PeerState(self.outdir / "logger_state.json")
        self.ser: serial.Serial | None = None
        self.port: str | None = None
        self.rxbuf = bytearray()
        self.cmdq: queue.Queue[str] = queue.Queue()
        self.last_settime_hour: str | None = None
        self.last_settime_mono = -1e9
        self.last_hello = -1e9
        self.gap_pending: str | None = None      # a skipped line is waiting for a replay
        self.last_connect_note = -1e9
        self.connected_since: dt.datetime | None = None
        self.last_rx: dt.datetime | None = None
        self.last_line = self.last_stat = self.last_ev = ""
        self.counts = {"lines": 0, "duplicates": 0, "replay_requests": 0,
                       "lost_on_esp32": 0, "raw": 0}
        self.next_heartbeat = 0.0

    # ------------------------------------------------------------ output
    def note(self, msg: str) -> None:
        t = now_local()
        line = f"{iso(t)},PC,{msg}"
        self.files.write(line, t)
        print(line, flush=True)

    # -------------------------------------------------------- connection
    def find_port(self) -> str | None:
        if self.args.port:
            return self.args.port
        cands = [p for p in list_ports.comports() if p.vid in KNOWN_VIDS]
        cands.sort(key=lambda p: (p.vid != 0x303A, p.device))
        return cands[0].device if cands else None

    def connect(self) -> bool:
        port = self.find_port()
        if not port:
            self._connect_note("CONNECT_WAIT,no_port_found")
            return False
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = self.args.baud
        ser.timeout = 0.1
        ser.write_timeout = 2.0
        ser.dtr = False                       # set before open: no reset on connect
        ser.rts = False
        try:
            ser.open()
        except (serial.SerialException, OSError) as exc:
            self._connect_note(f"CONNECT_FAILED,port={port},{exc}")
            return False
        if self.args.dtr_high:
            ser.dtr = True                    # TinyUSB CDC builds only send with DTR set
        self.ser, self.port = ser, port
        self.rxbuf.clear()
        self.connected_since = now_local()
        self.note(f"CONNECTED,port={port},baud={self.args.baud}")
        self.send_hello("connect")
        self.send_settime("connect")
        return True

    def _connect_note(self, msg: str) -> None:
        if time.monotonic() - self.last_connect_note > 60:
            self.last_connect_note = time.monotonic()
            self.note(msg)

    def disconnect(self, why: str) -> None:
        try:
            if self.ser:
                self.ser.close()
        except (serial.SerialException, OSError):
            pass
        self.ser = None
        self.connected_since = None
        self.note(f"DISCONNECTED,{why}")

    def send(self, text: str, quiet: bool = False) -> bool:
        if not self.ser:
            self.note(f"NOT_SENT,not_connected,{text}")
            return False
        try:
            self.ser.write((text + "\n").encode("ascii", "replace"))
        except (serial.SerialException, OSError) as exc:
            self.disconnect(f"write_failed,{exc}")
            return False
        if not quiet:
            self.note(f"SENT,{text}")
        return True

    def send_settime(self, why: str) -> None:
        t = now_local()
        off = utc_offset_min(t)
        if self.send(f"SETTIME {time.time():.3f} {off}", quiet=True):
            self.note(f"SETTIME_SENT,why={why},utc_offset_min={off}")
        self.last_settime_hour = t.strftime("%Y%m%d%H")
        self.last_settime_mono = time.monotonic()

    def send_hello(self, why: str) -> None:
        cmd = f"HELLO {self.state.boot} {self.state.seq}"
        if self.state.tag:
            cmd += f" {self.state.tag}"
        self.last_hello = time.monotonic()
        if self.send(cmd, quiet=True):
            self.note(f"HELLO_SENT,why={why},boot={self.state.boot},seq={self.state.seq}")

    def request_replay(self, why: str) -> None:
        self.gap_pending = why
        if time.monotonic() - self.last_hello >= 3.0:
            self.counts["replay_requests"] += 1
            self.send_hello(why)

    # ------------------------------------------------------------- lines
    def handle(self, raw: bytes) -> None:
        t = now_local()
        text = raw.decode("utf-8", "replace").rstrip("\r")
        if not text:
            return
        self.last_rx = t
        if text.startswith("#REPLAY"):
            self.files.write(f"{iso(t)},{text}", t)
            self.gap_pending = None
            m = REPLAY_RE.match(text)
            if m:
                boot, tag, first = int(m[1]), m[2].upper(), int(m[3])
                if (boot, tag) != (self.state.boot, self.state.tag):
                    self.note(f"NEW_BOOT,boot={boot},tag={tag},from_seq={first}")
                    self.state.set(boot, tag, first - 1)
                elif first > self.state.seq + 1:
                    lost = first - 1 - self.state.seq
                    self.counts["lost_on_esp32"] += lost
                    self.note(f"GAP,seq={self.state.seq + 1}..{first - 1},lines={lost},"
                              "reason=no_longer_in_the_ESP32_ring")
                    self.state.set(boot, tag, first - 1)
            return
        m = LINE_RE.match(text)
        if not m:
            self.counts["raw"] += 1                # outside the protocol (boot ROM, crash dump)
            self.files.write(f"{iso(t)},{text}", t)
            print(f"{iso(t)},{text}", flush=True)
            return
        boot, seq, typ, rest = int(m[2]), int(m[3]), m[4], m[5] or ""
        is_boot_line = typ == "EV" and rest.startswith("BOOT,")
        if is_boot_line:
            bm = BOOT_TAG_RE.search(rest)
            tag = bm[2].upper() if bm else ""
            if (boot, tag) != (self.state.boot, self.state.tag):
                self.note(f"NEW_BOOT,boot={boot},tag={tag},from_seq={seq}")
                self.state.set(boot, tag, seq - 1)
        if boot != self.state.boot:
            self.request_replay("unknown_boot")
            return
        if seq <= self.state.seq:
            self.counts["duplicates"] += 1
            return
        if seq > self.state.seq + 1:
            self.request_replay(f"gap_{self.state.seq + 1}_{seq - 1}")
            return
        self.files.write(f"{iso(t)},{text}", t)
        self.state.set(boot, self.state.tag, seq)
        self.gap_pending = None
        self.counts["lines"] += 1
        self.last_line = text
        if typ == "STAT":
            self.last_stat = text
        elif typ == "EV":
            self.last_ev = text
        if typ in ECHO_TYPES or (typ == "STAT" and self.args.echo_stat):
            print(f"{iso(t)},{text}", flush=True)
        if is_boot_line and time.monotonic() - self.last_settime_mono > 5.0:
            self.send_settime("boot")             # a live reboot; a replayed BOOT line needs none

    # ---------------------------------------------------------- periodic
    def poll_inbox(self) -> None:
        inbox = self.outdir / "inbox.txt"
        if not inbox.exists():
            return
        try:
            lines = inbox.read_text(encoding="utf-8").splitlines()
            dest = self.outdir / "inbox_sent" / f"inbox_{now_local():%Y%m%d_%H%M%S}.txt"
            os.replace(inbox, dest)
        except OSError:
            return
        for line in lines:
            line = line.strip()
            if line and not line.startswith("#"):
                self.note(f"INBOX,{line}")
                self.cmdq.put(line)

    def write_heartbeat(self) -> None:
        t = now_local()
        age = f"{(t - self.last_rx).total_seconds():.1f} s ago" if self.last_rx else "never"
        conn = (f"yes ({self.port} since {iso(self.connected_since)})"
                if self.ser and self.connected_since else "NO")
        text = "\n".join([
            f"updated: {iso(t)}",
            f"connected: {conn}",
            f"esp32: boot {self.state.boot} tag {self.state.tag or '-'} last_seq {self.state.seq}",
            f"last_rx: {iso(self.last_rx) if self.last_rx else '-'} ({age})",
            f"last_line: {self.last_line}",
            f"last_STAT: {self.last_stat}",
            f"last_EV: {self.last_ev}",
            "counts: " + ", ".join(f"{k} {v}" for k, v in self.counts.items()),
            f"log_file: {self.files.path or '-'}",
            "",
        ])
        tmp = self.outdir / "heartbeat.tmp"
        try:
            tmp.write_text(text, encoding="utf-8")
            os.replace(tmp, self.outdir / "heartbeat.txt")
        except OSError:
            pass

    def periodic(self) -> None:
        if self.ser and now_local().strftime("%Y%m%d%H") != self.last_settime_hour:
            self.send_settime("hourly")
        if self.ser and self.gap_pending:
            self.request_replay(self.gap_pending)    # retried every 3 s until the replay comes
        self.poll_inbox()
        while self.ser and not self.cmdq.empty():
            self.send(self.cmdq.get_nowait())
        if time.monotonic() >= self.next_heartbeat:
            self.next_heartbeat = time.monotonic() + 10.0
            self.write_heartbeat()
        self.state.save()

    # --------------------------------------------------------------- run
    def run(self) -> None:
        self.note(f"LOGGER_START,outdir={self.outdir},resume_boot={self.state.boot},"
                  f"resume_seq={self.state.seq}")
        try:
            while True:
                if not self.ser:
                    if not self.connect():
                        self.periodic()
                        time.sleep(2.0)
                        continue
                try:
                    data = self.ser.read(self.ser.in_waiting or 1)
                except (serial.SerialException, OSError) as exc:
                    self.disconnect(f"read_failed,{exc}")
                    continue
                if data:
                    self.rxbuf += data
                    while True:
                        i = self.rxbuf.find(b"\n")
                        if i < 0:
                            break
                        line = bytes(self.rxbuf[:i])
                        del self.rxbuf[:i + 1]
                        self.handle(line)
                    if len(self.rxbuf) > 16384:   # no newline for 16 kB: keep it as raw text
                        self.handle(bytes(self.rxbuf))
                        self.rxbuf.clear()
                self.periodic()
        except KeyboardInterrupt:
            self.note("LOGGER_STOP,ctrl-c")
        finally:
            self.state.save(force=True)
            self.write_heartbeat()
            if self.ser:
                try:
                    self.ser.close()
                except (serial.SerialException, OSError):
                    pass
            self.files.close()


def stdin_reader(q: queue.Queue) -> None:
    try:
        for line in sys.stdin:
            line = line.strip()
            if line:
                q.put(line)
    except (OSError, ValueError):
        pass


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port (e.g. COM5); default: the ESP32 found by USB id")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--outdir", default="scale_tracking_logs")
    ap.add_argument("--prefix", default="scale")
    ap.add_argument("--echo-stat", action="store_true", help="also print STAT lines")
    ap.add_argument("--dtr-high", action="store_true",
                    help="raise DTR after opening (only for TinyUSB CDC firmware builds)")
    ap.add_argument("--no-stdin", action="store_true", help="do not read commands from the console")
    args = ap.parse_args()
    logger = Logger(args)
    if not args.no_stdin and sys.stdin is not None:
        threading.Thread(target=stdin_reader, args=(logger.cmdq,), daemon=True).start()
    logger.run()


if __name__ == "__main__":
    main()
