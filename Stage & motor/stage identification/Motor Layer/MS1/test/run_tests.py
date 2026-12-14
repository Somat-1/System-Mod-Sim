#!/usr/bin/env python3
"""Offline checks for the MS1 firmware. No hardware needed.

    pip install ziglang wasmtime
    python run_tests.py

1. Strict compile of firmware/ms1/ms1.ino against the stub headers in stubs/
   (32-bit target like the ESP32; -Wall -Wextra -Wformat=2 -Wshadow; printf
   carries a format attribute, so every log line is checked against its
   arguments).
2. Closed-loop simulation (sim_ms1.cpp): the real sketch drives a virtual
   stage and a TMC2209 register model (IFCNT, CS_ACTUAL, MSCNT on the
   step/2 + k*step grids) through boot, homing, phase alignment, the gates and
   the whole table, compiled to WebAssembly and run under wasmtime. Scenarios:
   real (sigma +1, operator presses n 45 s into the HOLD), dry (sigma -1,
   auto-continue), lost_pulse, cs_stuck, ctrl_c, bad_version.

The stubs mirror only the calls the sketch makes (Arduino-ESP32 core 3.x,
TMCStepper 0.7, IDF 5 RMT TX). The Arduino IDE compile on the bench is still
the real check of the APIs; this catches logic, syntax and format errors.
"""
from __future__ import annotations

import csv
import json
import os
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
FW = os.path.join(ROOT, "firmware", "ms1", "ms1.ino")
TABLE = os.path.join(ROOT, "sequence", "ms1_command_table.csv")
SUMMARY = os.path.join(ROOT, "sequence", "ms1_summary.json")
WARN = ["-Wall", "-Wextra", "-Wformat=2", "-Wshadow", "-Wno-unused-parameter",
        "-Wno-gnu-anonymous-struct", "-Wno-nested-anon-types"]


def zig(args):
    return subprocess.run([sys.executable, "-m", "ziglang", "c++"] + args,
                          capture_output=True, text=True)


def run_wasm(wasm: str, scenario: str, out_path: str) -> str:
    from wasmtime import Engine, ExitTrap, Linker, Module, Store, WasiConfig
    engine = Engine()
    store = Store(engine)
    wasi = WasiConfig()
    wasi.argv = ["sim_ms1", scenario]
    wasi.stdout_file = out_path
    wasi.inherit_stderr()
    store.set_wasi(wasi)
    linker = Linker(engine)
    linker.define_wasi()
    inst = linker.instantiate(store, Module.from_file(engine, wasm))
    try:
        inst.exports(store)["_start"](store)
    except ExitTrap:
        pass
    with open(out_path, encoding="utf-8", errors="replace") as fh:
        return fh.read()


def kv(line: str) -> dict:
    out = {}
    for part in line.strip().split(",")[1:]:
        if "=" in part:
            k, v = part.split("=", 1)
            out[k] = v
    return out


def first(text: str, prefix: str) -> dict | None:
    for line in text.splitlines():
        if line.startswith(prefix):
            return kv(line)
    return None


def all_of(text: str, prefix: str) -> list:
    return [kv(l) for l in text.splitlines() if l.startswith(prefix)]


def seg_rows(text: str) -> list:
    keys = ["row", "block", "type", "mres", "side", "part", "arg", "u_target", "cmd_steps",
            "pulses", "mscnt_start", "mscnt_end", "start_ms", "end_ms", "last_edge_us",
            "drv_status", "aux", "flags"]
    rows = []
    for line in text.splitlines():
        if line.startswith("# SEG,"):
            rows.append(dict(zip(keys, line.strip().split(",")[1:])))
    return rows


class Report:
    def __init__(self):
        self.ok = True

    def check(self, name: str, cond: bool, detail: str = "") -> None:
        self.ok &= bool(cond)
        print(f"   {'ok  ' if cond else 'FAIL'} {name}" + (f"  ({detail})" if detail else ""))


def check_full_run(rep: Report, text: str, table: list, plan_ms: int, mode: str) -> None:
    done = first(text, "# SEQ_DONE")
    rep.check("run completes", done is not None and done.get("complete") == "1",
              str(done))
    if not done:
        return
    rep.check(f"mode {mode}", done.get("mode") == mode)
    rows = seg_rows(text)
    rep.check("one record per table row", len(rows) == len(table), f"{len(rows)}/{len(table)}")
    same = all(r["row"] == t["row"] and r["type"] == t["type"] and r["u_target"] == t["u_target"]
               and r["mres"] == t["mres"] for r, t in zip(rows, table))
    rep.check("records match the table (row, type, target, MRES)", same)
    rep.check("no record flagged", all(r["flags"] == "0" for r in rows))
    sw = [r for r in rows if r["type"] == "setmres"]
    rep.check(f"MSCNT unchanged across all {len(sw)} MRES switches",
              all(r["mscnt_start"] == r["mscnt_end"] for r in sw))
    grid = all((int(r["mscnt_end"]) % (256 // int(r["mres"]))) ==
               ((256 // int(r["mres"])) // 2 if int(r["mres"]) < 256 else 0) for r in sw)
    rep.check("MSCNT on the target grid after every switch", grid)
    mot = [r for r in rows if r["type"] in ("move", "step")]
    rep.check("pulses = commanded steps in every motion segment",
              all(r["pulses"] == r["cmd_steps"] for r in mot))
    late = [int(r["end_ms"]) - int(r["last_edge_us"]) / 1000.0 for r in rows if r["type"] == "step"]
    want = [int(t["end_offset_ms"]) for t in table if t["type"] == "step"]
    rep.check("every single-step dwell lasts its offset after the pulse",
              all(l >= w - 1 for l, w in zip(late, want)),
              f"min margin {min(l - w for l, w in zip(late, want)):.2f} ms")
    gap = []
    steps = [r for r in rows if r["type"] == "step"]
    for a, b in zip(steps, steps[1:]):
        if int(b["row"]) == int(a["row"]) + 1:
            gap.append((int(b["last_edge_us"]) - int(a["last_edge_us"])) / 1000.0)
    rep.check("consecutive single steps 1500-1530 ms apart",
              all(1500 <= g <= 1530 for g in gap if g < 3000),
              f"{min(g for g in gap if g < 3000):.1f}-{max(g for g in gap if g < 3000):.1f} ms")
    cur = [r for r in rows if r["type"] == "setcur"]
    dec = [(int(r["aux"], 16) >> 16, (int(r["aux"], 16) >> 8) & 0xFF, int(r["aux"], 16) & 0xFF)
           for r in cur]
    rep.check("every current write: IFCNT +1 and CS_ACTUAL = CS",
              all(w == 1 and a == c for w, a, c in dec), str([c for _, _, c in dec]))
    active = int(done["active_ms"])
    rep.check("active time within 1 % of plan", abs(active - plan_ms) <= 0.01 * plan_ms,
              f"{active / 60000:.2f} vs {plan_ms / 60000:.2f} min")
    rep.check("ends at CS 11, motor energized", done.get("cs_now") == "11" and
              done.get("motor_energized") == "1")


def main() -> int:
    tmp = tempfile.mkdtemp(prefix="ms1_test_")
    rep = Report()
    with open(TABLE, encoding="utf-8") as fh:
        table = list(csv.DictReader(fh))
    with open(SUMMARY, encoding="utf-8") as fh:
        plan_ms = round(json.load(fh)["duration_min"] * 60000)

    print("1. strict compile against stubs/ (x86-linux-musl, 32-bit long)")
    r = zig(["-target", "x86-linux-musl", "-std=gnu++17", "-O2", "-c", "-x", "c++",
             "-o", os.path.join(tmp, "fw.o"), "-I", os.path.join(HERE, "stubs"),
             "-I", os.path.dirname(FW)] + WARN + [FW])
    out = (r.stdout + r.stderr).strip()
    rep.check("compiles without warnings", r.returncode == 0 and not out, out[:3000])

    print("2. closed-loop simulation")
    wasm = os.path.join(tmp, "sim_ms1.wasm")
    r = zig(["-target", "wasm32-wasi", "-std=gnu++17", "-O2", "-fno-exceptions",
             "-Wno-gnu-anonymous-struct", "-Wno-nested-anon-types",
             "-I", os.path.join(HERE, "stubs"), os.path.join(HERE, "sim_ms1.cpp"), "-o", wasm])
    if r.returncode != 0:
        print(r.stdout + r.stderr)
        return 1
    logs = {}
    for sc in ("real", "dry", "lost_pulse", "cs_stuck", "ctrl_c", "bad_version"):
        t0 = time.time()
        logs[sc] = run_wasm(wasm, sc, os.path.join(tmp, f"{sc}.log"))
        print(f"   simulated {sc} in {time.time() - t0:.0f} s", flush=True)
    keep = os.path.join(HERE, "sim_real.log")
    with open(keep, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(logs["real"])

    t = logs["real"]
    print(" real")
    rep.check("register check passes at boot", (first(t, "# REGCHECK") or {}).get("pass") == "1")
    rep.check("run refused before homing", "reason=not_ready" in t)
    pa = first(t, "# PHASE_ALIGN") or {}
    rep.check("phase aligned: MSCNT 8 at P2, shift <= 528 counts",
              pa.get("mscnt_p2") == "8" and abs(int(pa.get("frame_shift_u", "9999"))) <= 528, str(pa))
    rep.check("run refused by the gates (warm-up, isolation, quality)", "reason=gate" in t)
    hdr = first(t, "# SESSION") or {}
    rep.check("header carries both hashes", len(hdr.get("table_sha256", "")) == 64 and
              len(hdr.get("config_sha256", "")) == 64)
    en = all_of(t, "# ENERGIZED")
    rep.check("header logs time since energizing", any(e.get("warm") == "1" for e in en))
    rep.check("header logs isolation table and signal quality",
              "# TABLE_STATE,isolation=passive" in t and 'SIGNAL_QUALITY,note="sim 15mm' in t)
    regs = all_of(t, "# REGCHECK")
    rep.check("registers re-checked at run start", len(regs) >= 3 and regs[-1].get("pass") == "1")
    rep.check("HOLD reached, operator n honoured", "# HOLD," in t and "# CONTINUE,held_ms=" in t)
    check_full_run(rep, t, table, plan_ms, "real")
    m = {l.split(",")[1]: kv(l) for l in t.splitlines() if l.startswith("## SIM,")}
    if "quality_positions" in m and "end" in m:
        o1 = int(m["quality_positions"]["g_pos"]) - int(m["quality_positions"]["positionU"])
        o2 = int(m["end"]["g_pos"]) - int(m["end"]["positionU"])
        rep.check("virtual carriage follows the frame end to end", o1 == o2, f"{o1} vs {o2}")
    rows = seg_rows(t)
    c_sw = [r for r in rows if r["type"] == "setmres" and r["block"].startswith("C_") and r["mres"] == "16"]
    rep.check("C staircases start at MSCNT 8 / 344 / 696 (P2 / P1 / P3)",
              [r["mscnt_end"] for r in c_sw] == ["8", "344", "696"],
              str([(r["block"], r["mscnt_end"]) for r in c_sw]))

    t = logs["dry"]
    print(" dry (sigma -1, HOLD auto-continues)")
    pa = first(t, "# PHASE_ALIGN") or {}
    rep.check("sigma -1 detected, MSCNT 8 at P2", pa.get("sigma") == "-1" and pa.get("mscnt_p2") == "8",
              str(pa))
    check_full_run(rep, t, table, plan_ms, "dry")
    done = first(t, "# SEQ_DONE") or {}
    rep.check("dry HOLD lasted ~10 s", 9000 <= int(done.get("hold_ms", 0)) <= 11000,
              done.get("hold_ms", "?"))
    rows = seg_rows(t)
    c_sw = [r for r in rows if r["type"] == "setmres" and r["block"].startswith("C_") and r["mres"] == "16"]
    rep.check("C staircases at MSCNT 8 / 696 / 344 with sigma -1",
              [r["mscnt_end"] for r in c_sw] == ["8", "696", "344"])

    t = logs["lost_pulse"]
    print(" lost_pulse")
    done = first(t, "# SEQ_DONE") or {}
    rows = seg_rows(t)
    rep.check("aborts on the MSCNT check", done.get("complete") == "0" and done.get("check_fault") == "1",
              str(done))
    rep.check("the faulting record is flagged MSCNT-phase",
              bool(rows) and int(rows[-1]["flags"]) & 2 == 2, rows[-1]["flags"] if rows else "")
    rep.check("motor stays energized at CS 11", done.get("motor_energized") == "1" and
              done.get("cs_now") == "11")
    rep.check("partial log still dumped", "# DUMP_DONE" in t and len(rows) == int(done.get("segments", -1)))

    t = logs["cs_stuck"]
    print(" cs_stuck")
    done = first(t, "# SEQ_DONE") or {}
    rep.check("aborts at the first current change", "reason=current_readback,cs=7" in t and
              done.get("block") == "E", str(done))
    rep.check("run current restored, motor energized", done.get("cs_now") == "11" and
              done.get("motor_energized") == "1")

    t = logs["ctrl_c"]
    print(" ctrl_c")
    done = first(t, "# SEQ_DONE") or {}
    rep.check("Ctrl+C aborts the run", done.get("aborted") == "1" and done.get("complete") == "0",
              str(done))
    rep.check("motor stays energized", done.get("motor_energized") == "1")

    t = logs["bad_version"]
    print(" bad_version")
    rc = first(t, "# REGCHECK") or {}
    rd = first(t, "# READY") or {}
    rep.check("register check fails, motor never energized",
              rc.get("pass") == "0" and rd.get("energized") == "0" and "# HOMED" not in t,
              f"{rc} {rd}")

    print("\nALL PASSED" if rep.ok else "\nFAILURES ABOVE")
    return 0 if rep.ok else 1


if __name__ == "__main__":
    sys.exit(main())
