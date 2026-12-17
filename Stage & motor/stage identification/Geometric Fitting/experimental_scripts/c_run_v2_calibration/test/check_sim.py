"""Checks the simulated longterm_v1 logs (run_sims.sh writes them).

    python check_sim.py <out_dir>

For every scenario: the flash log equals the USB log, no flash write while
pulses were queued, no pulse with the motor off, the script completed, and
every stop is where and as long as it should be.  Then the expectations of
each scenario (what must and must not appear).
"""
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SEQ = HERE.parent / "sequence"
SETTLE_RECORD_MS = 2500
BLOCK_DWELL_MS = 8000
P_DATUM = 98160


def table(path: Path) -> list[tuple[int, int, int]]:
    """(target_id, dir, step_corrected) per stop."""
    out = []
    for l in path.read_text().splitlines():
        if l[:1].isdigit():
            f = l.split(",")
            out.append((int(f[1]), int(f[2]), int(f[5])))
    return out


UTAB = table(SEQ / "utable.csv")
CTAB = table(SEQ / "ctable_E5test.csv")

EXPECT = {
    "full": {
        "must": [r"SEQ_END,HOME,done", r"SEQ_END,CENTRE,done", r"RUNIN_START,WARMUP,0,", r"CMD,\d+,CAL,the warm-up ends",
                 r"RUNIN_END,WARMUP,\d+,10\.0000", r"SEQ_END,WARMUP,done,16000", r"# CAL,directly after the warm-up at 10\.000 mm",
                 r"EV,\d+,CAL_DONE,98160", r"RUN_END,1,48\n", r"RUN_END,2,48\n", r"BLOCK_END,0,A,CAL",
                 r"BLOCK_END,1,B,CAL", r"LOGS_DONE,count=1", r"MOTOR_OFF,command"],
        "mustnot": [r"BLOCK_BEGIN,2", r"RUN_BEGIN,3", r"RUNIN_START,CAL", r"MOTOR_OFF,cal_done"],
        "gap": ("SEQ_END,WARMUP,done", "RUN_BEGIN,1,U", 30000),
        "runs": {1: "U", 2: "U"}, "final": "WAIT_TABLE", "homed": 1,
    },
    "chain_abort": {
        "must": [r"IGNORED,CAL \(WARMUP", r"CMD,\d+,CAL,the warm-up ends", r"CMD,\d+,ABORT,accepted",
                 r"SEQ_END,WARMUP,abort,98160", r"# STATUS,state=READY"],
        "mustnot": [r"SEQ_BEGIN,CAL", r"RUN_BEGIN"],
        "runs": {}, "final": "READY", "homed": 1,
    },
    "upload_check": {
        "must": [r"SEQ_END,HOME,done", r"SEQ_END,CENTRE,done", r"RUNIN_START,WARMUP,45", r"SEQ_END,WARMUP,done",
                 r"IGNORED,CHECK \(WARMUP", r"# CAL,runin_min=0", r"EV,\d+,CAL_DONE,98160", r"RUN_END,1,48\n",
                 r"RUN_END,2,48\n", r"BLOCK_END,0,A,CAL", r"BLOCK_END,1,B,CAL", r"REFUSED,CHECK,no active table",
                 r"REFUSED,HOME,cycle 0 is done", r"TABLE_ERR motor_on", r"RUNIN_START,WARMUP,40",
                 r"CMD,\d+,STOP,the warm-up ends", r"MOTOR_OFF,warmup_done", r"TABLE_OK ctable_v2 0x",
                 r"TABLE_ACTIVE,ctable_v2", r"REFUSED,CHECK,runin_min 'x'", r"runin_min=0\n",
                 r"RUN_BEGIN,3,C,ctable_v2", r"RUN_END,3,48\n", r"RUN_END,4,48\n", r"BLOCK_END,2,A,CHECK",
                 r"MOTOR_OFF,check_done", r"REFUSED,START_LONGTERM", r"REFUSED,CAL,state WAIT_TABLE",
                 r"DENSE_END,5,aborted=0", r"LOGS_DONE,count=1"],
        "mustnot": [r"RUNIN_START,CAL", r"RUNIN_START,CHECK", r"MOTOR_OFF,cal_done", r"BLOCK_BEGIN,2,\w,CAL",
                    r"BLOCK_BEGIN,3"],
        "runs": {1: "U", 2: "U", 3: "C", 4: "U"}, "dense": {5: 24000}, "final": "WAIT_TABLE", "homed": 1,
    },
    "abort_cal": {
        "must": [r"RUNIN_START,CAL,30", r"CMD,\d+,ABORT,accepted", r"RUNIN_END,CAL", r"SEQ_END,CAL,abort,98160",
                 r"REFUSED,CHECK,state READY", r"IGNORED,STOP,nothing running", r"REFUSED,CAL,runin_min '1000'",
                 r"REFUSED,CAL,runin_min 'x'", r"CMD,\d+,STOP,the warm-up", r"SEQ_END,WARMUP,done",
                 r"SEQ_END,CENTRE,done", r"MOTOR_OFF,command"],
        "mustnot": [r"RUN_BEGIN", r"EV,\d+,CAL_DONE", r"EV,\d+,WAIT_TABLE,"],
        "runs": {}, "final": "READY", "homed": 1,
    },
    "abort_check": {
        "must": [r"CAL_DONE", r"MOTOR_OFF,command", r"TABLE_ACTIVE,ctable_v2", r"RUN_END,3,\d+,aborted",
                 r"SEQ_END,CHECK,abort,98160", r"MOTOR_OFF,abort"],
        "mustnot": [r"RUN_BEGIN,4", r"check_done", r"RUNIN_START"],
        "runs": {1: "U", 2: "U", 3: "C"}, "partial": {3}, "final": "WAIT_TABLE", "homed": 1,
    },
    "upload_errors": {
        "must": [r"TABLE_ERR motor_on", r"TABLE_ERR crc32 got=0x[0-9A-F]+ want=0x12345678",
                 r"TABLE_ERR correction_above_10um", r"TABLE_ERR not_the_E0_targets", r"TABLE_ERR malformed_line",
                 r"TABLE_ERR step_vs_corr_inconsistent", r"TABLE_ERR expected_TABLE_END_after_55_lines",
                 r"TABLE_ERR bad_begin", r"TABLE_ERR activate nosuch no_such_table", r"REFUSED,CHECK,state READY",
                 r"REFUSED,DENSE,117\.000 mm", r"REFUSED,DENSE,needs", r"TABLE_OK ctable_v2",
                 r"TABLE_ACTIVE,ctable_v2", r"TABLE_FILE,ctable_v2.csv", r"TABLE_ERR timeout after 3 of 56 lines"],
        "mustnot": [r"TABLE_OK bad", r"TABLE_FILE,(?!ctable_v2\.csv)"],
        "runs": {}, "final": "READY", "homed": 1,
    },
    "boot_active": {
        "must": [r"TABLE_INFO,active,ctable_v2,crc32", r"REFUSED,CHECK,state IDLE", r"REFUSED,DENSE,state IDLE",
                 r"SEQ_END,HOME,done", r"REFUSED,DENSE,117", r"DENSE_END,1,aborted=0", r"SEQ_END,DENSE,done"],
        "runs": {}, "dense": {1: 98160}, "final": "READY", "homed": 1,
    },
    "fault_switch": {
        "must": [r"FAULT,\d+,end_switch", r"SEQ_END,fault:end_switch", r"FAULT latched", r"MOTOR_OFF,fault",
                 r"REFUSED,CAL,state FAULT", r"REFUSED,HOME,fault latched", r"REFUSED,WARMUP,state FAULT"],
        "mustnot": [r"EV,\d+,CAL_DONE", r"RUN_END,1,48"],
        "runs": {1: "U"}, "partial": {1}, "final": "FAULT", "homed": 0,
    },
    "reset_wait": {
        "must": [r"CAL_DONE", r"FAULT,\d+,driver_reset", r"SEQ_END,fault:driver_reset", r"REFUSED,CHECK,state FAULT",
                 r"REFUSED,HOME,fault latched"],
        "runs": {1: "U", 2: "U"}, "final": "FAULT", "homed": 0,
    },
}


def mscnt(step: int) -> int:                         # the stub driver
    return (8 + 16 * step) % 1024


def check(name: str, text: str) -> list[str]:
    e = EXPECT[name]
    err = []
    text = re.sub(r"^# DUMP_BEGIN,.*?^# DUMP_END,.*?$", "", text, flags=re.M | re.S)   # the dumped copy
    fc = re.search(r"FLASHCHECK,identical=(\d),dump_prefix=(\d),.*writes_moving=(\d+)", text)
    if not fc or fc.group(1) != "1" or fc.group(2) != "1" or fc.group(3) != "0":
        err.append(f"flash log: {fc.group(0) if fc else 'no FLASHCHECK'}")
    end = re.search(r"SIM,\d+,end,scenario=\w+,pulses_while_disabled=(\d+),state=(\w+),homed=(\d)", text)
    if not end or end.group(1) != "0":
        err.append("pulses with the motor off")
    if end and end.group(2) != e["final"]:
        err.append(f"final state {end.group(2)}, expected {e['final']}")
    if end and int(end.group(3)) != e["homed"]:
        err.append(f"homed={end.group(3)}")
    m = re.search(r"script_steps_done=(\d+)/(\d+)", text)
    if not m or m.group(1) != m.group(2):
        err.append(f"script incomplete: {m.group(0) if m else '?'}")
    for p in e["must"]:
        if not re.search(p, text):
            err.append(f"missing: {p}")
    for p in e.get("mustnot", []):
        if re.search(p, text):
            err.append(f"present: {p}")
    if "gap" in e:
        a, b, lim = e["gap"]
        ta = re.search(rf"^EV,(\d+),{a}", text, re.M)
        tb = re.search(rf"^EV,(\d+),{b}", text, re.M)
        if not ta or not tb or not 0 <= int(tb.group(1)) - int(ta.group(1)) <= lim:
            err.append(f"{a} -> {b} not within {lim} ms")
    for w in re.findall(r"^WARN,.*$", text, re.M):
        err.append(f"warning: {w}")
    # a command glued to the one that started a sequence
    for g in re.findall(r"^# (?:IGNORED|UNKNOWN),([A-Z_]+)", text, re.M):
        if g not in ("STATUS", "CHECK", "TABLE", "PLAN", "STOP", "ABORT", "WARMUP", "HOME", "CAL"):
            err.append(f"command garbled: {g}")
    # ISO runs: order, targets, dwell, step count, MSCNT
    stops: dict[int, list[list[str]]] = {}
    for l in re.findall(r"^STOP,.*$", text, re.M):
        f = l.split(",")
        stops.setdefault(int(f[3]), []).append(f)
    for run, mode in e["runs"].items():
        got = stops.get(run, [])
        want = UTAB if mode == "U" else CTAB
        if run not in e.get("partial", set()) and len(got) != 48:
            err.append(f"run {run}: {len(got)} stops")
        for f, (tid, d, sc) in zip(got, want):
            if f[4] != mode or int(f[6]) != tid or f[5] != ("up" if d > 0 else "down") or int(f[7]) != sc:
                err.append(f"run {run}: stop {f} != {tid},{d},{sc}"); break
    for run, centre in e.get("dense", {}).items():
        got = stops.get(run, [])
        first = centre - 50 * 192
        first -= first % 64
        want = [("up", i + 1, first + 192 * i) for i in range(101)] + \
               [("down", i + 1, first + 192 * i) for i in reversed(range(101))]
        if [(f[5], int(f[6]), int(f[7])) for f in got] != want or any(f[4] != "D" for f in got):
            err.append(f"dense run {run}: {len(got)} stops, not the E1 design around {centre}")
    allstops = [f for v in stops.values() for f in v]
    for f in allstops:
        if f[7] != f[8]:
            err.append(f"step_count {f[8]} != step_cmd {f[7]}"); break
        if int(f[9]) != mscnt(int(f[8])):
            err.append(f"MSCNT {f[9]} at {f[8]}"); break
        if not SETTLE_RECORD_MS <= int(f[11]) - int(f[10]) <= SETTLE_RECORD_MS + 40:
            err.append(f"dwell {int(f[11]) - int(f[10])} ms"); break
    for l in re.findall(r"^BSTOP,.*$", text, re.M):
        f = l.split(",")
        if round(float(f[6]) * 1600) != int(f[8]) or int(f[9]) != mscnt(int(f[8])) or \
           not BLOCK_DWELL_MS <= int(f[11]) - int(f[10]) <= BLOCK_DWELL_MS + 40:
            err.append(f"block stop {l}"); break
    # the upload does not move anything
    pos = re.findall(r"# POSITION,(before|after)_upload,step_count=(-?\d+),MSCNT=(\d+)", text)
    for i in range(0, len(pos) - 1):
        if pos[i][0] == "before" and pos[i + 1][0] == "after" and pos[i][1:] != pos[i + 1][1:]:
            err.append(f"position changed across the upload: {pos[i]} {pos[i + 1]}")
    return err


def summary(name: str, text: str) -> str:
    ev = {m.group(2): int(m.group(1)) for m in re.finditer(r"^EV,(\d+),(SEQ_BEGIN,\w+|SEQ_END,\w+)", text, re.M)}
    parts = []
    for s in ("WARMUP", "CAL", "CHECK", "DENSE"):
        if f"SEQ_BEGIN,{s}" in ev and f"SEQ_END,{s}" in ev:
            parts.append(f"{s} {(ev[f'SEQ_END,{s}'] - ev[f'SEQ_BEGIN,{s}']) / 60000:.1f} min")
    n = len(re.findall(r"^STOP,", text, re.M)), len(re.findall(r"^BSTOP,", text, re.M))
    return f"{n[0]} stops, {n[1]} block stops" + (", " + ", ".join(parts) if parts else "")


if __name__ == "__main__":
    out = Path(sys.argv[1] if len(sys.argv) > 1 else HERE / "out")
    bad = 0
    for name in EXPECT:
        p = out / f"{name}.log"
        if not p.exists():
            print(f"{name:14s} MISSING"); bad += 1; continue
        text = p.read_text()
        errs = check(name, text)
        bad += bool(errs)
        print(f"{name:14s} {'PASS' if not errs else 'FAIL'}  {summary(name, text)}")
        for x in errs[:12]:
            print(f"    {x}")
    print("all scenarios pass" if not bad else f"{bad} scenario(s) failed")
    sys.exit(1 if bad else 0)
