#!/usr/bin/env python3
"""Build the MS1 command table and the firmware header it is flashed as.

    python ms1_make_table.py

writes

    sequence/ms1_command_table.csv   one row per segment, in execution order
    sequence/ms1_reads.csv           every read window the analysis uses
    sequence/ms1_summary.json        counts, durations, hashes, checks
    firmware/ms1/ms1_config.h        generated; do not edit

ONE INTERNAL UNIT: 1/256 counts (1 mm = 25600), whatever MRES is in force.
A segment is legal at MRES 1/m only if its travel divides by 256/m counts.

THE FRAME IS PHASE-LOCKED. After homing and centring the firmware shifts the
coordinate by at most 512 counts (20 um) so that MSCNT = mscnt_at_p2 (8) at
P2. MSCNT is then (8 + sigma * (u - P2)) mod 1024 everywhere, sigma = +-1 the
DIR-to-MSCNT sense the firmware measures. The TMC2209 holds MSCNT at
step/2 + k*step at a coarse MRES, so a switch to 1/m leaves MSCNT alone only
where MSCNT is already on that grid: 8 mod 16 for 1/16 (u - P2 = 16k) and
2 mod 4 for 1/64 (u - P2 = 2 + 4k). Both hold for either sigma, and the
builder asserts it for every switch. Returning to 1/256 is then free too.

WINDOWS ARE OFFSETS FROM THE LAST STEP EDGE. A STEP segment emits one pulse
and ends end_offset_ms after it; a DWELL ends end_offset_ms after the last
edge, whatever the UART did in between. WAIT is timed from its own start (the
10 s after a current write), HOLD waits for the operator.
"""
from __future__ import annotations

import csv
import hashlib
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

HERE = Path(__file__).resolve().parent
CONFIG = HERE / "ms1_config.json"
SEQ = HERE / "sequence"
FIRMWARE = HERE / "firmware" / "ms1"

MOVE, STEP, DWELL, SETMRES, SETCUR, WAIT, HOLD = range(7)
TYPE_NAMES = ["move", "step", "dwell", "setmres", "setcur", "wait", "hold"]
SIDE_NAMES = ["none", "up", "down"]
MRES_CODE = {256: 0, 128: 1, 64: 2, 32: 3, 16: 4}


def counts_per_step(mres: int) -> int:
    return 256 // mres


def cs_to_ma(cs: int, r_sense: float = 0.10) -> float:
    return (cs + 1) / 32.0 * 0.180 / (r_sense + 0.02) / math.sqrt(2.0) * 1000.0


@dataclass
class Seg:
    row: int
    part: int
    block: str
    pos: str
    visit: int
    kind: int
    mres: int
    side: int
    arg: int
    u_target: int
    rate_mcps: int
    end_offset_ms: int
    steps: int
    t0_ms: float
    t1_ms: float
    tag: str


@dataclass
class Session:
    c: dict
    drop: set
    segs: list = field(default_factory=list)
    reads: list = field(default_factory=list)
    t: float = 0.0              # active ms (HOLD excluded)
    t_edge: float = 0.0         # time of the last step edge
    u: int = 0
    mres: int = 256
    cs: int = 11
    part: int = 1
    block: str = "setup"
    pos: str = "-"
    visit: int = 0

    # -- units -----------------------------------------------------------
    def u_of_mm(self, mm: float) -> int:
        counts = mm * self.c["ustep_per_mm"]
        out = int(round(counts))
        assert abs(counts - out) < 1e-6, f"{mm} mm is not a whole count"
        return out

    def p_u(self, name: str) -> int:
        return self.u_of_mm(self.c["p_mm"][name]) + 16 * self.c["p_offset_sixteenths"][name]

    @property
    def sat(self) -> int:
        return self.u_of_mm(self.c["sat_um"] / 1000.0)

    def move_time_ms(self, du: int, mm_s: float) -> float:
        d = abs(du)
        if d == 0:
            return 0.0
        a = self.c["accel_mm_s2"] * self.c["ustep_per_mm"]
        v = mm_s * self.c["ustep_per_mm"]
        if d <= v * v / a:
            return 2000.0 * math.sqrt(d / a)
        return 1000.0 * (d / v + v / a)

    # -- segment emitters --------------------------------------------------
    def _add(self, kind, target, *, rate_mm_s=0.0, end_offset_ms=0, side=0,
             arg=0, steps=0, tag="", dur=0.0) -> Seg:
        seg = Seg(len(self.segs), self.part, self.block, self.pos, self.visit,
                  kind, self.mres, side, arg, target,
                  int(round(rate_mm_s * self.c["ustep_per_mm"] * 1000)),
                  int(end_offset_ms), steps, self.t, self.t + dur, tag)
        self.segs.append(seg)
        self.t += dur
        self.u = target
        return seg

    def move(self, target: int, tag: str, mm_s: float | None = None,
             side: int = 0) -> Seg | None:
        if target == self.u:
            return None
        mm_s = self.c["transit_mm_s"] if mm_s is None else mm_s
        step = counts_per_step(self.mres)
        delta = target - self.u
        assert delta % step == 0, (
            f"row {len(self.segs)}: {delta} counts is not a whole number of "
            f"1/{self.mres} steps")
        oh = self.c["seg_overhead_ms"]
        mt = self.move_time_ms(delta, mm_s)
        self.t_edge = self.t + oh / 2 + mt
        return self._add(MOVE, target, rate_mm_s=mm_s, side=side,
                         steps=abs(delta) // step, tag=tag, dur=mt + oh)

    def step(self, direction: int, dwell_ms: int, tag: str, reads=(), meta=None) -> Seg:
        """One pulse at the MRES in force, then rest until dwell_ms after it."""
        oh = self.c["seg_overhead_ms"]
        target = self.u + direction * counts_per_step(self.mres)
        self.t_edge = self.t + oh / 2
        seg = self._add(STEP, target, end_offset_ms=dwell_ms,
                        side=1 if direction > 0 else 2, steps=1, tag=tag,
                        dur=dwell_ms + oh)
        for lo, hi in reads:
            self._read(seg, lo, hi, "last_edge", meta)
        return seg

    def dwell(self, offset_ms: int, tag: str, reads=(), meta=None) -> Seg:
        oh = self.c["seg_overhead_ms"]
        end = max(self.t, self.t_edge + offset_ms)
        seg = self._add(DWELL, self.u, end_offset_ms=offset_ms, tag=tag,
                        dur=end - self.t + oh / 2)
        for lo, hi in reads:
            self._read(seg, lo, hi, "last_edge", meta)
        return seg

    def wait(self, ms: int, tag: str, reads=(), meta=None) -> Seg:
        seg = self._add(WAIT, self.u, end_offset_ms=ms, tag=tag,
                        dur=ms + self.c["seg_overhead_ms"])
        for lo, hi in reads:
            self._read(seg, lo, hi, "segment_start", meta)
        return seg

    def set_mres(self, mres: int, tag: str, force: bool = False) -> None:
        if mres == self.mres and not force:
            return
        s = counts_per_step(mres)
        rel = self.u - self.p_u("P2")
        for sigma in (1, -1):
            mscnt = (self.c["mscnt_at_p2"] + sigma * rel) % 1024
            assert s == 1 or mscnt % s == s // 2, (
                f"row {len(self.segs)}: switch to 1/{mres} at u-P2 = {rel} puts "
                f"MSCNT {mscnt} off the 1/{mres} grid (sigma {sigma})")
        self.mres = mres
        self._add(SETMRES, self.u, tag=tag, dur=self.c["setmres_ms"])

    def set_cur(self, cs: int, tag: str) -> None:
        assert cs <= self.c["driver"]["cs_max"], f"CS {cs} above the motor rating"
        self.cs = cs
        self._add(SETCUR, self.u, arg=cs, tag=tag, dur=self.c["setcur_ms"])

    def hold(self, tag: str) -> None:
        self._add(HOLD, self.u, arg=self.part, tag=tag, dur=0.0)

    def approach(self, base: int, from_dir: int, tag: str) -> None:
        """Arrive at base with the last 25 um travelled in from_dir (+1 up)."""
        start = base - from_dir * self.sat
        self.move(start, tag + " position")
        self.move(base, tag + " saturating 25 um", side=1 if from_dir > 0 else 2)

    def _read(self, seg: Seg, lo: int, hi: int, ref: str, meta) -> None:
        m = dict(meta or {})
        self.reads.append({
            "read": len(self.reads), "row": seg.row, "part": seg.part,
            "block": seg.block, "pos": seg.pos, "visit": seg.visit,
            "kind": m.pop("kind", ""), "dir": m.pop("dir", 0),
            "phase": m.pop("phase", ""), "n": m.pop("n", 0),
            "stroke_steps": m.pop("stroke", 0), "mres": self.mres, "cs": self.cs,
            "u": self.u, "u_rel_p": self.u - self.p_u(seg.pos) if seg.pos in self.c["p_mm"] else "",
            "mm": round(self.u / self.c["ustep_per_mm"], 6),
            "window_from_ms": lo, "window_to_ms": hi, "window_ref": ref,
            "t_plan_ms": round(seg.t0_ms, 1), "tag": seg.tag})


# -- blocks ---------------------------------------------------------------
def sync(s: Session, n: int) -> None:
    s.block, s.pos, s.visit = f"S{n}", "P2", 0
    s.set_mres(256, f"S{n} to 1/256")
    d = s.u_of_mm(s.c["sync_mm"])
    here = s.u
    s.move(here + d, f"S{n} sync out")
    s.dwell(s.c["sync_dwell_ms"], f"S{n} sync hold")
    s.move(here, f"S{n} sync back")
    s.dwell(s.c["sync_dwell_ms"], f"S{n} sync hold")


def reference(s: Session, name: str) -> None:
    c = s.c
    s.block, s.pos, s.visit = name, "R", 0
    over = s.u_of_mm(c["reference_overrun_mm"])
    off = c["reference_settle_ms"] + c["reference_read_ms"] + c["reference_guard_ms"]
    win = (c["reference_settle_ms"], c["reference_settle_ms"] + c["reference_read_ms"])
    for mm in sorted(c["reference_mm"], key=lambda r: abs(s.u_of_mm(r) - s.u)):
        target = s.u_of_mm(mm)
        for side in (1, 2):
            launch = target - over if side == 1 else target + over
            s.set_mres(256, f"{name} to 1/256")
            s.move(launch, f"{name} {mm:g} mm launch")
            s.set_mres(c["reference_mres"], f"{name} to 1/{c['reference_mres']}")
            s.move(target, f"{name} {mm:g} mm approach", mm_s=c["reference_speed_mm_s"],
                   side=side)
            s.dwell(off, f"{name} {mm:g} mm from {'below' if side == 1 else 'above'}",
                    reads=[win],
                    meta={"kind": "reference", "dir": 1 if side == 1 else -1})
    s.set_mres(256, f"{name} to 1/256")


def creep(s: Session) -> None:
    c = s.c
    s.block, s.pos, s.visit = "D", "P2", 0
    s.set_mres(256, "D to 1/256")
    p2 = s.p_u("P2")
    sat_read = [(c["sat_dwell_ms"] - 500, c["sat_dwell_ms"])]
    s.approach(p2, -1, "D pre-move")
    s.dwell(c["sat_dwell_ms"], "D base", reads=sat_read,
            meta={"kind": "base", "dir": -1, "phase": "before_reversal"})
    for k in range(c["d_steps"]):
        s.step(1, c["d_dwell_ms"], f"D reversal step {k + 1}", reads=c["d_reads_ms"],
               meta={"kind": "single", "dir": 1, "phase": "after_reversal", "n": k + 1})
    s.move(s.u + s.sat, "D saturating +25 um", side=1)
    s.dwell(c["sat_dwell_ms"], "D base", reads=sat_read,
            meta={"kind": "base", "dir": 1, "phase": "before_one_way"})
    for k in range(c["d_steps"]):
        s.step(1, c["d_dwell_ms"], f"D one-way step {k + 1}", reads=c["d_reads_ms"],
               meta={"kind": "single", "dir": 1, "phase": "one_way", "n": k + 1})


def ladder(s: Session) -> None:
    c = s.c
    s.block, s.pos = "L", "P2"
    s.set_mres(256, "L to 1/256")
    base = s.p_u("P2")
    sat_read = [(c["sat_dwell_ms"] - 500, c["sat_dwell_ms"])]
    settle = c["stroke_settle_ms"]
    win = [(settle, settle + c["stroke_read_ms"])]
    halves = [h for h in c["l_halves"]
              if not (h == "continuation" and "L_continuation" in s.drop)]
    for visit, half in enumerate(halves, start=1):
        s.visit = visit
        for d in (1, -1):
            for n in c["l_strokes_steps"]:
                from_dir = -d if half == "reversal" else d
                label = f"L {half} {'+' if d > 0 else '-'}{n}"
                s.approach(base, from_dir, label)
                s.dwell(c["sat_dwell_ms"], label + " base", reads=sat_read,
                        meta={"kind": "base", "dir": from_dir, "phase": half, "stroke": n})
                s.move(base + d * n, label + " stroke", side=1 if d > 0 else 2)
                s.dwell(settle + c["stroke_read_ms"] + c["stroke_guard_ms"], label + " read",
                        reads=win, meta={"kind": "stroke", "dir": d, "phase": half,
                                         "stroke": n})


def staircase(s: Session, kind: str, pname: str) -> None:
    """A (1/256), B (1/64), C (1/16) at one position."""
    c = s.c
    s.block, s.pos, s.visit = f"{kind}_{pname}", pname, 0
    p = s.p_u(pname)
    sat_read = [(c["sat_dwell_ms"] - 500, c["sat_dwell_ms"])]
    dw = c["single_step_dwell_ms"]
    rd = [tuple(c["single_step_read_ms"])]

    def stair(d, count, phase, label):
        for k in range(count):
            s.step(d, dw, f"{label} {phase} {k + 1}", reads=rd,
                   meta={"kind": "single", "dir": d, "phase": phase, "n": k + 1})

    if kind in ("A", "B"):
        mres = c["a_mres"] if kind == "A" else c["b_mres"]
        n_rev = c["a_after_reversal"] if kind == "A" else c["b_after_reversal"]
        n_one = c["a_one_way"] if kind == "A" else c["b_one_way"]
        start = p if kind == "A" else p + c["b_start_offset_u"]
        for d in (1, -1):
            sign = "+" if d > 0 else "-"
            label = f"{kind}@{pname} {sign}"
            s.set_mres(256, f"{label} to 1/256")
            s.approach(start, -d, label + " pre-move")
            s.set_mres(mres, f"{label} to 1/{mres}")
            s.dwell(c["sat_dwell_ms"], label + " base", reads=sat_read,
                    meta={"kind": "base", "dir": -d, "phase": "before_reversal"})
            stair(d, n_rev, "after_reversal", label)
            s.set_mres(256, f"{label} to 1/256")
            s.move(s.u + d * s.sat, label + " saturating 25 um", side=1 if d > 0 else 2)
            s.set_mres(mres, f"{label} to 1/{mres}")
            s.dwell(c["sat_dwell_ms"], label + " base", reads=sat_read,
                    meta={"kind": "base", "dir": d, "phase": "before_one_way"})
            stair(d, n_one, "one_way", label)
        s.set_mres(256, f"{kind}@{pname} to 1/256")
    else:  # C
        mres = c["c_mres"]
        label = f"C@{pname}"
        s.set_mres(256, f"{label} to 1/256")
        s.approach(p, 1, label + " pre-move")
        s.set_mres(mres, f"{label} to 1/{mres}")
        s.dwell(c["sat_dwell_ms"], label + " base", reads=sat_read,
                meta={"kind": "base", "dir": 1, "phase": "before_one_way"})
        stair(1, c["c_steps"], "one_way", label + " +")
        stair(-1, c["c_steps"], "after_reversal", label + " -")
        s.set_mres(256, f"{label} to 1/256")


def current_swap(s: Session) -> None:
    c = s.c
    s.block, s.pos = "E", "P2"
    s.set_mres(256, "E to 1/256")
    lo = s.p_u("P2")
    hi = lo + s.sat
    sat_read = [(c["sat_dwell_ms"] - 500, c["sat_dwell_ms"])]
    s.visit = 0
    s.approach(lo, -1, "E start")
    s.dwell(c["sat_dwell_ms"], "E base", reads=sat_read,
            meta={"kind": "base", "dir": -1, "phase": "start"})
    for visit, cs in enumerate(c["e_cs_order"], start=1):
        s.visit = visit
        s.set_cur(cs, f"E visit {visit} CS {cs} ({cs_to_ma(cs):.0f} mA)")
        w = c["e_wait_ms"]
        s.wait(w, f"E visit {visit} wait", reads=[(w - 500, w)],
               meta={"kind": "current_step", "dir": -1, "phase": f"cs{cs}"})
        for cyc in range(1, c["e_cycles"] + 1):
            s.move(hi, f"E{visit} CS{cs} up c{cyc}", side=1)
            s.dwell(c["sat_dwell_ms"], f"E{visit} CS{cs} top c{cyc}", reads=sat_read,
                    meta={"kind": "reversal", "dir": 1, "phase": f"cs{cs}", "n": cyc})
            s.move(lo, f"E{visit} CS{cs} down c{cyc}", side=2)
            s.dwell(c["sat_dwell_ms"], f"E{visit} CS{cs} bottom c{cyc}", reads=sat_read,
                    meta={"kind": "reversal", "dir": -1, "phase": f"cs{cs}", "n": cyc})
    s.visit = len(c["e_cs_order"]) + 1
    s.set_cur(c["e_restore_cs"], f"E restore CS {c['e_restore_cs']}")
    s.wait(c["e_restore_wait_ms"], "E restore wait")


def build(c: dict, drop: set) -> Session:
    s = Session(c, set(drop))
    s.u = s.p_u(c["park"])
    s.cs = c["driver"]["cs_run"]
    s.mres = 256
    s.block, s.pos = "S1", "P2"
    s.set_mres(256, "session start at 1/256 (logs the phase)", force=True)
    sync(s, 1)
    reference(s, "R1")
    creep(s)
    ladder(s)
    for kind in ("A", "B", "C"):
        if f"{kind}@P2" not in s.drop:
            staircase(s, kind, "P2")
    if c["split"]:
        s.block, s.pos, s.visit = "HOLD", "P2", 0
        s.move(s.p_u("P2"), "HOLD to P2")
        s.hold("HOLD: change TwinCAT capture, press n")
        s.part = 2
        sync(s, 2)
    for kind in ("A", "B", "C"):
        if f"{kind}@P1" not in s.drop:
            staircase(s, kind, "P1")
    reference(s, "R2")
    for kind in ("A", "B", "C"):
        if f"{kind}@P3" not in s.drop:
            staircase(s, kind, "P3")
    current_swap(s)
    reference(s, "R3")
    return s


def build_within_budget(c: dict):
    drop = list(c.get("drop", []))
    order = [d for d in c["drop_order"] if d not in drop]
    while True:
        s = build(c, set(drop))
        if s.t / 60000.0 <= c["session_limit_min"] or not order:
            return s, drop
        drop.append(order.pop(0))


# -- checks ---------------------------------------------------------------
def checks(s: Session) -> dict:
    c = s.c
    p2 = s.p_u("P2")
    divisible, here, mres = True, s.p_u(c["park"]), 256
    single_ok, snap_ok, r_fullstep = True, True, True
    for seg in s.segs:
        if seg.kind == SETMRES:
            mres = seg.mres
            st = counts_per_step(mres)
            rel = seg.u_target - p2
            for sigma in (1, -1):
                m = (c["mscnt_at_p2"] + sigma * rel) % 1024
                if st > 1 and m % st != st // 2:
                    snap_ok = False
            if seg.block.startswith("R") and mres == c["reference_mres"] and rel % 256:
                r_fullstep = False
        if seg.kind in (MOVE, STEP):
            if (seg.u_target - here) % counts_per_step(seg.mres) or seg.mres != mres:
                divisible = False
            if seg.kind == STEP and abs(seg.u_target - here) != counts_per_step(seg.mres):
                single_ok = False
            here = seg.u_target
    sides_ok, prev = True, s.p_u(c["park"])
    for seg in s.segs:
        if seg.kind in (MOVE, STEP):
            if seg.side and (seg.side == 1) != (seg.u_target > prev):
                sides_ok = False
            prev = seg.u_target
    # every 25 um saturating move is followed by the 6.8 s dwell, possibly after a switch
    sat_ok = True
    for i, seg in enumerate(s.segs):
        if seg.kind == MOVE and "saturating" in seg.tag:
            j = i + 1
            while j < len(s.segs) and s.segs[j].kind == SETMRES:
                j += 1
            nxt = s.segs[j] if j < len(s.segs) else None
            if (seg.steps * counts_per_step(seg.mres) != s.sat or nxt is None
                    or nxt.kind != DWELL or nxt.end_offset_ms < c["sat_dwell_ms"]):
                sat_ok = False
    rates = [seg.rate_mcps / 1e3 / counts_per_step(seg.mres) for seg in s.segs if seg.rate_mcps]
    turning = [seg.u_target for seg in s.segs if seg.kind in (MOVE, STEP)]
    cur = [seg.arg for seg in s.segs if seg.kind == SETCUR]
    parts = part_minutes(s)
    lo, hi = c["constrained_span_mm"]
    tp = [s.p_u(p) / c["ustep_per_mm"] for p in c["p_mm"]]
    return {
        "all_travel_divisible_at_mres_in_force": divisible,
        "single_steps_are_one_driver_step": single_ok,
        "every_mres_switch_on_the_target_grid_for_both_dir_senses": snap_ok,
        "reference_switches_on_full_steps": r_fullstep,
        "approach_sides_match_direction": sides_ok,
        "saturating_moves_25um_then_6800ms_dwell": sat_ok,
        "inside_soft_limits": all(
            s.u_of_mm(c["soft_min_mm"]) <= u <= s.u_of_mm(c["soft_max_mm"]) for u in turning),
        "test_positions_inside_constrained_span": all(lo <= x <= hi for x in tp),
        "max_step_rate_within_bench": max(rates) <= c["max_step_rate_hz"] + 1,
        "currents_at_or_below_cs_max": all(x <= c["driver"]["cs_max"] for x in cur),
        "current_order_as_specified": cur[:-1] == c["e_cs_order"],
        "session_ends_at_run_current": cur[-1] == c["driver"]["cs_run"],
        "p2_on_the_electrical_grid": (s.p_u("P2") % c["motor_cycle_u"]) == 0,
        "single_step_dwell_covers_read": c["single_step_read_ms"][1] <= c["single_step_dwell_ms"],
        "each_part_inside_capture": all(v <= c["part_limit_min"] for v in parts.values()),
        "session_inside_limit": s.t / 60000.0 <= c["session_limit_min"],
        "segment_count_under_2000": len(s.segs) < 2000,
    }


def part_minutes(s: Session) -> dict:
    out: dict = {}
    for seg in s.segs:
        out[seg.part] = out.get(seg.part, 0.0) + (seg.t1_ms - seg.t0_ms) / 60000.0
    return out


# -- outputs ---------------------------------------------------------------
TABLE_COLS = ["row", "part", "block", "pos", "visit", "type", "mres", "side", "arg",
              "u_target", "steps", "rate_mcps", "end_offset_ms", "t0_ms", "t1_ms", "tag"]


def write_table(path: Path, s: Session) -> str:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh, lineterminator="\n")
        w.writerow(TABLE_COLS)
        for q in s.segs:
            w.writerow([q.row, q.part, q.block, q.pos, q.visit, TYPE_NAMES[q.kind], q.mres,
                        SIDE_NAMES[q.side], q.arg, q.u_target, q.steps, q.rate_mcps,
                        q.end_offset_ms, f"{q.t0_ms:.1f}", f"{q.t1_ms:.1f}", q.tag])
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_reads(path: Path, s: Session) -> None:
    with path.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(s.reads[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(s.reads)


def write_header(path: Path, c: dict, s: Session, cfg_hash: str, table_hash: str,
                 drop: list) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    blocks = list(dict.fromkeys(q.block for q in s.segs))
    index = {b: i for i, b in enumerate(blocks)}
    dv = c["driver"]
    parts = part_minutes(s)
    plan = round(s.t)
    out = [
        "/* GENERATED by ms1_make_table.py. Do not edit by hand. */",
        "#pragma once",
        "#include <stdint.h>",
        "",
        f'constexpr char CFG_HASH[] = "{cfg_hash}";',
        f'constexpr char CFG_TABLE_HASH[] = "{table_hash}";',
        f'constexpr char CFG_EXPERIMENT[] = "{c["experiment"]}";',
        f'constexpr char CFG_DROPPED[] = "{"+".join(drop) if drop else "none"}";',
        f"constexpr double CFG_LEAD_MM = {c['lead_mm']:.6f};",
        f"constexpr uint16_t CFG_STEPS_PER_REV = {c['steps_per_rev']};",
        f"constexpr uint8_t CFG_CS_RUN = {dv['cs_run']};",
        f"constexpr uint8_t CFG_CS_MAX = {dv['cs_max']};",
        f"constexpr uint8_t CFG_IHOLDDELAY = {dv['iholddelay']};",
        f"constexpr uint8_t CFG_TPOWERDOWN = {dv['tpowerdown']};",
        f"constexpr uint32_t CFG_TPWMTHRS = {dv['tpwmthrs']}UL;",
        f"constexpr uint32_t CFG_TCOOLTHRS = {dv['tcoolthrs']}UL;",
        f"constexpr uint16_t CFG_COOLCONF = {dv['coolconf']};",
        f"constexpr uint32_t CFG_GCONF = {dv['gconf']}UL;",
        f"constexpr uint32_t CFG_CHOPCONF_256 = {dv['chopconf_1_256']}UL;",
        f"constexpr uint8_t CFG_IOIN_VERSION = {dv['ioin_version']};",
        f"constexpr uint16_t CFG_R_SENSE_MOHM = {round(dv['r_sense_ohm'] * 1000)};",
        f"constexpr double CFG_V_MM_S = {c['transit_mm_s']:.6f};",
        f"constexpr double CFG_A_MM_S2 = {c['accel_mm_s2']:.6f};",
        f"constexpr int32_t CFG_PARK_U = {s.p_u(c['park'])};",
        f"constexpr int32_t CFG_P1_U = {s.p_u('P1')};",
        f"constexpr int32_t CFG_P2_U = {s.p_u('P2')};",
        f"constexpr int32_t CFG_P3_U = {s.p_u('P3')};",
        f"constexpr uint16_t CFG_MSCNT_P2 = {c['mscnt_at_p2']};",
        f"constexpr int32_t CFG_SOFT_MIN_U = {s.u_of_mm(c['soft_min_mm'])};",
        f"constexpr int32_t CFG_SOFT_MAX_U = {s.u_of_mm(c['soft_max_mm'])};",
        f"constexpr uint32_t CFG_PLAN_DURATION_MS = {plan}UL;",
        f"constexpr uint32_t CFG_PLAN_PART1_MS = {round(parts.get(1, 0) * 60000)}UL;",
        f"constexpr uint32_t CFG_PLAN_PART2_MS = {round(parts.get(2, 0) * 60000)}UL;",
        f"constexpr uint32_t CFG_WATCHDOG_MS = {math.ceil(plan * (1 + c['watchdog_margin']))}UL;",
        f"constexpr uint32_t CFG_RMT_MAX_PERIOD_US = {c['rmt_max_period_us']}UL;",
        "constexpr uint32_t CFG_RMT_HZ = 1000000UL;",
        "constexpr uint16_t CFG_RMT_CHUNK = 128;",
        "constexpr uint8_t CFG_RMT_RING = 6;",
        f"constexpr uint32_t CFG_WARMUP_MIN = {c['warmup_min_required']}UL;",
        f"constexpr uint32_t CFG_DRY_HOLD_MS = {c['dry_hold_ms']}UL;",
        "",
        "enum MsSegType : uint8_t { MS_MOVE = 0, MS_STEP = 1, MS_DWELL = 2, MS_SETMRES = 3,",
        "                           MS_SETCUR = 4, MS_WAIT = 5, MS_HOLD = 6 };",
        "",
        "/* u_target in 1/256 counts at every MRES; rate_mcps in milli-counts/s.",
        "   MOVE: trapezoid to u_target.  STEP: one pulse to u_target (exactly one",
        "   driver step), then rest until end_offset_ms after that pulse.  DWELL:",
        "   rest until end_offset_ms after the last step edge.  SETMRES: write",
        "   CHOPCONF.MRES = mres_code, MSCNT must not move.  SETCUR: IHOLD_IRUN =",
        "   arg (IHOLD = IRUN = CS), read back as IFCNT + 1 and CS_ACTUAL.  WAIT:",
        "   end_offset_ms from the segment start.  HOLD: operator presses n.",
        "   side 0 none, 1 moving up, 2 moving down. */",
        "struct MsSeg {",
        "  uint8_t type;",
        "  uint8_t block;",
        "  uint8_t mres_code;",
        "  uint8_t side;",
        "  uint8_t part;",
        "  uint8_t arg;",
        "  uint16_t row;",
        "  int32_t u_target;",
        "  uint32_t rate_mcps;",
        "  uint32_t end_offset_ms;",
        "};",
        "",
        f"constexpr uint16_t CFG_SEG_COUNT = {len(s.segs)};",
        f"constexpr uint16_t CFG_READ_COUNT = {len(s.reads)};",
        "constexpr const char *CFG_BLOCK_NAMES[] = {" + ", ".join(f'"{b}"' for b in blocks) + "};",
        'constexpr const char *CFG_SIDE_NAMES[] = {"none", "up", "down"};',
        "",
        "constexpr MsSeg CFG_SEGS[CFG_SEG_COUNT] = {",
    ]
    for q in s.segs:
        out.append(f"  {{{q.kind}, {index[q.block]}, {MRES_CODE[q.mres]}, {q.side}, {q.part}, "
                   f"{q.arg}, {q.row}, {q.u_target}, {q.rate_mcps}UL, {q.end_offset_ms}UL}},")
    out += ["};", ""]
    path.write_text("\n".join(out), encoding="utf-8", newline="\n")


def main() -> int:
    c = json.loads(CONFIG.read_text(encoding="utf-8"))
    cfg_hash = hashlib.sha256(CONFIG.read_bytes()).hexdigest()
    s, drop = build_within_budget(c)
    ok = checks(s)

    SEQ.mkdir(exist_ok=True)
    table_hash = write_table(SEQ / "ms1_command_table.csv", s)
    write_reads(SEQ / "ms1_reads.csv", s)
    write_header(FIRMWARE / "ms1_config.h", c, s, cfg_hash, table_hash, drop)

    by_block: dict = {}
    for q in s.segs:
        by_block[q.block] = by_block.get(q.block, 0.0) + (q.t1_ms - q.t0_ms) / 60000.0
    reads_by_block: dict = {}
    for r in s.reads:
        reads_by_block[r["block"]] = reads_by_block.get(r["block"], 0) + 1
    rates = [q.rate_mcps / 1e3 / counts_per_step(q.mres) for q in s.segs if q.rate_mcps]
    p2 = s.p_u("P2")
    phases = {p: {"u": s.p_u(p), "u_minus_p2_mod_1024": (s.p_u(p) - p2) % 1024,
                  "mscnt_sigma_plus": (c["mscnt_at_p2"] + s.p_u(p) - p2) % 1024,
                  "mscnt_sigma_minus": (c["mscnt_at_p2"] - (s.p_u(p) - p2)) % 1024,
                  "phase_cycles_sigma_plus": ((c["mscnt_at_p2"] + s.p_u(p) - p2) % 1024) / 1024}
              for p in ("P1", "P2", "P3")}
    plan = round(s.t)
    summary = {
        "experiment": c["experiment"],
        "segments": len(s.segs),
        "reads": len(s.reads),
        "single_steps": sum(1 for q in s.segs if q.kind == STEP),
        "mres_switches": sum(1 for q in s.segs if q.kind == SETMRES),
        "current_writes": sum(1 for q in s.segs if q.kind == SETCUR),
        "duration_min": s.t / 60000.0,
        "parts_min": part_minutes(s),
        "watchdog_min": math.ceil(plan * (1 + c["watchdog_margin"])) / 60000.0,
        "dropped": drop,
        "blocks_min": by_block,
        "reads_by_block": reads_by_block,
        "positions": phases,
        "currents_mA": {str(cs): round(cs_to_ma(cs, c["driver"]["r_sense_ohm"]), 1)
                        for cs in sorted(set(c["e_cs_order"]))},
        "fastest_step_rate_hz": max(rates),
        "slowest_step_rate_hz": min(rates),
        "ram_records_bytes": len(s.segs) * 36,
        "config_sha256": cfg_hash,
        "table_sha256": table_hash,
        "checks": ok,
    }
    (SEQ / "ms1_summary.json").write_text(json.dumps(summary, indent=1) + "\n", encoding="utf-8")

    print(f"MS1: {len(s.segs)} segments, {summary['single_steps']} single steps, "
          f"{len(s.reads)} read windows, {s.t / 60000:.2f} min active "
          f"(part 1 {summary['parts_min'].get(1, 0):.2f}, part 2 {summary['parts_min'].get(2, 0):.2f}), "
          f"watchdog {summary['watchdog_min']:.2f} min")
    print("  dropped: " + (", ".join(drop) if drop else "nothing"))
    for b, v in by_block.items():
        print(f"  {b:6s} {v:6.2f} min  {reads_by_block.get(b, 0):4d} reads")
    print(f"  step rate {min(rates):.0f} Hz to {max(rates):.0f} Hz; "
          f"{summary['mres_switches']} MRES switches, {summary['current_writes']} current writes")
    for p, v in phases.items():
        print(f"  {p}: u = {v['u']}, MSCNT {v['mscnt_sigma_plus']} (sigma +) / "
              f"{v['mscnt_sigma_minus']} (sigma -)")
    bad = [k for k, v in ok.items() if not v]
    print("checks: " + ("all pass" if not bad else "FAILED " + ", ".join(bad)))
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
