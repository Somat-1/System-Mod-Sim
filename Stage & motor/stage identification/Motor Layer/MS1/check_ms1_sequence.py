#!/usr/bin/env python3
"""Check the MS1 table from the written files only.

    python check_ms1_sequence.py

Reads ms1_config.json, sequence/ms1_command_table.csv, sequence/ms1_reads.csv,
sequence/ms1_summary.json and firmware/ms1/ms1_config.h, and re-derives every
property the instruction file asks for without importing the builder.
Exit status 0 only if every check passes.
"""
from __future__ import annotations

import csv
import hashlib
import json
import math
import re
from pathlib import Path

HERE = Path(__file__).resolve().parent
SEQ = HERE / "sequence"
HDR = HERE / "firmware" / "ms1" / "ms1_config.h"
TYPES = ["move", "step", "dwell", "setmres", "setcur", "wait", "hold"]
SIDES = ["none", "up", "down"]
CODE = {256: 0, 128: 1, 64: 2, 32: 3, 16: 4}

results: list = []


def check(name: str, ok: bool, detail: str = "") -> None:
    results.append((name, bool(ok), detail))


def header_values(text: str) -> dict:
    out = {}
    for m in re.finditer(r"constexpr\s+[\w:]+\s+(CFG_\w+)(?:\[\])?\s*=\s*([^;{]+);", text):
        v = m.group(2).strip()
        if v.startswith('"'):
            out[m.group(1)] = v.strip('"')
        else:
            v = v.rstrip("UL")
            out[m.group(1)] = int(v, 16) if v.lower().startswith("0x") else float(v)
    return out


def main() -> int:
    c = json.loads((HERE / "ms1_config.json").read_text(encoding="utf-8"))
    summary = json.loads((SEQ / "ms1_summary.json").read_text(encoding="utf-8"))
    table_bytes = (SEQ / "ms1_command_table.csv").read_bytes()
    rows = list(csv.DictReader((SEQ / "ms1_command_table.csv").open(encoding="utf-8")))
    reads = list(csv.DictReader((SEQ / "ms1_reads.csv").open(encoding="utf-8")))
    htext = HDR.read_text(encoding="utf-8")
    h = header_values(htext)
    U = c["ustep_per_mm"]

    # -- hashes and header consistency -------------------------------------
    th = hashlib.sha256(table_bytes).hexdigest()
    ch = hashlib.sha256((HERE / "ms1_config.json").read_bytes()).hexdigest()
    check("table SHA-256 matches summary and header",
          th == summary["table_sha256"] == h.get("CFG_TABLE_HASH"), th[:16])
    check("config SHA-256 matches summary and header",
          ch == summary["config_sha256"] == h.get("CFG_HASH"), ch[:16])
    blocks = re.search(r"CFG_BLOCK_NAMES\[\] = \{([^}]*)\}", htext).group(1)
    blocks = [b.strip().strip('"') for b in blocks.split(",")]
    segs = re.findall(r"^\s*\{(\d+), (\d+), (\d+), (\d+), (\d+), (\d+), (\d+), (-?\d+), "
                      r"(\d+)UL, (\d+)UL\},", htext, re.M)
    same = len(segs) == len(rows) == int(h["CFG_SEG_COUNT"])
    for s, r in zip(segs, rows):
        t, b, code, side, part, arg, row, u, rate, off = map(int, s)
        same &= (TYPES[t] == r["type"] and blocks[b] == r["block"] and code == CODE[int(r["mres"])]
                 and SIDES[side] == r["side"] and part == int(r["part"]) and arg == int(r["arg"])
                 and row == int(r["row"]) and u == int(r["u_target"])
                 and rate == int(r["rate_mcps"]) and off == int(r["end_offset_ms"]))
    check("header segment array equals the CSV row for row", same, f"{len(segs)} segments")

    # -- positions -------------------------------------------------------
    p = {k: round(c["p_mm"][k] * U) + 16 * c["p_offset_sixteenths"][k] for k in c["p_mm"]}
    check("P1/P2/P3 in the header as configured",
          (h["CFG_P1_U"], h["CFG_P2_U"], h["CFG_P3_U"]) == (p["P1"], p["P2"], p["P3"]))
    check("P2 on the electrical grid (multiple of 64 sixteenth-steps)", p["P2"] % 1024 == 0)
    check("P1, P3 offset +21, +43 sixteenth-steps from the grid",
          (p["P1"] % 1024, p["P3"] % 1024) == (21 * 16, 43 * 16),
          f"{p['P1'] % 1024}, {p['P3'] % 1024} counts")

    # -- replay ----------------------------------------------------------
    u, mres, cs = p[c["park"]], 256, c["driver"]["cs_run"]
    div = one = snap = sides = soft = rate_ok = mres_tag = True
    switch_mscnt: list = []
    cs_seen: list = []
    rates: list = []
    lo_soft, hi_soft = round(c["soft_min_mm"] * U), round(c["soft_max_mm"] * U)
    m2 = c["mscnt_at_p2"]
    for r in rows:
        typ, tgt = r["type"], int(r["u_target"])
        if typ == "setmres":
            mres = int(r["mres"])
            st = 256 // mres
            rel = tgt - p["P2"]
            for sg in (1, -1):
                m = (m2 + sg * rel) % 1024
                if st > 1 and m % st != st // 2:
                    snap = False
            switch_mscnt.append((r["block"], mres, (m2 + rel) % 1024))
            if tgt != u:
                div = False
        elif int(r["mres"]) != mres:
            mres_tag = False
        if typ in ("move", "step"):
            st = 256 // mres
            d = tgt - u
            if d % st:
                div = False
            if typ == "step" and abs(d) != st:
                one = False
            if int(r["steps"]) != abs(d) // st:
                div = False
            if r["side"] != "none" and (r["side"] == "up") != (d > 0):
                sides = False
            if not lo_soft <= tgt <= hi_soft:
                soft = False
            if int(r["rate_mcps"]):
                rates.append(int(r["rate_mcps"]) / 1000 / st)
            u = tgt
        elif tgt != u:
            div = False
        if typ == "setcur":
            cs = int(r["arg"])
            cs_seen.append(cs)
    check("every travel divides at the MRES in force; rest segments do not move", div)
    check("row MRES column equals the MRES in force", mres_tag)
    check("every single step is exactly one driver step", one)
    check("every MRES switch leaves MSCNT on the target grid, either DIR sense", snap,
          f"{len(switch_mscnt)} switches")
    check("declared sides match the direction of travel", sides)
    check("all targets inside the soft limits", soft)
    check("step rates within the bench limit", max(rates) <= c["max_step_rate_hz"] + 1,
          f"{min(rates):.0f}-{max(rates):.0f} Hz")
    check("transits and pre-moves at 1/256, 1 mm/s",
          all(int(r["mres"]) == 256 and int(r["rate_mcps"]) == round(c["transit_mm_s"] * U * 1000)
              for r in rows if r["type"] == "move" and not r["block"].startswith("R")
              or (r["type"] == "move" and "launch" in r["tag"])))
    check("R approaches at 1/16, 2 mm/s over 3 mm",
          all(int(r["mres"]) == 16 and int(r["rate_mcps"]) == 2 * U * 1000 and int(r["steps"]) == 4800
              for r in rows if r["type"] == "move" and "approach" in r["tag"]))

    # -- currents --------------------------------------------------------
    ma = [(x + 1) / 32 * 0.180 / (c["driver"]["r_sense_ohm"] + 0.02) / math.sqrt(2) * 1000
          for x in cs_seen]
    check("all currents <= 398 mA (CS <= 11)", all(x <= 11 for x in cs_seen) and max(ma) < 400,
          f"max {max(ma):.0f} mA")
    check("E current order CS 11/7/9/11/7/9, then back to 11",
          cs_seen == c["e_cs_order"] + [c["driver"]["cs_run"]], str(cs_seen))
    waits = [r for r in rows if r["type"] == "wait"]
    after_cur = all(rows[i + 1]["type"] == "wait" for i, r in enumerate(rows) if r["type"] == "setcur")
    check("each current write is followed by a WAIT; 10 s before the first reversal",
          after_cur and all(int(w["end_offset_ms"]) >= 10000 for w in waits[:-1]))

    # -- block content ---------------------------------------------------
    order = list(dict.fromkeys(r["block"] for r in rows))
    want = ["S1", "R1", "D", "L", "A_P2", "B_P2", "C_P2", "HOLD", "S2", "A_P1", "B_P1", "C_P1",
            "R2", "A_P3", "B_P3", "C_P3", "E", "R3"]
    dropped = summary["dropped"]
    want = [b for b in want if not any(b == d.replace("@", "_") for d in dropped)]
    check("block order as specified (setup, R1, D, L, ABC@P2, ABC@P1, R2, ABC@P3, E, R3)",
          order == want, " ".join(order))

    def steps(block, mres_=None):
        return [r for r in rows if r["block"] == block and r["type"] == "step"
                and (mres_ is None or int(r["mres"]) == mres_)]

    check("D: 8 + 8 single steps at 1/256, 6.8 s dwell each",
          len(steps("D", 256)) == 16 and all(int(r["end_offset_ms"]) == 6800 for r in steps("D")))
    for pn in ("P2", "P1", "P3"):
        a, b, cc = steps(f"A_{pn}", 256), steps(f"B_{pn}", 64), steps(f"C_{pn}", 16)
        b_dropped = f"B@{pn}" in dropped
        check(f"{pn}: A 2x(40+24) at 1/256, B 2x(20+20) at 1/64, C 72+72 at 1/16, 1.5 s each",
              len(a) == 128 and (len(b) == 80 or b_dropped) and len(cc) == 144 and
              all(int(r["end_offset_ms"]) == 1500 for r in a + b + cc),
              f"{len(a)}/{len(b)}/{len(cc)}")
        up = [int(r["u_target"]) for r in cc[:72]]
        check(f"{pn}: C covers {72 * 0.625:.0f} um one-way = {72 * 16 / 1024:.2f} electrical cycles",
              up[-1] - up[0] == 71 * 16)
    lad = [r for r in rows if r["block"] == "L" and "stroke" in r["tag"] and r["type"] == "move"]
    n_halves = 1 if "L_continuation" in dropped else 2
    check(f"L: {n_halves} halves x 2 directions x 10 strokes 1..512 steps",
          len(lad) == 20 * n_halves and
          sorted({int(r["steps"]) for r in lad}) == c["l_strokes_steps"])
    e_moves = [r for r in rows if r["block"] == "E" and r["type"] == "move" and "position" not in r["tag"]
               and "saturating" not in r["tag"]]
    check("E: 6 visits x 3 cycles x 2 saturated 25 um reversals",
          len(e_moves) == 36 and all(int(r["steps"]) == 640 for r in e_moves))

    # every saturating move is 25 um and is followed (after switches) by >= 6.8 s
    sat_ok = True
    for i, r in enumerate(rows):
        if r["type"] == "move" and "saturating" in r["tag"]:
            j = i + 1
            while rows[j]["type"] == "setmres":
                j += 1
            sat_ok &= (int(r["steps"]) * (256 // int(r["mres"])) == 640 and
                       rows[j]["type"] == "dwell" and int(rows[j]["end_offset_ms"]) >= 6800)
    check("saturating moves are 25 um, then a 6.8 s dwell", sat_ok)

    # reads
    by_row = {int(r["row"]): r for r in rows}
    rd_ok = all(int(x["window_to_ms"]) <= int(by_row[int(x["row"])]["end_offset_ms"]) and
                int(x["window_from_ms"]) < int(x["window_to_ms"]) for x in reads)
    check("every read window ends inside its rest segment", rd_ok, f"{len(reads)} windows")
    single = [x for x in reads if x["kind"] == "single" and not x["block"] == "D"]
    check("single-step reads at 1.0-1.5 s after the pulse",
          all((x["window_from_ms"], x["window_to_ms"]) == ("1000", "1500") for x in single))
    strokes = [x for x in reads if x["kind"] == "stroke"]
    check("stroke reads at 2.0-2.5 s after the stroke",
          all((x["window_from_ms"], x["window_to_ms"]) == ("2000", "2500") for x in strokes))

    # timing
    t1 = {int(r["part"]): float(r["t1_ms"]) for r in rows}
    plan = float(rows[-1]["t1_ms"])
    check("planned duration matches summary and header",
          abs(plan / 60000 - summary["duration_min"]) < 1e-3 and
          abs(h["CFG_PLAN_DURATION_MS"] - plan) <= 1)
    check("watchdog = plan + 10 %",
          abs(h["CFG_WATCHDOG_MS"] - plan * (1 + c["watchdog_margin"])) <= 2,
          f"{h['CFG_WATCHDOG_MS'] / 60000:.2f} min")
    parts = summary["parts_min"]
    check("each part fits one TwinCAT capture (< 55 min)",
          all(v < c["part_limit_min"] for v in parts.values()),
          ", ".join(f"part {k} {v:.1f} min" for k, v in parts.items()))
    check("session inside the hour, drops applied in the specified order",
          summary["duration_min"] <= c["session_limit_min"] and
          dropped == c["drop_order"][:len(dropped)],
          f"{summary['duration_min']:.2f} min, dropped {dropped or 'nothing'}")
    check("one HOLD between part 1 and part 2",
          [r["type"] for r in rows].count("hold") == 1 and t1.get(1, 0) <= t1.get(2, 1e12))
    check("RAM for the records < 64 kB", len(rows) * 32 < 65536, f"{len(rows) * 32} bytes")

    w = max(len(n) for n, _, _ in results)
    for n, ok, d in results:
        print(f"{'PASS' if ok else 'FAIL'}  {n:<{w}}  {d}")
    bad = sum(1 for _, ok, _ in results if not ok)
    print(f"\n{len(results) - bad}/{len(results)} checks pass")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
