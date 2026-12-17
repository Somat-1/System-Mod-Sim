#!/usr/bin/env python3
"""Render the execution of the calibration session from a longterm_v1 log.

    python render_cal_sequence.py [log]      (default: test/out/full.log, the simulation)

The default input is the host simulation of the firmware (test/run_sims.sh,
scenario "full"): CAL -> table upload -> CHECK -> DENSE 15 -> WARMUP (STOP) ->
CENTRE.  Every figure says so in its title.  With a real controller log
(cal_control.py), the position trace is rebuilt from the stops and events.

Writes rendered/cal_session_overview.png, rendered/cal0_detail.png,
rendered/cal_state_flow.png.
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Rectangle

HERE = Path(__file__).resolve().parent
OUT = HERE / "rendered"
PPM = 1600.0
STEP_UM = 0.625

# reference palette (dataviz skill), light mode
SURFACE = "#ffffff"
TEXT = "#191919"
TEXT2 = "#666666"
GRID = "#e6e6e6"
UP = "#257de0"        # categorical slot 1
DOWN = "#f47230"      # categorical slot 2
TRACE = "#3d3d3d"
PHASE_FILL = {"HOME": "#efefef", "RUN-IN": "#f6f6f6", "ISO": "#cce3fd", "BLOCK": "#e8e1fb",
              "WAIT": "#ffffff", "DENSE": "#d9f3ec", "WARMUP": "#f6f6f6", "CENTRE": "#efefef"}

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 9, "axes.edgecolor": "#bdbdbd",
    "axes.labelcolor": TEXT, "xtick.color": TEXT2, "ytick.color": TEXT2,
    "axes.spines.top": False, "axes.spines.right": False, "figure.facecolor": SURFACE,
    "axes.facecolor": SURFACE, "text.color": TEXT,
})


def parse(path: Path):
    text = path.read_text()
    simulated = "SIMPOS," in text
    text = re.sub(r"^# DUMP_BEGIN,.*?^# DUMP_END,.*?$", "", text, flags=re.M | re.S)
    ev, stops, bstops, pos = [], [], [], []
    for l in text.splitlines():
        f = l.split(",")
        if l.startswith("EV,"):
            ev.append((int(f[1]), f[2], f[3:]))
        elif l.startswith("STOP,"):
            stops.append(dict(run=int(f[3]), mode=f[4], up=f[5] == "up", tid=int(f[6]), cmd=int(f[7]),
                              step=int(f[8]), arrive=int(f[10]), leave=int(f[11])))
        elif l.startswith("BSTOP,"):
            bstops.append(dict(block=int(f[2]), type=f[3], no=int(f[5]), up=f[7] == "U", step=int(f[8]),
                               arrive=int(f[10]), leave=int(f[11])))
        elif l.startswith("SIMPOS,"):
            pos.append((int(f[1]), int(f[2])))
        elif l.startswith("HOMING "):
            ev.append((int(l.split()[1]), "HOMING", []))
    if simulated:
        # SIMPOS is the motor's pulse count; the stops tie it to the step count
        at = dict(pos)
        offs = sorted(s["step"] - at[s["arrive"]] for s in stops if s["arrive"] in at)
        off = offs[len(offs) // 2]
        trace = [(t, (p + off) / PPM) for t, p in pos]
    else:
        # a real log: straight moves between the logged standstill points
        pts = [(s["arrive"], s["step"]) for s in stops + bstops] + [(s["leave"], s["step"]) for s in stops + bstops]
        pts += [(t, int(a[0])) for t, k, a in ev if k == "PARKED"]
        trace = [(t, p / PPM) for t, p in sorted(pts)]
    return ev, stops, bstops, trace, simulated


def phases(ev):
    """(start_ms, end_ms, kind, label) from the event lines."""
    out, open_ = [], {}
    for t, k, a in ev:
        if k == "HOMING":
            open_["HOME"] = t
        elif k == "T0" and "HOME" in open_:
            out.append((open_.pop("HOME"), t, "HOME", "HOME"))
        elif k == "RUNIN_START":
            open_["RUNIN"] = (t, a[0])
        elif k == "RUNIN_END":
            t0, tag = open_.pop("RUNIN")
            out.append((t0, t, "WARMUP" if tag == "WARMUP" else "RUN-IN",
                        f"RUN-IN {int(a[3]) / 60:.0f} min" if tag != "WARMUP" else "WARMUP"))
        elif k == "RUN_BEGIN":
            open_["RUN"] = (t, a[0], a[1])
        elif k == "RUN_END":
            t0, rid, mode = open_.pop("RUN")
            out.append((t0, t, "ISO", f"ISO {mode}"))
        elif k == "BLOCK_BEGIN":
            open_["BLOCK"] = (t, a[1])
        elif k == "BLOCK_END":
            t0, typ = open_.pop("BLOCK")
            out.append((t0, t, "BLOCK", typ))
        elif k == "DENSE_BEGIN":
            open_["DENSE"] = (t, a[1])
        elif k == "DENSE_END":
            t0, c = open_.pop("DENSE")
            out.append((t0, t, "DENSE", f"DENSE {float(c):g} mm"))
        elif k == "SEQ_BEGIN" and a[0] == "CENTRE":
            open_["CENTRE"] = t
        elif k == "SEQ_END" and a[0] == "CENTRE" and "CENTRE" in open_:
            out.append((open_.pop("CENTRE"), t, "CENTRE", "CENTRE"))
    # motor-off intervals (WAIT_TABLE and other standstills with the motor off)
    off, t_off = [], None
    for t, k, a in ev:
        if k == "MOTOR_OFF":
            t_off = t
        elif k == "MOTOR_ON" and t_off is not None:
            off.append((t_off, t)); t_off = None
    return out, off, t_off


def seq_spans(ev):
    spans, open_ = [], {}
    for t, k, a in ev:
        if k == "SEQ_BEGIN":
            open_[a[0]] = t
        elif k == "SEQ_END" and a[0] in open_:
            spans.append((open_.pop(a[0]), t, a[0], a[1] if len(a) > 1 else ""))
    return spans


def draw_trace(ax, trace, t0, unit, lo=None, hi=None, lw=0.7):
    xs = [(t - t0) / unit for t, _ in trace if (lo is None or t >= lo) and (hi is None or t <= hi)]
    ys = [p for t, p in trace if (lo is None or t >= lo) and (hi is None or t <= hi)]
    ax.plot(xs, ys, color=TRACE, lw=lw, solid_joinstyle="round", zorder=3)


def shade(ax, ph, off, t0, unit, lo, hi, label_min_frac=0.035, label=True):
    span = hi - lo
    for a, b, kind, lab in ph:
        if b < lo or a > hi:
            continue
        ax.axvspan((a - t0) / unit, (b - t0) / unit, color=PHASE_FILL[kind], lw=0, zorder=0)
        va, vb = max(a, lo), min(b, hi)                   # the visible part
        if label and (vb - va) / span >= label_min_frac:
            ax.text(((va + vb) / 2 - t0) / unit, 1.01, lab, transform=ax.get_xaxis_transform(),
                    ha="center", va="bottom", fontsize=7.5, color=TEXT2)
    for a, b in off:
        if b < lo or a > hi:
            continue
        ax.axvspan((a - t0) / unit, (b - t0) / unit, facecolor="none", edgecolor="#bdbdbd",
                   hatch="////", lw=0, zorder=0)


def trapezoid(x0: float, x1: float, t0: float, v=2.0, acc=40.0, dt=0.01):
    """Move x0 -> x1 (mm) from t0 (ms) at v mm/s, acc mm/s^2: (times ms, positions mm)."""
    d = abs(x1 - x0)
    sgn = 1 if x1 >= x0 else -1
    ta = min(v / acc, (d / acc) ** 0.5)
    vp = acc * ta
    tc = max(0.0, (d - acc * ta * ta) / vp) if vp else 0.0
    T = 2 * ta + tc
    ts, xs, t = [], [], 0.0
    while t <= T:
        if t < ta:
            x = 0.5 * acc * t * t
        elif t < ta + tc:
            x = 0.5 * acc * ta * ta + vp * (t - ta)
        else:
            u = T - t
            x = d - 0.5 * acc * u * u
        ts.append(t0 + 1000 * t); xs.append(x0 + sgn * x)
        t += dt
    ts.append(t0 + 1000 * T); xs.append(x1)
    return ts, xs


def profile(stops, lead=None):
    """Position against time through a list of stops: flat from arrive to leave,
    a trapezoidal move from each leave to the next target (the overrun between
    the passes is drawn as the firmware moves it, 3 mm past the last stop)."""
    ts, xs = [], []
    if lead is not None:
        a, b = trapezoid(lead, stops[0]["step"] / PPM, 0)
        T = b and a[-1]
        ts += [stops[0]["arrive"] - T + t for t in a]; xs += b
    for i, s in enumerate(stops):
        x = s["step"] / PPM
        ts += [s["arrive"], s["leave"]]; xs += [x, x]
        if i + 1 < len(stops):
            n = stops[i + 1]
            if n["up"] != s["up"]:                      # turn: overrun 3 mm past the last stop of the pass
                o = x + (3.0 if s["up"] else -3.0)
                a, b = trapezoid(x, o, s["leave"])
                ts += a; xs += b
                c, d = trapezoid(o, n["step"] / PPM, a[-1])
                ts += c; xs += d
            else:
                a, b = trapezoid(x, n["step"] / PPM, s["leave"])
                ts += a; xs += b
    return ts, xs


def overview(ev, stops, trace, simulated, out: Path):
    ph, off, open_off = phases(ev)
    t_end = trace[-1][0]
    if open_off is not None:
        off.append((open_off, t_end))
    spans = seq_spans(ev)
    t0 = next(t for t, k, a in ev if k == "SEQ_BEGIN")
    H = 60e3                                              # the session is shown in minutes
    fig = plt.figure(figsize=(13, 8.2))
    gs = fig.add_gridspec(3, 2, height_ratios=[0.16, 1.25, 1.0], hspace=0.5, wspace=0.12,
                          left=0.06, right=0.985, top=0.82, bottom=0.07)
    # sequence band: the recorded sequences in blue
    axb = fig.add_subplot(gs[0, :])
    warm = [a[1] for t, k, a in ev if k == "RUNIN_START" and a[0] == "WARMUP"]
    narrow = 0
    for a, b, name, how in spans:
        rec = name in ("CAL", "CHECK")
        axb.add_patch(Rectangle(((a - t0) / H, 0.15), (b - a) / H, 0.7, facecolor="#9dc8f7" if rec else "#d6d6d6",
                                edgecolor=SURFACE, lw=1.5))
        lab = {"CAL": "CAL 0\nthe recording" if not any(n == "CHECK" for *_, n, _h in spans) else "CAL 0\nrecording 1",
               "CHECK": "CHECK 0\nrecording 2", "HOME": "HOME",
               "CENTRE": "CENTRE", "DENSE": "DENSE 15"}.get(name, "")
        if name == "WARMUP" and warm:
            w = warm.pop(0)
            lab = "WARMUP until CAL" if w == "0" else f"WARMUP {w}"
        if not lab:
            continue
        if (b - a) / (t_end - t0) > 0.08:
            axb.text(((a + b) / 2 - t0) / H, 0.5, lab, ha="center", va="center", fontsize=8, linespacing=1.1)
        else:                                             # narrow: label above the bar, staggered
            axb.text(((a + b) / 2 - t0) / H, 1.05 + 0.75 * (narrow % 2), lab, ha="center", va="bottom",
                     fontsize=7.5, color=TEXT2)
            narrow += 1
    axb.set_xlim(0, (t_end - t0) / H)
    axb.set_ylim(0, 1)
    axb.axis("off")
    # full session
    ax = fig.add_subplot(gs[1, :])
    shade(ax, ph, off, t0, H, t0, t_end, label_min_frac=0.06)
    draw_trace(ax, trace, t0, H, lw=0.45)
    ax.set_xlim(0, (t_end - t0) / H)
    ax.set_ylim(-2, 126)
    ax.set_ylabel("stage position (mm)")
    ax.set_xlabel("time from HOME (min)")
    ax.axhline(61.35, color="#9c9c9c", lw=0.6, ls=(0, (4, 3)), zorder=1)
    ax.text((t_end - t0) / H, 62.5, "datum 61.35 mm", ha="right", va="bottom", fontsize=7, color=TEXT2,
            bbox=dict(facecolor=SURFACE, edgecolor="none", pad=1), zorder=5)
    ax.grid(axis="y", color=GRID, lw=0.6)
    # zooms: the two recorded sequences
    zooms = []
    for name, title in (("CAL", "CAL 0: ISO U run 1, ISO U run 2, block A, block B, PARK at the datum, CAL_DONE"),
                        ("CHECK", "recording 2, CHECK 0: ISO C, ISO U, block A, PARK")):
        sp = next(((a, b) for a, b, n, _ in spans if n == name), None)
        if sp:
            zooms.append((sp[0] - 30e3, sp[1] + 30e3, title))
    M = 60e3
    for i, (lo, hi, title) in enumerate(zooms[:2]):
        z = fig.add_subplot(gs[2, :] if len(zooms) == 1 else gs[2, i])
        shade(z, ph, off, t0, M, lo, hi, label_min_frac=0.05)
        draw_trace(z, trace, t0, M, lo, hi, lw=0.8)
        for s in stops:
            if lo <= s["arrive"] <= hi:
                z.plot((s["arrive"] - t0) / M, s["step"] / PPM, "o", ms=2.6, mfc=UP if s["up"] else DOWN,
                       mec=SURFACE, mew=0.4, zorder=4)
        z.set_xlim((lo - t0) / M, (hi - t0) / M)
        z.set_ylim(-2, 126)
        z.set_title(title, fontsize=8.5, loc="left", pad=16, color=TEXT)
        z.set_xlabel("time from HOME (min)")
        if i == 0:
            z.set_ylabel("stage position (mm)")
        else:
            z.set_yticklabels([])
        z.grid(axis="y", color=GRID, lw=0.6)
    # legend
    h = [plt.Line2D([], [], color=TRACE, lw=1, label="stage position"),
         plt.Line2D([], [], ls="", marker="o", ms=5, mfc=UP, mec=SURFACE, label="stop, up pass"),
         plt.Line2D([], [], ls="", marker="o", ms=5, mfc=DOWN, mec=SURFACE, label="stop, down pass"),
         Rectangle((0, 0), 1, 1, facecolor="none", edgecolor="#bdbdbd", hatch="////", label="motor off")]
    fig.legend(handles=h, loc="upper left", ncol=4, frameon=False, fontsize=8, bbox_to_anchor=(0.055, 0.915))
    dur = {n: (b - a) / 60e3 for a, b, n, _ in spans}
    src = "SIMULATED: host simulation of the firmware" if simulated else "controller log"
    fig.suptitle(f"C-run v2 calibration on longterm_v1: one CAL 0 after the warm-up   [{src}]",
                 x=0.06, ha="left", y=0.985, fontsize=11, fontweight="bold")
    fig.text(0.06, 0.925,
             "HOME, CENTRE, WARMUP until you send CAL (45 min here)  ·  the warm-up ends at the 10 mm end of its pass, "
             "CAL 0 starts there without a park\n"
             f"CAL 0 {dur.get('CAL', 0):.0f} min: ISO U run 1, ISO U run 2 (2 mm/s, 40 mm/s², 2.0 s settle + 0.5 s record, "
             "3 mm overruns), block A, block B (8 s dwell), PARK, CAL_DONE",
             fontsize=8, color=TEXT2)
    fig.savefig(out, dpi=170)
    plt.close(fig)


def cal_detail(ev, stops, bstops, trace, simulated, out: Path):
    by = {}
    for s in stops:
        by.setdefault(s["run"], []).append(s)
    runs = sorted(r for r in by if by[r][0]["mode"] == "U")[:2]
    fig = plt.figure(figsize=(13, 7.4))
    gs = fig.add_gridspec(2, 2, height_ratios=[1, 1], width_ratios=[1.35, 1], hspace=0.45, wspace=0.18,
                          left=0.065, right=0.985, top=0.85, bottom=0.08)
    # (a) block A and block B
    ax = fig.add_subplot(gs[0, 0])
    bb = [t for t, k, a in ev if k == "BLOCK_BEGIN"]
    be = [t for t, k, a in ev if k == "BLOCK_END"]
    if bb and be:
        lo, hi = bb[0], be[min(1, len(be) - 1)]
        draw_trace(ax, trace, lo, 60e3, lo, hi, lw=1.0)
        for s in bstops:
            if lo <= s["arrive"] <= hi:
                ax.plot([(s["arrive"] - lo) / 60e3, (s["leave"] - lo) / 60e3], [s["step"] / PPM] * 2,
                        color=UP if s["up"] else DOWN, lw=3.5, solid_capstyle="butt", zorder=4)
        for t, k, a in ev:
            if k == "BLOCK_BEGIN" and lo <= t <= hi:
                ax.text((t - lo) / 60e3 + 0.05, 124, f"block {a[1]}", fontsize=8, va="top", color=TEXT)
        ax.set_xlim(0, (hi - lo) / 60e3)
        ax.set_ylim(0, 126)
        h = [plt.Line2D([], [], color=UP, lw=3.5, label="8 s stop, approached upward"),
             plt.Line2D([], [], color=DOWN, lw=3.5, label="8 s stop, approached downward")]
        ax.legend(handles=h, frameon=False, fontsize=8, loc="lower right", ncol=2, bbox_to_anchor=(1, -0.02))
    ax.set_xlabel("time from BLOCK_BEGIN of block A (min)")
    ax.set_ylabel("stage position (mm)")
    ax.grid(axis="y", color=GRID, lw=0.6)
    ax.set_title("(a) blocks A and B: 15, 40, 80, 105 mm in both directions, datum 61.35 mm from below",
                 loc="left", fontsize=9)
    # (b) the two ISO U runs, aligned on the arrival at P1
    ax = fig.add_subplot(gs[1, 0])
    for r, col, lw in zip(runs, ("#bdbdbd", TRACE), (3.2, 1.0)):
        t1 = by[r][0]["arrive"]
        xs, ys = profile(by[r], lead=by[r][0]["step"] / PPM - 3.0)
        ax.plot([(t - t1) / 60e3 for t in xs], ys, color=col, lw=lw, label=f"ISO U run {r}", solid_joinstyle="round")
    ax.set_xlabel("time from the arrival at P1 (min)")
    ax.set_ylabel("stage position (mm)")
    ax.legend(frameon=False, fontsize=8, loc="upper left")
    ax.grid(axis="y", color=GRID, lw=0.6)
    ax.set_title("(b) ISO U runs 1 and 2: from 3 mm below P1, P1…P24 up, 3 mm above P24, P24…P1 down",
                 loc="left", fontsize=9)
    # (c) four stops in detail
    ax = fig.add_subplot(gs[:, 1])
    sel = by[runs[0]][10:14]
    xs, ys = profile(sel)
    t1 = sel[1]["arrive"]
    ax.plot([(t - t1) / 1e3 for t in xs], ys, color=TRACE, lw=1.2, zorder=3)
    for s in sel:
        a, l = (s["arrive"] - t1) / 1e3, (s["leave"] - t1) / 1e3
        ax.axvspan(a, l - 0.5, color="#efefef", lw=0, zorder=0)
        ax.axvspan(l - 0.5, l, color="#9dc8f7", lw=0, zorder=0)
        ax.text(a + 0.1, s["step"] / PPM + 0.25, f"P{s['tid']}\n{s['step'] / PPM:.4f} mm", ha="left",
                va="bottom", fontsize=7.5, color=TEXT, linespacing=1.2)
    ax.set_xlim((sel[0]["arrive"] - t1) / 1e3 - 1.0, (sel[-1]["leave"] - t1) / 1e3 + 0.5)
    ax.set_xlabel(f"time from the arrival at P{sel[1]['tid']} (s)")
    ax.set_ylabel("stage position (mm)")
    ax.grid(axis="y", color=GRID, lw=0.6)
    h = [Rectangle((0, 0), 1, 1, color="#efefef", label="settle 2.0 s"),
         Rectangle((0, 0), 1, 1, color="#9dc8f7", label="record 0.5 s (STOP line at its end)")]
    ax.legend(handles=h, frameon=False, fontsize=8, loc="lower right")
    ax.set_title(f"(c) four stops of ISO U run {runs[0]}, up pass: moves at 2 mm/s, 40 mm/s²", loc="left", fontsize=9)
    src = "SIMULATED" if simulated else "controller log"
    fig.suptitle(f"CAL 0 in detail   [{src}]", x=0.065, ha="left", y=0.975, fontsize=11, fontweight="bold")
    fig.text(0.065, 0.905, "Targets: the 24 E0 positions, nominal table (utable, crc32 0xA78575B2).\n"
             "Each ISO stop logs STOP,<ms>,0,<run>,U,<up|down>,<target>,<step_cmd>,<step_count>,<MSCNT>,<arrive_ms>,"
             "<leave_ms>; each block stop logs BSTOP,…", fontsize=8, color=TEXT2)
    fig.savefig(out, dpi=170)
    plt.close(fig)


def state_flow(out: Path):
    fig, ax = plt.subplots(figsize=(13, 6.6))
    fig.subplots_adjust(left=0.01, right=0.99, top=0.88, bottom=0.02)
    ax.set_xlim(0, 13)
    ax.set_ylim(0, 6.6)
    ax.axis("off")
    boxes = {}

    def box(key, x, y, w, h, title, body, fill="#f6f6f6", edge="#bdbdbd"):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.12",
                                    facecolor=fill, edgecolor=edge, lw=1))
        ax.text(x + 0.15, y + h - 0.17, title, ha="left", va="top", fontsize=9.5, fontweight="bold")
        ax.text(x + 0.15, y + h - 0.5, body, ha="left", va="top", fontsize=7.6, color=TEXT2, linespacing=1.35)
        boxes[key] = (x, y, w, h)

    def arrow(p, q, text="", dx=0.0, dy=0.12, rad=0.0, ha="center", color=TEXT2):
        ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=11, color=color, lw=1,
                                     connectionstyle=f"arc3,rad={rad}", shrinkA=2, shrinkB=2))
        if text:
            ax.text((p[0] + q[0]) / 2 + dx, (p[1] + q[1]) / 2 + dy, text, ha=ha, va="bottom", fontsize=7.6,
                    color=TEXT)

    box("IDLE", 0.2, 4.3, 1.9, 1.3, "IDLE", "boot: no motion\nflash log /log_NNN.log\nutable built in")
    box("READY", 0.2, 1.6, 1.9, 1.5, "READY", "homed, motor on\n1. CENTRE\n2. WARMUP (open-ended)\n3. CAL: ends the warm-\n    up, CAL 0 follows")
    box("CAL", 2.9, 3.85, 3.0, 1.95, "CAL 0  (the recording, ~15 min)",
        "starts at the 10 mm end of the warm-up\n(CAL from READY: parks first)\nISO U run 1, ISO U run 2\n"
        "block A, block B (8 s dwell)\nPARK, EV CAL_DONE, motor stays on", fill="#cce3fd", edge="#84b9f3")
    box("WAIT", 6.9, 3.3, 2.9, 2.75, "WAIT_TABLE",
        "after CAL 0: SAVELOG, MOTOR OFF\nnever re-homes; WARMUP, STOP\nTABLE BEGIN <name> <n> <crc32>\n  … lines … TABLE END\n"
        "  → .tmp, count + CRC32, checks,\n     rename .csv → TABLE_OK / TABLE_ERR\n"
        "TABLE ACTIVATE <name>  (NVS)\nTABLE INFO | LIST\nstep_count + MSCNT printed\n  before and after the upload",
        fill="#ffffff", edge="#191919")
    box("CHECK", 10.5, 4.25, 2.35, 1.75, "CHECK 0", "recording 2, ~12 min\nISO C (active table)\nISO U (utable)\n"
        "block A, PARK, motor off", fill="#cce3fd", edge="#84b9f3")
    box("DENSE", 10.5, 1.75, 2.35, 1.45, "DENSE <mm>", "E1 window: 101 targets\n0.12 mm apart, up + down\n"
        "2.0 s + 0.5 s per stop\nPARK, back", fill="#d9f3ec", edge="#00b894")
    box("LT", 6.9, 0.55, 2.9, 1.05, "START_LONGTERM", "refused in this build:\nthe long-term program is in\n"
        "the second document", fill="#f6f6f6", edge="#bdbdbd")
    box("FAULT", 2.9, 0.55, 3.0, 1.35, "FAULT  (latched)", "end switch, soft limit, ot, short,\n"
        "drv_err, driver reset, sequence error\n→ park if possible, motor off,\n   homing invalid; reset the board",
        fill="#fdecec", edge="#ec4647")

    def mid(k, side):
        x, y, w, h = boxes[k]
        return {"l": (x, y + h / 2), "r": (x + w, y + h / 2), "t": (x + w / 2, y + h), "b": (x + w / 2, y)}[side]

    arrow((2.1, 5.0), (2.9, 5.0), "CAL 0", dy=0.05)
    arrow((1.15, 4.3), (1.15, 3.1), "HOME", dx=0.1, dy=-0.05, ha="left")
    arrow((2.1, 2.7), (2.9, 4.0), "CAL\n(during\nWARMUP)", dx=-0.3, dy=0.0, ha="right")
    arrow((5.9, 4.8), (6.9, 4.8), "CAL_DONE", dy=0.05)
    arrow((2.9, 3.9), (2.1, 2.45), "ABORT", dx=0.25, dy=-0.35, ha="left", color="#9c9c9c")
    arrow((9.8, 5.6), (10.5, 5.6), "CHECK 0", dy=0.05)
    arrow((10.5, 4.55), (9.8, 4.55), "done | ABORT", dx=-0.3, dy=-0.32, ha="left")
    arrow((9.8, 3.55), (10.5, 2.95), "DENSE", dx=0.2, dy=0.08, ha="left")
    arrow((10.5, 2.05), (9.8, 3.35), "", rad=0.0)
    ax.text(10.05, 2.3, "done |\nABORT", fontsize=7.6, ha="right", va="center")
    arrow((8.35, 3.3), (8.35, 1.6), "refused, stays", dx=0.1, dy=-0.1, ha="left", color="#9c9c9c")
    arrow((4.4, 3.85), (4.4, 1.9), "fault in any sequence\n(or a driver reset\nin WAIT_TABLE)", dx=0.1, dy=-0.3,
          ha="left", color="#ec4647")
    ax.text(0.2, 0.9, "Any state:\nSTATUS  PLAN  LOGS  LOGDUMP [n]\nMOTOR ON|OFF (parked)\nWARMUP / CENTRE\n"
            "(READY or WAIT_TABLE;\n return to the same state)", fontsize=7.6, color=TEXT2, va="center")
    fig.suptitle("longterm_v1, MODE=CAL: states and commands", x=0.01, ha="left", y=0.975, fontsize=11,
                 fontweight="bold")
    fig.text(0.01, 0.925, "The single calibration run: HOME → CENTRE → WARMUP → CAL (during the warm-up) → CAL 0 → "
             "CAL_DONE → SAVELOG, MOTOR OFF.  Upload, CHECK and DENSE stay available.\n"
             "During a sequence only ABORT (or Ctrl+C), STOP and CAL (WARMUP), STATUS and PLAN act; "
             "ABORT finishes the current stop or pass and parks. Every line goes to USB and to the board's flash log.",
             fontsize=8, color=TEXT2)
    fig.savefig(out, dpi=170)
    plt.close(fig)


if __name__ == "__main__":
    log = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE / "test" / "out" / "full.log"
    OUT.mkdir(exist_ok=True)
    ev, stops, bstops, trace, simulated = parse(log)
    overview(ev, stops, trace, simulated, OUT / "cal_session_overview.png")
    cal_detail(ev, stops, bstops, trace, simulated, OUT / "cal0_detail.png")
    state_flow(OUT / "cal_state_flow.png")
    print("wrote", ", ".join(p.name for p in sorted(OUT.glob("cal*.png"))))
