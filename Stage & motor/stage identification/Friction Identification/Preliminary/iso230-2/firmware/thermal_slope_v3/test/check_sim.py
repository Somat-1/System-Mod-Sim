#!/usr/bin/env python3
"""Check a thermal_slope_v2 log (simulated or real) against the run specification.

    python check_sim.py LOG [--expect end|abort|fault:<cause>] [--blocknow N]
"""
import argparse, re, sys

H, M = 3600, 60
SLOTS = ([(0, "B0")] + [(t * M, "W") for t in (30, 60, 90)] + [(h * H, "H") for h in range(2, 10)]
         + [(int(h * H), "L1") for h in (10, 10.5, 11, 11.5)] + [(h * H, "L2") for h in range(12, 21)])
PHASE_START = {"B0": 0, "W": 300, "H": 5400, "L1": 34200, "L2": 41400}
SEQ = {"A": [(15, "U"), (40, "U"), (80, "U"), (105, "U"), (105, "D"), (80, "D"), (40, "D"), (15, "D"),
             (15, "U"), (61.35, "U")],
       "B": [(105, "D"), (80, "D"), (40, "D"), (15, "D"), (15, "U"), (40, "U"), (80, "U"), (105, "U"),
             (105, "D"), (61.35, "U")]}
PULSES = {15: 24000, 40: 64000, 80: 128000, 105: 168000, 61.35: 98160}

ap = argparse.ArgumentParser()
ap.add_argument("log"); ap.add_argument("--expect", default="end"); ap.add_argument("--blocknow", type=int, default=0)
a = ap.parse_args()
fails = []
def check(ok, msg):
    if not ok: fails.append(msg)

ev, stops, stats, warns, faults, sim = [], [], [], [], [], []
for ln in open(a.log, errors="replace"):
    ln = ln.strip()
    m = re.search(r"(EV|STOP|STAT|WARN|FAULT|SIM),(.*)$", ln)
    if not m: continue
    f = m[2].split(",")
    {"EV": ev, "STOP": stops, "STAT": stats, "WARN": warns, "FAULT": faults, "SIM": sim}[m[1]].append(f)

t0 = next(int(f[0]) for f in ev if f[1] == "T0")
rel = lambda ms: (int(ms) - t0) / 1000.0
begins = [f for f in ev if f[1] == "BLOCK_BEGIN"]
ends = [f for f in ev if f[1] == "BLOCK_END"]
runend = [f for f in ev if f[1] == "RUN_END"]
check(len(runend) == 1, f"RUN_END lines: {len(runend)}")
reason = runend[0][2] if runend else "?"
check(reason == a.expect, f"RUN_END reason {reason}, expected {a.expect}")
check(len(warns) == 0, f"WARN lines: {warns[:3]}")
if not a.expect.startswith("fault"): check(len(faults) == 0, f"FAULT lines: {faults}")

# blocks: alternation, scheduled times, stop sequence, dwell
sched = [f for f in begins if f[5] == "SCHED"]
now_ = [f for f in begins if f[5] == "NOW"]
check(len(now_) == a.blocknow, f"BLOCKNOW blocks {len(now_)}, expected {a.blocknow}")
if a.expect == "end": check(len(sched) == len(SLOTS), f"scheduled blocks {len(sched)} != {len(SLOTS)}")
for i, f in enumerate(begins):
    check(int(f[2]) == i and f[3] == "AB"[i % 2], f"block {i}: number/type {f[2]},{f[3]}")
late_max = {}
for f in sched:
    k = int(f[6]); t_s, ph = SLOTS[k]
    check(f[4] == ph and int(f[7]) == t_s, f"slot {k}: phase/time {f[4]},{f[7]} vs {ph},{t_s}")
    late = rel(f[0]) - t_s
    late_max[ph] = max(late_max.get(ph, 0), late)
    check(-0.01 <= late <= (25 if ph == "W" else 0.05) or a.blocknow, f"slot {k} ({ph}) late {late:.2f} s")
by_block = {}
for s in stops: by_block.setdefault(int(s[1]), []).append(s)
durs = []
for f, e in zip(begins, ends):
    b = int(f[2]); typ = f[3]; ss = by_block.get(b, [])
    check(len(ss) == 10, f"block {b}: {len(ss)} stops")
    for j, (s, (tmm, d)) in enumerate(zip(ss, SEQ[typ])):
        check(s[2] == typ and s[3] == f[4] and int(s[4]) == j + 1, f"block {b} stop {j+1}: header {s[2:5]}")
        check(abs(float(s[5]) - tmm) < 1e-9 and s[6] == d, f"block {b} stop {j+1}: {s[5]}{s[6]} vs {tmm}{d}")
        check(int(s[7]) == PULSES[tmm], f"block {b} stop {j+1}: step_count {s[7]}")
        dwell = int(s[10]) - int(s[9])
        check(8000 <= dwell <= 8015, f"block {b} stop {j+1}: dwell {dwell} ms")
    mscnts = {int(s[8]) for s in ss if float(s[5]) != 61.35}
    check(len(mscnts) == 1, f"block {b}: targets not at one MSCNT {mscnts}")
    durs.append(int(e[5]) / 1000)

# phases
ps = [f for f in ev if f[1] == "PHASE_START"]
for f in ps:
    check(rel(f[0]) - PHASE_START[f[2]] < (300 if f[2] in ("W", "H", "L2") else 1.0) and rel(f[0]) >= PHASE_START[f[2]] - 0.01,
          f"PHASE_START {f[2]} at {rel(f[0]):.1f} s")

# motor: off-phase blocks have MOTOR_ON 60 s before BLOCK_BEGIN and MOTOR_OFF 60 s after BLOCK_END
mot = [(rel(f[0]), f[1], f[2], f[5]) for f in ev if f[1] in ("MOTOR_ON", "MOTOR_OFF")]
for f, e in zip(begins, ends):
    if f[4] not in ("L1", "L2"): continue
    tb, te = rel(f[0]), rel(e[0])
    on = [m for m in mot if m[1] == "MOTOR_ON" and tb - 61 <= m[0] <= tb]
    off = [m for m in mot if m[1] == "MOTOR_OFF" and te <= m[0] <= te + 61]
    check(len(on) == 1 and abs(tb - on[0][0] - 60) < 0.05, f"block {f[2]} ({f[4]}): MOTOR_ON {on}")
    check(len(off) == 1 and abs(off[0][0] - te - 60) < 0.05, f"block {f[2]} ({f[4]}): MOTOR_OFF {off}")
# enabled everywhere in B0/W/H: STAT enabled=1 while phase in those
for s in stats:
    if s[-1] in ("B0", "W", "H"): check(s[1] == "1", f"STAT driver off in {s[-1]} at {rel(s[0]):.0f} s")
gaps = [b - a_ for a_, b in zip([rel(s[0]) for s in stats], [rel(s[0]) for s in stats][1:])]

print(f"T0 at board {t0} ms; RUN_END {reason} at T0+{rel(runend[0][0]) / 3600:.3f} h" if runend else "no RUN_END")
print(f"blocks {len(begins)} (sched {len(sched)}, now {len(now_)}), stops {len(stops)}, "
      f"block duration {min(durs):.1f}-{max(durs):.1f} s" if durs else "no blocks")
print("max lateness per phase [s]:", {k: round(v, 2) for k, v in late_max.items()})
print("phase starts [s from T0]:", [(f[2], round(rel(f[0]), 1)) for f in ps])
print(f"motor events {len(mot)}; STAT lines {len(stats)}, max gap {max(gaps) if gaps else 0:.1f} s; "
      f"faults {[x[1] for x in faults]}")
print(" ".join(x for f in sim for x in f[1:] if x.startswith(("pulses", "phys"))))
print("PASS" if not fails else f"FAIL ({len(fails)}):\n  " + "\n  ".join(fails[:25]))
sys.exit(1 if fails else 0)
