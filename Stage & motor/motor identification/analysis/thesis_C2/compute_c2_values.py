#!/usr/bin/env python3
"""Values for thesis Appendix C.2 (isolated motor identification).

Reads the 2026-10-13 identification run (Run A) and computes every number the
C.2 draft asks for that comes from the encoder data:

* static map (actions 15/16): settled angle = mean of the last 50 ms of each
  150 ms dwell; error = encoder - command; ONE joint least-squares fit on the
  direction mean of a constant, 1 and 2 per revolution (eccentricity) and
  electrical orders 1-4 (50, 100, 150, 200 per revolution); the eccentricity
  terms are then removed from both directions and the result folded onto one
  electrical cycle (64 microsteps);
* current sweep (actions 17-25): the same settling window, the static-map
  eccentricity evaluated at absolute shaft angle (never refitted), folded over
  its four electrical cycles, orders 1-4 fitted on the folded curve, and a
  per-order vector fit a + b x with x = I_331 / I to scale to the stage current;
* closure of encoder and command at the end of actions 0-16;
* checks: settling, collapse of the 50 cycles, width of the hysteresis band.

1 count = 0.018 deg of shaft = 0.1 um of stage travel (2 mm lead, 20000 counts
per revolution).

Writes c2_values.json and static_map_settled.npz next to this script.
"""
from pathlib import Path
import json
import re

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
RUN = ROOT / "data" / "2026-10-13_motor_identification" / "motor_identification_run.csv"

CPR = 20000.0
C_PER_U256 = CPR / (200 * 256)        # 0.390625 counts per 1/256 full step
DEG_PER_COUNT = 360.0 / CPR           # 0.018
UM_PER_COUNT = 2000.0 / CPR           # 0.1 um of stage travel
UM_PER_DEG = 2000.0 / 360.0           # 5.556
ELEC_U256 = 1024                      # one electrical cycle
REV_U256 = 51200
SETTLE_US = 50_000                    # settled window: last 50 ms of a dwell
CS_RIG, CS_STAGE = 9, 11              # IRUN codes: rig run (readback), stage runs (E2 log)


def load():
    d = pd.read_csv(RUN, comment="#", header=0, usecols=range(10))
    d = d[d["record_type"] == "D"]
    ends = []
    for line in RUN.open():
        if line.startswith("# ACTION_END"):
            kv = dict(re.findall(r"(\w+)=([^,\s]+)", line))
            ends.append({k: kv[k] for k in ("index", "tag", "command_u256", "encoder")})
    return d, ends


def dwells(d, action):
    """Settled mean, sample count and std per dwell, in command order."""
    a = d[d["action"] == action]
    cmd, enc, t = a["command_u256"].to_numpy(), a["encoder"].to_numpy(float), a["t_us"].to_numpy()
    cut = np.r_[0, np.flatnonzero(np.diff(cmd) != 0) + 1, len(cmd)]
    rows = []
    for i0, i1 in zip(cut[:-1], cut[1:]):
        tt = t[i0:i1]
        last = tt >= tt[-1] - SETTLE_US
        prev = (tt >= tt[-1] - 2 * SETTLE_US) & ~last
        z = enc[i0:i1]
        rows.append((cmd[i0], z[last].mean(), z[last].std(), last.sum(),
                     z[prev].mean() if prev.any() else np.nan, (tt[-1] - tt[0]) / 1e3))
    r = np.array(rows)
    return r[np.argsort(r[:, 0])]


def design(theta_rad, mech_orders):
    cols = [np.ones_like(theta_rad)]
    for k in mech_orders:
        cols += [np.cos(k * theta_rad), np.sin(k * theta_rad)]
    return np.column_stack(cols)


def lsq(A, y):
    coef, *_ = np.linalg.lstsq(A, y, rcond=None)
    res = y - A @ coef
    dof = len(y) - A.shape[1]
    cov = np.linalg.inv(A.T @ A) * (res @ res / dof)
    return coef, np.sqrt(np.diag(cov)), res


def amp(c, s, sc, ss):
    a = float(np.hypot(c, s))
    se = float(np.sqrt((c * sc) ** 2 + (s * ss) ** 2) / a) if a > 0 else float("nan")
    return a, se


def fold(cmd, y, period=ELEC_U256):
    ph = np.mod(cmd, period).astype(int)
    keys = np.unique(ph)
    return keys, np.array([y[ph == k].mean() for k in keys])


def main():
    d, ends = load()
    out = {"source": {"run": str(RUN.relative_to(ROOT)), "settled_window_ms": SETTLE_US / 1e3,
                      "counts_to_um": UM_PER_COUNT, "counts_to_deg": DEG_PER_COUNT}}

    # ------------------------------------------------------------ static map
    f, r = dwells(d, 15), dwells(d, 16)
    cmd, i, j = np.intersect1d(f[:, 0], r[:, 0], return_indices=True)
    ef = f[i, 1] - cmd * C_PER_U256          # error in counts, forward
    er = r[j, 1] - cmd * C_PER_U256          # reverse
    mean = 0.5 * (ef + er)
    theta = 2 * np.pi * cmd / REV_U256
    orders = [1, 2, 50, 100, 150, 200]
    coef, se, res = lsq(design(theta, orders), mean)
    harm = {}
    for n, k in enumerate(orders):
        a, s = amp(coef[1 + 2 * n], coef[2 + 2 * n], se[1 + 2 * n], se[2 + 2 * n])
        harm[k] = {"counts": a, "se_counts": s, "um": a * UM_PER_COUNT, "se_um": s * UM_PER_COUNT,
                   "deg": a * DEG_PER_COUNT,
                   "phase_deg": float(np.degrees(np.arctan2(coef[2 + 2 * n], coef[1 + 2 * n])) % 360)}
    ecc = design(theta, [1, 2])[:, 1:] @ coef[1:5]           # 1 and 2 per rev, no constant
    ef_c, er_c = ef - ecc, er - ecc
    mean_c = 0.5 * (ef_c + er_c)
    mean_c -= mean_c.mean()
    keys, ffold = fold(cmd, ef_c)
    _, rfold = fold(cmd, er_c)
    _, mfold = fold(cmd, 0.5 * (ef_c + er_c))
    mfold -= mfold.mean()
    hyst = 0.5 * (rfold - ffold)                              # reverse sits above forward
    # collapse: per-cycle deviation of the direction mean from the folded curve
    cyc = (cmd // ELEC_U256).astype(int)
    ph = np.mod(cmd, ELEC_U256).astype(int)
    mfold_full = dict(zip(keys, mfold))
    dev = (0.5 * (ef_c + er_c) - np.mean(0.5 * (ef_c + er_c))) - np.array([mfold_full[p] for p in ph])
    per_cycle_off = np.array([dev[cyc == c].mean() for c in np.unique(cyc)])
    per_cycle_rms = np.array([dev[cyc == c].std() for c in np.unique(cyc)])
    excursion = max(abs(mfold.max()), abs(mfold.min()))
    out["static_map"] = {
        "paired_positions": int(len(cmd)),
        "dwell_ms_median": float(np.median(np.r_[f[:, 5], r[:, 5]])),
        "samples_in_window_median": float(np.median(np.r_[f[:, 3], r[:, 3]])),
        "settling_last50_minus_prev50_counts": {
            "median_abs": float(np.nanmedian(np.abs(np.r_[f[:, 1] - f[:, 4], r[:, 1] - r[:, 4]]))),
            "p99_abs": float(np.nanpercentile(np.abs(np.r_[f[:, 1] - f[:, 4], r[:, 1] - r[:, 4]]), 99))},
        "harmonics_joint_fit": {str(k): v for k, v in harm.items()},
        "residual_rms_counts": float(res.std()),
        "eccentricity_1rev_deg": harm[1]["deg"], "eccentricity_1rev_um": harm[1]["um"],
        "eccentricity_2rev_um": harm[2]["um"],
        "static_folded_pp_um": float((mfold.max() - mfold.min()) * UM_PER_COUNT),
        "static_folded_rms_um": float(mfold.std() * UM_PER_COUNT),
        "static_folded_max_excursion_um": float(excursion * UM_PER_COUNT),
        "half_microstep_um": 0.3125,
        "hysteresis_half_um": {"mean": float(hyst.mean() * UM_PER_COUNT),
                               "std": float(hyst.std() * UM_PER_COUNT),
                               "min": float(hyst.min() * UM_PER_COUNT),
                               "max": float(hyst.max() * UM_PER_COUNT)},
        "collapse": {"per_cycle_offset_rms_um": float(per_cycle_off.std() * UM_PER_COUNT),
                     "per_cycle_offset_range_um": [float(per_cycle_off.min() * UM_PER_COUNT),
                                                   float(per_cycle_off.max() * UM_PER_COUNT)],
                     "per_cycle_scatter_rms_um_median": float(np.median(per_cycle_rms) * UM_PER_COUNT),
                     "per_cycle_offset_vs_cycle_corr": float(np.corrcoef(np.arange(len(per_cycle_off)),
                                                                          per_cycle_off)[0, 1])},
    }
    np.savez(HERE / "static_map_settled.npz", cmd=cmd, ef=ef, er=er, ecc=ecc, coef=coef,
             orders=np.array(orders), keys=keys, ffold=ffold, rfold=rfold, mfold=mfold)

    # ------------------------------------------------------------ current sweep
    levels = {}
    for req, (a_out, a_back) in {180: (18, 19), 270: (21, 22), 360: (24, 25)}.items():
        o, b = dwells(d, a_out), dwells(d, a_back)
        c, ii, jj = np.intersect1d(o[:, 0], b[:, 0], return_indices=True)
        th = 2 * np.pi * c / REV_U256
        e_ecc = design(th, [1, 2])[:, 1:] @ coef[1:5]
        eo = o[ii, 1] - c * C_PER_U256 - e_ecc
        eb = b[jj, 1] - c * C_PER_U256 - e_ecc
        # each direction folded over its own 256-step window (all 64 phases, 4 samples)
        ko, fo = fold(o[:, 0], o[:, 1] - o[:, 0] * C_PER_U256
                      - design(2 * np.pi * o[:, 0] / REV_U256, [1, 2])[:, 1:] @ coef[1:5])
        kb, fb = fold(b[:, 0], b[:, 1] - b[:, 0] * C_PER_U256
                      - design(2 * np.pi * b[:, 0] / REV_U256, [1, 2])[:, 1:] @ coef[1:5])
        st = 0.5 * (fo + fb); st -= st.mean()
        h = 0.5 * (fb - fo)
        phe = 2 * np.pi * ko / ELEC_U256
        A = design(phe, [1, 2, 3, 4])
        cf, sef, _ = lsq(A, st)
        hk = {}
        for n, k in enumerate([1, 2, 3, 4]):
            a_, s_ = amp(cf[1 + 2 * n], cf[2 + 2 * n], sef[1 + 2 * n], sef[2 + 2 * n])
            hk[str(k)] = {"um": a_ * UM_PER_COUNT, "se_um": s_ * UM_PER_COUNT,
                          "cos_um": cf[1 + 2 * n] * UM_PER_COUNT, "sin_um": cf[2 + 2 * n] * UM_PER_COUNT}
        cs = {180: 4, 270: 7, 360: 9}[req]
        levels[str(req)] = {"cs": cs, "realised_ma": (cs + 1) / 32 * 0.18 / (0.10 + 0.02) / np.sqrt(2) * 1e3,
                            "x": (CS_RIG + 1) / (cs + 1),
                            "harmonics": hk, "static_rms_um": float(st.std() * UM_PER_COUNT),
                            "static_pp_um": float((st.max() - st.min()) * UM_PER_COUNT),
                            "hysteresis_half_um": float(h.mean() * UM_PER_COUNT)}
    x_stage = (CS_RIG + 1) / (CS_STAGE + 1)
    scaled = {}
    xs = np.array([levels[k]["x"] for k in ("180", "270", "360")])
    for k in ["1", "2", "3", "4"]:
        res_k = {}
        for part in ("cos_um", "sin_um"):
            y = np.array([levels[l]["harmonics"][k][part] for l in ("180", "270", "360")])
            p = np.polyfit(xs, y, 1)                       # y = b x + a
            res_k[part] = {"a": p[1], "b": p[0], "at_stage": np.polyval(p, x_stage)}
        scaled[k] = {"um_at_stage": float(np.hypot(res_k["cos_um"]["at_stage"], res_k["sin_um"]["at_stage"])),
                     "electrical_um": float(np.hypot(res_k["cos_um"]["a"], res_k["sin_um"]["a"])),
                     "torque_um_at_331": float(np.hypot(res_k["cos_um"]["b"], res_k["sin_um"]["b"])),
                     "amps_um": [levels[l]["harmonics"][k]["um"] for l in ("180", "270", "360")]}
    hs = np.array([levels[l]["hysteresis_half_um"] for l in ("180", "270", "360")])
    h0 = float((xs @ hs) / (xs @ xs))                      # through the origin, h = h0 x
    out["current_sweep"] = {"levels": levels, "x_stage": x_stage,
                            "stage_current_ma": (CS_STAGE + 1) / 32 * 0.18 / 0.12 / np.sqrt(2) * 1e3,
                            "scaled_to_stage": scaled,
                            "hysteresis_through_origin_um_at_331": h0,
                            "hysteresis_at_stage_um": h0 * x_stage}

    # ------------------------------------------------------------ closure
    clos = [(int(e["index"]), e["tag"], int(e["encoder"]) - int(e["command_u256"]) * C_PER_U256)
            for e in ends if int(e["index"]) <= 16]
    out["closure_actions_0_16"] = {"max_abs_counts": float(max(abs(c[2]) for c in clos)),
                                   "per_action_counts": {f"{c[0]}_{c[1]}": c[2] for c in clos}}

    path = HERE / "c2_values.json"
    path.write_text(json.dumps(out, indent=1, default=float))
    print(json.dumps(out, indent=1, default=float))


if __name__ == "__main__":
    main()
