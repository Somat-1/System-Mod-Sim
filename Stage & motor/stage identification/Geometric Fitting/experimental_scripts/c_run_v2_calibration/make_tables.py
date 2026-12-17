#!/usr/bin/env python3
"""Command tables for calibration cycle 0 and the compensated check (sections 3-4).

    python make_tables.py                       # utable.csv + the firmware header
    python make_tables.py --model M.json --name ctable_v2
                                                # a compensated table from model M
    python make_tables.py --check FILE.csv      # re-run the checks on a table file

The ISO targets are the 24 E0 targets.  One line per stop, up pass P1..P24 then
down pass P24..P1:

    idx,target_id,dir,x_nominal_mm,step_nominal,step_corrected,corr_um,round_um

    x_corr = x_c - [g_hat(x_c) - a0] - (d/2) beta0        (thesis Eq. 5.2)
    step_corrected = round(x_corr / 0.625 um)
    corr_um  = x_corr - x_c                                 (continuous correction)
    round_um = step_corrected * 0.625 um - x_corr           (rounding remainder)

g_hat is evaluated at the nominal screw angle (from step_nominal), as in E5.
The model file has the format of geom_model_E5.json; model v2 is that file with
the refitted scale (and beta0) written in.  The uncompensated table has the
same format with step_corrected = step_nominal, so both modes run through the
same firmware code.

The upload CRC32 (zlib) covers every line of the file, header lines included,
each terminated by a single newline: exactly the bytes of the written file.
"""
from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import sys
import zlib
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
E5 = HERE.parent / "e5_compensated_validation"
TARGETS = HERE.parents[2] / ("Friction Identification/Preliminary/iso230-2/iso_rmt/sequence/"
                             "iso_rmt_targets.csv")
DEFAULT_MODEL = E5 / "model" / "geom_model_E5.json"
HEADER_FILE = HERE / "firmware" / "longterm_v1" / "cal_tables.h"
UPM = 1600                     # microsteps per mm at 1/16
STEP_UM = 1000.0 / UPM         # 0.625 um
OVERRUN_U = 3 * UPM
SOFT_MIN_U, SOFT_MAX_U = round(2.0 * UPM), round(120.695 * UPM)
MAX_CORR_UM = 10.0
COLUMNS = "idx,target_id,dir,x_nominal_mm,step_nominal,step_corrected,corr_um,round_um"

sys.path.insert(0, str(E5))
from e5_geometry import FrozenModel, theta_of  # noqa: E402


def e0_targets() -> list[int]:
    rows = TARGETS.read_text().splitlines()[1:]
    u = [int(r.split(",")[1]) for r in rows if r.strip()]
    assert len(u) == 24 and u == sorted(u), "E0 target list"
    return u


def stops(u: list[int]) -> list[tuple[int, int, int]]:
    """(target_id, dir, step_nominal) in execution order."""
    up = [(i + 1, 1, x) for i, x in enumerate(u)]
    down = [(i + 1, -1, u[i]) for i in range(len(u) - 1, -1, -1)]
    return up + down


def build(model: FrozenModel | None, name: str) -> tuple[list[str], dict]:
    u = e0_targets()
    rows, corr, rnd = [], [], []
    for idx, (tid, d, sn) in enumerate(stops(u), 1):
        x = sn / UPM
        if model is None:
            c_um, sc = 0.0, sn
        else:
            g = float(model.G_rel(np.array([x]), theta_of(np.array([sn])))[0])
            c_um = -g - d * model.beta0_um / 2.0
            sc = int(round((x * 1000.0 + c_um) / STEP_UM))
        r_um = sc * STEP_UM - (x * 1000.0 + c_um)
        corr.append(c_um); rnd.append(r_um)
        rows.append(f"{idx},{tid},{d},{x:.6f},{sn},{sc},{c_um:.4f},{r_um:.4f}")
    meta = {
        "model": "none" if model is None else model_path.name,
        "model_sha256": "none" if model is None else model.sha256,
        "kappa": "none" if model is None else f"{model.beta[1]:.6f}",
        "beta0": "none" if model is None else f"{model.beta0_um:.4f}",
        "kind": "U" if model is None else "C",
        "name": name,
        "created": dt.datetime.now().isoformat(timespec="seconds"),
    }
    head = [f"#{k}={v}" for k, v in meta.items()] + [COLUMNS]
    return head + rows, meta


def check(lines: list[str]) -> list[str]:
    """The host checks of section 3 (the firmware repeats them)."""
    errors = []
    data = [l for l in lines if l and not l.startswith("#") and not l.startswith("idx,")]
    rec = [l.split(",") for l in data]
    u = e0_targets()
    want = stops(u)
    if [(int(r[1]), int(r[2]), int(r[4])) for r in rec] != want:
        errors.append("stops are not the 24 E0 targets, up pass then down pass")
    sc = [int(r[5]) for r in rec]
    corr = [float(r[6]) for r in rec]
    rnd = [float(r[7]) for r in rec]
    if max(abs(c) for c in corr) > MAX_CORR_UM:
        errors.append(f"|corr| {max(abs(c) for c in corr):.3f} um > {MAX_CORR_UM}")
    if max(abs(r) for r in rnd) > STEP_UM / 2 + 1e-4:
        errors.append(f"rounding remainder {max(abs(r) for r in rnd):.4f} um > 0.3125")
    for r in rec:
        if abs((int(r[5]) - int(r[4])) * STEP_UM - float(r[6]) - float(r[7])) > 0.002:
            errors.append(f"line {r[0]}: step_corrected, corr_um and round_um disagree")
    up, down = sc[:24], sc[24:]
    if any(b <= a for a, b in zip(up, up[1:])):
        errors.append("up pass not strictly increasing")
    if any(b >= a for a, b in zip(down, down[1:])):
        errors.append("down pass not strictly decreasing")
    # the overrun points are nominal (u[0] - 3 mm, u[-1] + 3 mm), the same in both modes
    if min(sc) < SOFT_MIN_U or max(sc) > SOFT_MAX_U or \
       u[0] - OVERRUN_U < SOFT_MIN_U or u[-1] + OVERRUN_U > SOFT_MAX_U:
        errors.append("a corrected target or an overrun point outside the soft limits")
    return errors


def write(path: Path, lines: list[str]) -> tuple[int, str]:
    text = "".join(l + "\n" for l in lines)
    path.write_text(text, newline="\n")
    return zlib.crc32(text.encode()), hashlib.sha256(text.encode()).hexdigest()


def write_header(lines: list[str], crc: int) -> None:
    u = e0_targets()
    text = "".join(l + "\n" for l in lines)
    HEADER_FILE.write_text(
        "/* GENERATED by make_tables.py. Do not edit. */\n#pragma once\n#include <stdint.h>\n\n"
        f"constexpr uint8_t CFG_E0_COUNT = {len(u)};\n"
        f"constexpr int32_t CFG_E0_U[CFG_E0_COUNT] = {{{', '.join(map(str, u))}}};\n"
        f"constexpr uint32_t CFG_UTABLE_CRC32 = 0x{crc:08X}UL;\n"
        f"constexpr char CFG_UTABLE[] = R\"UTABLE({text})UTABLE\";\n", newline="\n")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", type=Path)
    ap.add_argument("--name", default=None)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--check", type=Path)
    a = ap.parse_args()
    if a.check:
        lines = a.check.read_text().splitlines()
        errs = check(lines)
        crc = zlib.crc32(a.check.read_bytes())
        print(f"{a.check.name}: {len(lines)} lines, crc32 0x{crc:08X}")
        print("\n".join(errs) if errs else "all checks pass")
        sys.exit(1 if errs else 0)
    model_path = a.model
    model = FrozenModel(model_path) if model_path else None
    name = a.name or ("utable" if model is None else model_path.stem.replace("geom_model_", "ctable_"))
    lines, meta = build(model, name)
    errs = check(lines)
    if errs:
        print("TABLE REJECTED:\n  " + "\n  ".join(errs))
        sys.exit(1)
    out = a.out or HERE / "sequence" / f"{name}.csv"
    crc, sha = write(out, lines)
    if model is None:
        write_header(lines, crc)
    corr = [float(l.split(",")[6]) for l in lines if l[0].isdigit()]
    print(f"{out.relative_to(HERE)}: {len(lines)} lines, crc32 0x{crc:08X}, "
          f"corr {min(corr):+.3f}..{max(corr):+.3f} um, model {meta['model_sha256'][:12]}")
    if model is not None:
        print(f"upload: python cal_control.py ... then in the command file: UPLOAD {out}")
