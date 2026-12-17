# Calibration cycle 0 and the compensated run with model v2

Instructions for the ESP32 + TMC2209 firmware and the host scripts. Goal: re-identify the scale term
of the geometric model at the current alignment, load the compensated command table into the
running controller without a reboot, and verify it with one compensated (C) ISO run before the
long-term measurement starts. Everything in this document runs on ONE homing, which is also the
homing of the long-term measurement.

## 0. Preconditions

- Axis 1 aligned for a flat signal-quality profile along the travel; axis 2 (frame) has a beam;
  card photos of the beam walk taken at logged carriage positions. Nothing is touched afterwards.
- IDS logger running (axes 1 and 2, ECU), motor probe logging, controller log to flash (and to
  serial while the PC is connected).
- Firmware = the long-term firmware (`longterm_v1`, see the second document) with `MODE=CAL`
  selected. Cycle 0 is part of that program, so the long run can start afterwards without a
  reboot.

## 1. Sequence on the controller (cycle 0)

| step | action | settings | approx. duration |
|---|---|---|---|
| 1 | HOME (motor-side switch first, fast approach, slow touches; opposite switch; soft limits 2 mm inside) | as in all E-sessions | 5 min |
| 2 | PARK at the datum 61.35 mm, approached from below via 58.35 mm | 2 mm/s, 40 mm/s^2 | 1 min |
| 3 | RUN-IN, motor on | 10 <-> 110 mm at 3 mm/s, 40 mm/s^2, 120 min | 120 min |
| 4 | ISO U run 1 | nominal table, section 3 | 6 min |
| 5 | ISO U run 2 | nominal table | 6 min |
| 6 | Blocks A, B, A, B | as nights 2-3 (15/40/80/105 mm, both directions, datum; 8 s dwell) | 16 min |
| 7 | PARK, motor off, state `WAIT_TABLE` | log EV CAL_DONE | until the upload |

In `WAIT_TABLE` the controller keeps its step count and MSCNT, accepts the table upload (section 4)
and the commands `CHECK` and `START_LONGTERM`. It never re-homes on its own.

## 2. Host: fit model v2 (offline, about 30 min)

Inputs: IDS trace, controller log (LOGDUMP), frozen model `geom_model_E5.json`.

1. Match the ISO stops of U runs 1-2 to the trace (reuse the stop-matching code of the night
   analyses). Window: last 0.5 s of a 2.5 s dwell (2.0 s settle + 0.5 s record), as in E5.
2. Direction average per target, y_i = (e_up + e_down)/2, mean over the two runs.
3. Fit the frozen model with its shape fixed (spline, harmonics, curvature unchanged) and only two
   free parameters: offset a0 and scale kappa (the E5 "shape fixed, offset and slope free" fit).
   kappa_v2 = kappa_E2 + delta_kappa. Report delta_kappa with its SE.
4. Acceptance of the shape (all must hold, otherwise go to step 6):
   - residual rms of y_i after the fit <= 0.55 um over 5-110 mm (E5 replay: 0.54 um);
   - no screw-periodic structure: a fit of the first two screw harmonics to the residual against
     the screw angle gives amplitudes < 0.25 um;
   - the slope blocks agree with delta_kappa within 3 nm/mm (blocks are relative to E2 as dk).
5. Reversal: mean B of the two U runs over 5-110 mm. Keep beta0 = -1.757 um unless
   |B_mean - beta0| > 0.2 um; then set beta0_v2 = B_mean and log it.
6. If the shape check fails (periodic residual): the homing registration has shifted the screw
   angle. Add two dense windows (E1 design, 101 targets at 0.12 mm over 12 mm, near 15 and 105 mm,
   about 20 min each) via the command `DENSE <center_mm>`, fit a common angle shift d_theta of the
   harmonic terms, apply it, and refit kappa. Report d_theta in degrees and um of travel.
7. Write `geom_model_v2.json` (E2 shape, kappa_v2, beta0, d_theta if any, provenance and hash).

## 3. Host: generate the command tables

ISO targets: the 24 E0 targets (5.0-117.5 mm). Approach as E0/E5: upward pass P1..P24, overrun
3 mm, downward pass P24..P1, overrun 3 mm.

For each target x_c and direction d (+1 up, -1 down), as in Eq. (5.2) of the thesis:

    x_corr = x_c - [g_hat_v2(x_c) - a0] - (d/2) * beta0
    step   = round(x_corr / 0.625 um)          (1/16 microstepping, 3200 microsteps/rev)

- g_hat_v2 is evaluated at the nominal screw angle of x_c (from the nominal step count).
- Table file `ctable_v2.csv`, one line per stop:
  `idx,target_id,dir,x_nominal_mm,step_nominal,step_corrected,corr_um,round_um`
- Header lines: `#model=geom_model_v2.json`, `#model_sha256=...`, `#kappa=...`, `#beta0=...`,
  `#created=...`. The uncompensated table is the same file format with step_corrected =
  step_nominal (`utable.csv`), so both modes run through identical code.
- Host checks before upload: |corr| <= 10 um at every stop; corrected targets inside the soft
  limits; rounding remainder <= 0.3125 um; the up pass strictly increasing and the down pass
  strictly decreasing in step count.

## 4. Upload to the running controller (no reboot)

Serial protocol (the controller is in `WAIT_TABLE`, motor off):

    TABLE BEGIN <name> <n_lines> <crc32>
    <n_lines lines of the CSV, header lines included>
    TABLE END

Firmware:
- Writes to `/tables/<name>.tmp` in LittleFS; on `TABLE END` checks the line count and CRC32,
  parses every line, repeats the host checks (bounds, monotonic passes, |corr| <= 10 um), then
  renames to `/tables/<name>.csv`. Prints `TABLE_OK <name> <crc32> <model_sha256>` or
  `TABLE_ERR <reason>`.
- `TABLE ACTIVATE <name>` selects the table for the C runs; it is stored in NVS so that the long
  run uses it. `TABLE INFO` prints the active table, its CRC and model hash.
- No reboot, no re-homing at any point. Step count and MSCNT are printed before and after the
  upload to show they are unchanged.

## 5. The compensated check run

The stage has cooled while the fit was done, so it is re-warmed first. The run-in saturates the
slope within about 30 min (night 2), so 45 min are enough.

Command `CHECK` executes:

| step | action |
|---|---|
| 1 | motor on, RUN-IN 10 <-> 110 mm at 3 mm/s for 45 min |
| 2 | ISO C run (active table) |
| 3 | ISO U run (utable) |
| 4 | one block (A) |
| 5 | PARK, motor off, back to `WAIT_TABLE` |

ISO run details (both modes): 2.0 mm/s, 40 mm/s^2, dwell 2.5 s at every stop (2.0 s settle +
0.5 s record, as E5, so the results compare with Table 5.1), 3 mm overruns at the ends. Every stop
is logged:

    STOP,<ms>,<cycle>,<run_id>,<mode U|C>,<pass up|down>,<target_id>,<step_cmd>,<step_count>,<MSCNT>,<arrive_ms>,<leave_ms>

and every run: `EV RUN_BEGIN <run_id> <mode> <table_name> <crc32>` / `EV RUN_END`.

## 6. Acceptance of the check (host, about 10 min)

| quantity | expected | limit |
|---|---|---|
| direction-averaged rms of C, 5-110 mm | 0.4-0.5 um | <= 0.60 um |
| remaining slope of C along the travel | about 0 | within +-3 nm/mm |
| mean reversal of C | about 0 | within +-0.3 um |
| executed shift C - U against the commanded correction | slope 1.00 | 0.95-1.05, scatter <= 0.25 um |
| step_count of each stop equal to the table | always | no exception |

If all hold: send `START_LONGTERM` (second document). If the slope limit fails, refit kappa with
the C-U pair included; if the rms or the executed shift fails, stop and inspect before the long run.

## 7. Why these choices

- Only the scale is refitted because the shape of the error (harmonics, lead variation, curvature)
  and the reversal carried over between E2 and E3 and across the realignment, while the scale moved
  with the alignment by about 23 nm/mm.
- The calibration follows the same 2 h run-in as every cycle of the long run, because the C runs
  of the long run always follow that warm-up and the scale depends on the thermal state.
- The table lives in flash and is replaced over serial because a reboot loses the step count and
  forces a re-homing, which can shift the screw-angle registration of the model.
- The 2.5 s dwell of the ISO runs repeats E5, so the long-run results compare with the validation
  in the thesis.
