# Short calibration for model v2 (recorded parts under 1 h)

Replaces sections 1 and 5 of `C_run_v2_calibration.md`. The warm-up is done beforehand with the
`WARMUP` command, so the recorded sequences only contain the measurements. Everything still runs on
ONE homing, which must also be the homing of the long-term run.

## 0. One condition before starting tonight

`START_LONGTERM` must exist in the firmware build you calibrate with (the current build refuses it).
Flashing a new build afterwards reboots the ESP32, loses the step count and forces a new homing.
A new homing can shift the screw-angle registration that the v2 table is computed for, so the
calibration would no longer apply exactly. If the long-term program is not ready yet, calibrate
on the day the long run starts, with the final build.

## 1. Timeline

| step | command | motor | recorded | duration |
|---|---|---|---|---|
| 1 | `HOME`, then `CENTRE` | on | no | 6 min |
| 2 | `WARMUP 45` (10 <-> 110 mm at 3 mm/s) | on | no | 45 min |
| 3 | `CAL 0` (no run-in, starts right after the warm-up) | on | recording 1 | 18 min |
| 4 | `WARMUP 40` while the host fits v2 (pass A) | on | no | up to 40 min |
| 5 | `STOP`, table upload, `TABLE ACTIVATE ctable_v2` | off (WAIT_TABLE) | no | 2 min |
| 6 | `CHECK 0` (no run-in) | on | recording 2 | 13 min |
| 7 | pass B on the host; if accepted: `START_LONGTERM` | off | - | 10 min |

Recordings 1 and 2 are each well under the 60 min window. The warm-ups need no recording; record
them anyway if the logger can run continuously.

Why 45 min of warm-up: the slope settles within about 30 min of run-in (night 2: blocks after 30,
60 and 90 min agree within the block noise). 45 min leaves a margin. Running `WARMUP` during the fit
keeps the stage in the same state for the check, because it would otherwise cool with a time
constant of about 40-80 min.

## 2. CAL 0 (recording 1, about 18 min)

Sequence, starting within 30 s of the end of `WARMUP` (motor stays on):

1. ISO U run 1: the 24 E0 targets, up pass P1..P24 from 3 mm below P1, down pass P24..P1 from 3 mm
   above P24. 2.0 mm/s, 40 mm/s^2, 2.5 s dwell per stop (2.0 s settle + 0.5 s record). About 4 min.
2. ISO U run 2: identical. About 4 min.
3. Block A, then block B (15/40/80/105 mm, both directions, datum 61.35 mm from below, 8 s dwell).
   About 8 min.
4. PARK at the datum (from below), `EV CAL_DONE`, state WAIT_TABLE. Motor stays on until the next
   command.

Start recording 1 before `CAL 0`, stop it after `CAL_DONE`. Then `LOGDUMP` the CAL part.

Firmware change: `CAL <runin_min>`, with 0 allowed (no run-in); if the stage is already homed, the
homing is reused.

## 3. Fit during the second warm-up

- Immediately after `CAL_DONE`: send `WARMUP 40` (allowed in WAIT_TABLE; returns to WAIT_TABLE).
- Run pass A of `Calibration_v2_processing.md` (A1-A8) on recording 1. The fit itself is short;
  most of the time goes to stop matching and the checks.
- If the shape check (A5) fails: stop here. The dense windows (`DENSE 15`, `DENSE 105`, about 10 min
  each) go into a separate recording, after which the fit is repeated. The long run then starts
  later.
- When the tables are built and checked: `STOP` (ends the warm-up at the next pass end and parks),
  then the upload (A9). Note step_count and MSCNT before and after.

## 4. CHECK 0 (recording 2, about 13 min)

Start recording 2, then `CHECK 0` within 2 min of the `STOP`:

1. ISO C run (active table `ctable_v2`). About 4 min.
2. ISO U run (`utable`). About 4 min.
3. Block A. About 4 min.
4. PARK, motor off, back to WAIT_TABLE.

Stop recording 2, `LOGDUMP` the CHECK part, run pass B (B1-B3). The acceptance limits are unchanged
(C rms <= 0.60 um, remaining slope within +-3 nm/mm, mean reversal within +-0.3 um, executed shift
slope 0.95-1.05).

Firmware change: `CHECK <runin_min>`, with 0 allowed.

## 5. If time runs short

The C run of the first long-term cycle repeats this check under the same conditions (after the
2 h run-in). If you cannot do `CHECK` tonight, upload the table, apply pass B to the first cycle's
C and U runs the next morning, and `ABORT` the long run if a limit fails. This costs at most one
cycle of compensated data, but the check then comes after the run has started.

## 6. Summary of the firmware changes

| command | change |
|---|---|
| `CAL <runin_min>` | run-in length as a parameter, 0 = none; reuse the existing homing |
| `CHECK <runin_min>` | the same |
| `WARMUP <min>` | allowed in READY and WAIT_TABLE; `STOP` ends it at the next pass end and parks |
| `START_LONGTERM` | must be in the same build (section 0) |
