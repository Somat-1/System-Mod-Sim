# Scale-tracking campaign

The ESP32 runs a stored schedule of nightly runs on its own. Each run:

1. Energizes the stage at the datum.
2. Warms up, holding or running in.
3. Measures the 15/105 mm slope in blocks on a fixed time grid.
4. Parks and de-energizes.

Outside a run the driver is always off.

The PC logger runs next to the IDS logger. It keeps the ESP32 clock set and writes hourly log files. It also recovers lines that a disconnect would otherwise lose.

| File | |
|---|---|
| `firmware/scale_tracking/scale_tracking.ino` | sketch stub (the Arduino IDE needs it); see `scale_tracking_fw.cpp` |
| `firmware/scale_tracking/scale_tracking_fw.cpp` | all firmware code, `setup()` and `loop()` included |
| `pc/scale_logger.py` | PC logger (pyserial) |
| `test/` | offline checks: strict compile, closed-loop simulation, logger protocol test |

## Base

The base is the E5 firmware, the geometric sessions' code (`stage identification/Geometric Fitting/experimental_scripts/e5_compensated_validation`). No hold-mode version exists in this repo, in System-Mod-Sim, or on any branch. From E5 it keeps:
- the same pins;
- 1/16 microstepping, 2 mm/s, 40 mm/s²;
- 400 mA, with run current equal to hold current;
- SpreadCycle, with CoolStep off;
- the same register writes and readback;
- the same RMT trapezoid;
- the same homing: the motor-side switch first, a fast approach and three slow touches, then the opposite switch, with soft limits 2 mm inside.

If the hold-mode firmware you mean differs, for example in pins or STAT columns, send it and the differences can be carried over.

## Flashing

Use the Arduino IDE (or arduino-cli) with the arduino-esp32 core 3.x, the same core as E5 (the sketch uses `driver/rmt_tx.h`). The only library needed is TMCStepper.

Board settings:

| Setting | Value |
|---|---|
| Board | ESP32S3 Dev Module |
| USB CDC On Boot | Enabled |
| USB Mode | Hardware CDC and JTAG |
| PSRAM | OPI PSRAM for an N8R8/N16R8 module, QSPI for an N8R2, Disabled without PSRAM |

PSRAM only sets how long the log survives a PC outage (see Buffering).

## Operator checklist

1. Flash the board and connect its USB port to the IDS PC.
2. Start the logger and leave it running for the whole campaign:
   `python pc/scale_logger.py --port COM5 --outdir D:\scale_tracking_logs`
   It sets the ESP32 clock at once. Commands can be typed into its console, or written into `<outdir>\inbox.txt`, one command per line. Ctrl+C stops the logger only.
3. `SCHED`: check the run and the campaign dates. The default campaign is tomorrow plus 3 days, fixed at `ARM`. Set the dates explicitly if needed, for example `CAMPAIGN 2026-12-09 3`.
4. Optional bench test, about 6 min: `HOME`, then `RUNNOW 1 0 0 5 5`. This energizes the motor, waits 60 s, runs one block, parks, waits 60 s and switches off.
5. `HOME` (about 4–5 min). The stage homes, parks at 61.35 mm from below and de-energizes.
6. `ARM`.
7. Check `<outdir>\heartbeat.txt` remotely. It shows the last line, its age and the counters.
8. To stop:
   - `DISARM` cancels further runs; a run already in progress finishes.
   - `ABORT` stops the current run: it finishes the current move, parks, de-energizes and disarms.

## A run (default `RUN 1 03:00 120 HOLD 15 390 15`)

| Local time | |
|---|---|
| 03:00:00 | `RUN_START`, driver on at the datum (`MOTOR_ON` with MSCNT before/after), 60 s wait (detent jump, start of heating) |
| 03:01 | block 0, the cold reference (slot t_start + 0, run once the 60 s wait ends) |
| 03:15 … 04:45 | blocks every 15 min, phase W (warm-up), holding at the datum in between |
| 05:00 | `WARMUP_END`; blocks 05:00 … 11:15, phase M, parked and energized in between (`PARKED_ON`) |
| 11:30 | park (already parked from below), 60 s, driver off (`MOTOR_OFF` with MSCNT), `RUN_END` |

The run has 34 blocks per night: 8 in the warm-up and 26 in the measurement phase.

Block k starts at t_start + k × interval, so the grid is the same every night. A block starts only if its slot falls before the end of its phase. If a block runs so late that the next slot is already due, it is skipped and logged as `BLOCK_SKIPPED`.

RUNIN warm-up traverses 20 ↔ 100 mm at 2 mm/s. When a block is due, the traverse decelerates normally, the block runs, and the traverse resumes from the datum.

## A block (about 171 s)

| Stop | Target | Direction | Via | Target, µsteps | Via, µsteps |
|---|---|---|---|---|---|
| S1 | 15.000 mm | up | 12.000 | 24000 | 19200 |
| S2 | 105.000 mm | up | 102.000 | 168000 | 163200 |
| S3 | 105.000 mm | down | 108.000 | 168000 | 172800 |
| S4 | 15.000 mm | down | 18.000 | 24000 | 28800 |
| S5 | 15.000 mm | up | 12.000 | 24000 | 19200 |
| datum | 61.350 mm | up | 58.350 | 98160 | 93360 |

How each stop runs:
- Every target is reached as a 3 mm move in its own direction.
- A stop is a 2.0 s settle from arrival, then a 3.0 s record window. The IDS records continuously.
- MSCNT and DRV_STATUS are read once on arrival.
- The step counts never change. All targets and via points are multiples of 64 µsteps from the origin.

`EXTRA ON` adds 40 and 80 mm, up and down, for curvature.

## Commands

| Command | |
|---|---|
| `SETTIME <unix_s[.mmm]> [utc_offset_min]` | set the clock (the logger sends it with the PC's UTC offset); prints the clock offset |
| `HELLO [boot last_seq tag]` | logger handshake: re-send what the logger is missing |
| `STATUS`, `SCHED`, `HELP` | state; schedule and next run; command list |
| `RUN <id> <HH:MM> <warmup_min> <HOLD\|RUNIN> <warmup_block_every_min> <measure_min> <block_every_min>` | add or replace a daily run (ids 1–8; overlaps are refused; intervals 0 or ≥ 4 min) |
| `DELRUN <id>`, `SCHEDRESET` | delete a run; restore the default run |
| `CAMPAIGN <YYYY-MM-DD> <n_days>` | campaign dates |
| `EXTRA ON\|OFF` | extra 40/80 mm stops |
| `HOME` | home, park at the datum from below, de-energize, position valid |
| `ARM`, `DISARM` | campaign on or off (ARM needs a valid time and a valid position) |
| `RUNNOW <id> [warmup_min wb_every measure_min b_every]` | run now (test); optional shorter durations |
| `ABORT` (or Ctrl+C in a raw terminal) | finish the current move, park, de-energize, DISARM |
| `CLEARFAULT` | leave FAULT; the next run rehomes |

The schedule, the campaign, ARM, EXTRA and the UTC offset are stored in NVS and survive a reboot. After a boot the stage never moves on its own. It waits for SETTIME, and an armed campaign then continues; the next run rehomes first, printing `REHOMED`.

## Line format

Every line from the ESP32 has this form:

```
<wall_ms>,<boot>,<seq>,<TYPE>,<fields...>
```

| Field | Meaning |
|---|---|
| `wall_ms` | ESP32 epoch time in ms (UTC). It is negative before the first SETTIME: minus the ms since boot. |
| `boot` | boot counter, kept in NVS |
| `seq` | line number within the boot |

The PC logger writes `pc_time,<that line>` into `<prefix>_YYYY-MM-DD_HH.csv`. Its own notes appear as `pc_time,PC,...`.

| Type | Fields |
|---|---|
| `STOP` | block_no, run_id, stop_id, target_mm, dir, step_count, MSCNT, settle_start_ms, record_start_ms, record_end_ms, run_date, phase (W/M), mscnt_err, drv_status |
| `STAT` | enabled, step_count, MSCNT, CS_ACTUAL, stst, otpw, ot, GSTAT, uv_cp, state, pos_valid, armed, drv_status — every 60 s while energized, every 10 min while off |
| `EV` | name, then key=value pairs |
| `CMD`, `OK`, `ERR`, `INFO`, `SCHED`, `STATUS`, `HELP`, `COLS` | echo of a command, replies, column definitions (at boot) |

EV names:
- **Lifecycle:** BOOT, SETTINGS, DRIVER_CONFIG, READY, SETTIME, STATE (every state change), ARM, DISARM.
- **Runs:** RUN_START, RUN_END, RUN_SKIPPED, MOTOR_ON, MOTOR_OFF, WARMUP_END, BLOCK_START, BLOCK_END, BLOCK_SKIPPED.
- **Homing:** HOME_END, HOMED, PARKED, HOME_FAIL, REHOMED.
- **Faults and warnings:** FAULT, FAULT_CLEARED, ABORT, DRIVER_RESET, WARN_CURRENT, CURRENT_OK, WARN_TEMP, WARN_TEMP_CLEARED, WARN_MSCNT, POSITION_INVALID, SWITCH_WHILE_OFF.
- **Housekeeping:** TIME_STALE, LOG_OVERRUN, CMD_DROPPED, CAMPAIGN_END.

The states are IDLE_OFF, HOMING, WARMUP, MEASURE, PARKED_ON and FAULT.

## Buffering: why memory cannot overflow

All lines go into one fixed-size ring in RAM, allocated once at boot. There is no heap growth after that.
- **Ring size:** 2 MB with PSRAM, otherwise 128 kB internal.
- **When full:** the oldest lines are dropped.
- **Draining:** the ring drains to USB only as fast as the driver accepts, so a missing PC never blocks the firmware.
- **During motion:** nothing is printed and the driver is never polled over UART. Commands that arrive during a move wait until it ends (at most 45 s); SETTIME keeps its arrival time.
- **Replay:** on every (re)connect the logger sends `HELLO <boot> <last_seq> <tag>`. The ESP32 answers `#REPLAY,boot=…,from=…` and re-sends from the logger's last line onward. The logger de-duplicates by (boot, seq), writes the lines in order, and notes a `GAP` only for lines the ring no longer holds.

The simulated default schedule logs 910 lines (74 kB) per day, or about 82 kB with the hourly SETTIME lines. A PC outage is therefore bridged for:
- about 1.6 days with the 128 kB internal ring;
- about 4 weeks with the 2 MB PSRAM ring.

## Checks

| Condition | Action |
|---|---|
| GSTAT reset / uv_cp after a move | rewrite config, FAULT, position invalid |
| GSTAT reset / uv_cp at standstill | rewrite config, log `DRIVER_RESET`, continue (MSCNT before/after logged) |
| driver reset while off, MSCNT changed | `POSITION_INVALID`, the next run rehomes |
| GSTAT drv_err, DRV_STATUS ot or a short | FAULT |
| otpw | `WARN_TEMP` |
| CS_ACTUAL ≠ IRUN while enabled (11 at 400 mA) | `WARN_CURRENT` |
| end switch during a move or at rest while energized | FAULT |
| end switch while off | `SWITCH_WHILE_OFF`, position invalid |
| MSCNT at a stop ≠ value expected from the homing reference | `WARN_MSCNT`; `mscnt_err` in the STOP line (one lost pulse = 16) |
| run due without valid time, in FAULT, or while busy | `RUN_SKIPPED` with the reason |

FAULT de-energizes the driver and keeps logging. Nothing moves until `CLEARFAULT`.

## Choices made where the spec left room

1. Block 0 runs in slot t_start + 0, just after the 60 s motor-on wait, as a cold reference.
2. SETTIME takes an optional UTC offset because the schedule is in local time. The logger sends the PC's offset every hour, which picks up DST changes.
3. HOMING is an extra state, used for HOME and for a rehome.
4. In STOP and STAT lines the wall time is the line prefix, as on every line. Fields are appended after the spec's: run_date, phase, mscnt_err and drv_status on STOP; state, pos_valid, armed and drv_status on STAT.
5. MSCNT is cross-checked against the step count at every stop and at every run start. A mismatch at a run start triggers a rehome.
6. Any FAULT invalidates the position. ABORT de-energizes without the 60 s wait. DISARM does not stop a run in progress.
7. The datum, 61.35 mm (98160 µsteps), is on a full step but not on the 64-µstep grid. That is fine for parking; the targets are on the grid.

## Offline test

`pip install ziglang wasmtime pyserial`, then `python test/run_tests.py`. It runs three checks:
- a strict compile of the firmware against stub headers;
- a closed-loop simulation of the real firmware code (virtual stage with switches, fake clock), run as WebAssembly;
- a protocol test of the logger.

Things only the bench can show:
- whether the real APIs match the stubs (the Arduino compile checks this);
- that `HOMED` and `PARKED` appear with `mscnt_sign=±1` and no `WARN_MSCNT`;
- that STAT shows CS_ACTUAL = 11 while energized;
- that one `RUNNOW 1 0 0 5 5` block looks right in the IDS record.
