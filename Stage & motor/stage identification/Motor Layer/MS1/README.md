# MS1: the motor layer in the stage

One session of about an hour on the 2 mm lead stage, **flexure not installed**, to close the gaps in Appendix C.3.
It covers microstep staircases at 1/16, 1/64 and 1/256 at three electrical phases, a stroke ladder, creep after single steps and a current swap.
The specification is [motor_stage_test_instructions.md](motor_stage_test_instructions.md).
This folder holds the configured table and firmware; the session has not been run yet.

**Status, 10 Dec 2026:**
- Table built, and 38/38 checks pass on the written files.
- The firmware compiles warning-free against stub headers.
- Closed-loop simulation passes in 6 scenarios.
- Not yet compiled in the Arduino IDE (no toolchain on this machine). That compile is the first bench step.

## Files

| File | What it is |
|---|---|
| [ms1_config.json](ms1_config.json) | Every number the table is built from |
| [ms1_make_table.py](ms1_make_table.py) | Builds the table. Writes `sequence/` and the firmware header |
| [check_ms1_sequence.py](check_ms1_sequence.py) | Re-derives every check from the written files only (38 checks) |
| [sequence/ms1_command_table.csv](sequence/ms1_command_table.csv) | 1535 segments in execution order. Its SHA-256 is printed in the session header |
| [sequence/ms1_reads.csv](sequence/ms1_reads.csv) | The 1252 read windows the analysis will use: row, block, position, direction, phase, n, window |
| [sequence/ms1_summary.json](sequence/ms1_summary.json) | Counts, block and part durations, MSCNT at P1/P2/P3, hashes, check results |
| [firmware/ms1/ms1.ino](firmware/ms1/ms1.ino) | The sketch (ESP32-S3 + TMC2209) |
| [firmware/ms1/ms1_config.h](firmware/ms1/ms1_config.h) | Generated from the table. Do not edit |
| [test/run_tests.py](test/run_tests.py) | Strict compile plus closed-loop simulation (zig/wasm, no hardware). [test/sim_real.log](test/sim_real.log) is a simulated session log, which shows what a real log will look like |

Rebuild and recheck after any change to the config:

```
python ms1_make_table.py
python check_ms1_sequence.py
python test/run_tests.py        # needs: pip install ziglang wasmtime
```

## The session

All positions are in 1/256 counts (1 mm = 25600 counts).

| Position | Commanded position | Electrical phase (MSCNT) |
|---|---|---|
| P1 | 20 mm + 21 sixteenth-steps = 20.013125 mm | 344 or 696 |
| P2 | 60 mm | 8 |
| P3 | 100 mm + 43 sixteenth-steps = 100.026875 mm | 696 or 344 |

The MSCNT at P1 and P3 depends on which way DIR counts MSCNT. The three positions sample electrical phases 0, 1/3 and 2/3.

Each block time below includes the transit into the block:

| Part | Block | min | Reads | Content |
|---|---|---:|---:|---|
| 1 | S1 | 0.07 | – | Sync excursion: +1 mm, 1 s hold, back, 1 s hold, at P2 |
| 1 | R1 | 2.65 | 4 | 15 and 105 mm from below and from above. Transit at 1/256; 3 mm approach at 1/16 and 2 mm/s; 2.0 s settle, 0.5 s read, 0.3 s guard |
| 1 | D | 2.79 | 34 | P2, 1/256: −25 µm pre-move; 8 × (+1 step, 6.8 s); +25 µm; 8 × (+1 step, 6.8 s). Reads at 1.0–1.5 s and 6.3–6.8 s |
| 1 | L | 6.49 | 80 | P2, 1/256: strokes of 1…512 steps, after a reversal and in continuation, both directions. Read at 2.0–2.5 s |
| 1 | A_P2, B_P2, C_P2 | 9.87 | 361 | Staircases at P2 |
| – | HOLD | (operator) | – | Stage at P2. Change the TwinCAT capture, then press `n`. The watchdog is paused |
| 2 | S2 | 0.07 | – | Sync excursion |
| 2 | A_P1, B_P1, C_P1 | 10.54 | 361 | Staircases at P1 |
| 2 | R2 | 1.98 | 4 | As R1 |
| 2 | A_P3, B_P3, C_P3 | 9.95 | 361 | Staircases at P3 |
| 2 | E | 5.93 | 43 | P2: ±25 µm saturated reversals, 6.8 s dwells, 3 cycles per visit. CS 11/7/9/11/7/9 (398/265/331 mA), 10 s after each current write; then back to CS 11 |
| 2 | R3 | 2.65 | 4 | As R1 |
| | **Total** | **52.99** | 1252 | Part 1: 21.87 min; part 2: 31.12 min. Watchdog: 58.28 min of active time |

The staircases follow section 4 of the instruction file:
- **A (1/256):** per direction, a 25 µm pre-move against the direction, then 40 single steps after the reversal, then 25 µm in the direction, then 24 one-way steps.
- **B (1/64):** the same pattern with 20 + 20 steps.
- **C (1/16):** a +25 µm pre-move, then 72 steps up and 72 steps down.

All single steps are one pulse followed by 1.5 s; the analysis reads 1.0–1.5 s after the pulse. Every 25 µm saturating move is followed by 6.8 s.

**Time against the estimate in the instruction file:**
- The total is 53.0 min against about 54, so nothing is dropped.
- The R blocks take 2.0–2.7 min each, not 1, because their transits run at 1 mm/s.
- L takes 6.5 min, not 8.
- The drop order (B at P3, then B at P1, then the continuation half of L) is built in. It applies automatically if the plan exceeds 60 min.

## Where this differs from the instruction file, and why

1. **Which positions MRES changes at.**
   - **The instruction:** change MRES only at full-step positions, and abort unless MSCNT is at a full-step value after the change.
   - **Why it can't be followed literally:** at a coarse resolution the TMC2209 holds MSCNT at step/2 + k·step. The F0b_pt2 rerun log shows this: MSCNT went from 283 to 280 at 1/16, 284 at 1/32 and 282 at 1/64. As a result:
     - no MSCNT value lies on both the 1/16 and the 1/64 grids;
     - a full-step MSCNT (128 + 256k) is on neither of them;
     - the full-step positions of the homing frame sit at an arbitrary MSCNT (283 at 60 mm in the rerun).
   - **What the firmware does instead:** after centring, it shifts the frame once, by at most 20 µm, so that MSCNT = 8 at P2. That is the 1/16 grid point at the start of the electrical cycle.
   - **Where the table switches:** every switch to 1/16 is at P2 + 16k counts, which includes all R-block switches at whole millimetres. Every switch to 1/64 is at P2 + 2 + 4k counts. Both lie on the target grid whichever way DIR counts MSCNT.
   - **The resulting check:** a switch must leave MSCNT unchanged. Before and after must both equal the value predicted from the commanded position, on the new grid; anything else aborts. This is stricter than F0b_pt2, which accepted snaps of up to half a step.
2. **MSCNT is checked at the end of every segment.** It is compared against the predicted value, so a lost pulse aborts the run at the segment where it happened. MSCNT follows the STEP pulses, so this catches lost pulses in the driver; it cannot see mechanical slip. Slip shows up in the interferometer.
3. **Reading back IHOLD_IRUN.** The register is write-only on the TMC2209. Each current write is therefore checked two ways:
   - IFCNT must rise by exactly 1;
   - DRV_STATUS.CS_ACTUAL must equal the CS written (IHOLD = IRUN, so CS_ACTUAL equals it at rest and in motion).

   The same applies to TPOWERDOWN, TPWMTHRS, TCOOLTHRS and COOLCONF (IFCNT +1 each). GCONF, CHOPCONF and the IOIN version are read back and compared. The firmware refuses CS above 11.
4. **The ladder starts every stroke from the same point.**
   - **Before each stroke:** a positioning move, then the 25 µm saturating move to P2 (against the stroke for a reversal stroke, with it for a continuation stroke), then 6.8 s.
   - **The stroke:** read at 2.0–2.5 s, then 0.3 s guard.
   - **Why:** every stroke then starts at the same MSCNT, and the ladder does not drift through the electrical cycle.
5. **Block B starts 2 counts (78 nm) above P1, P2 and P3.** That puts its 1/64 switch on the 1/64 grid. Within B, the 25 µm saturating move runs at 1/256 ("pre-moves at 1/256"), with snap-free switches on either side.
6. **R blocks: 1/256 transits, 1/16 approaches, plus a guard.** The approaches are E5-style. A 0.3 s guard follows the 0.5 s read, as in F0b_pt2.
7. **E reverses between P2 and P2 + 25 µm.** After the last visit, the current returns to CS 11 with a 2 s wait before R3.
8. **Capacity.** The table has 1535 segments (instruction: about 1400), each single step a separate segment. The RAM records take 49 kB on the ESP32-S3, so the staircase segment type was not needed.
9. **Sync events.** S1 and S2 are a 1 mm excursion at the start of each part. Both interferometer recordings see it, and the firmware log times it.
10. **Dry run.** The dry run (`d`) is the full table with motion, without the interferometer, and the HOLD continues by itself after 10 s. It keeps the motor at 398 mA throughout, so it counts as warm-up.

## Before the session

1. **Flash.** In the Arduino IDE:
   - board ESP32-S3 with core 3.x (IDF 5 RMT TX API), TMCStepper library;
   - open `firmware/ms1/ms1.ino` (the header sits beside it) and compile.

   If the compile fails on a TMCStepper call, send me the message. The calls used are GCONF(uint32_t), CHOPCONF(uint32_t), IHOLD_IRUN(uint32_t), TPOWERDOWN, TPWMTHRS, TCOOLTHRS, COOLCONF, GSTAT, IFCNT, IOIN, PWMCONF, DRV_STATUS, MSCNT and MSCURACT.
2. **Log the serial port at 921600 baud from boot,** to a file, as for F0b_pt2. Keep the file for the whole day.
   - Single keys need no Enter.
   - Line commands (`:E`, `:I`, `:Q`) end with Enter.
   - Ctrl+C or `!` aborts a run.
3. **Boot lines to check:**
   - `# REGCHECK,writes_counted=7/7,...,pass=1`
   - `# READY,driver=1,rmt=1,energized=1,...`

   The motor is energized only after a passing register check. With a failing check it stays off, because the driver would otherwise run on its VREF current.
4. **Time since energizing** counts from boot. If the motor was energized under the previous firmware and the reflash cut it only briefly, type `:E <minutes>` to add the time before boot. Otherwise let the counter run. The real run refuses below 120 min (`f` overrides, and the override is logged).
5. **Dry run:** press `d`. It homes, aligns the phase and runs all 1535 segments (about 57 min including homing).
   - Check `# SEQ_DONE,...,complete=1` and `# DUMP_DONE`.
   - An MSCNT model error would abort it at the first MRES switch, on the bench rather than in the real session.
   - Send me the log if you want it checked before the real run.

## Running the session

1. Press `h`. It homes, centres and aligns. Check `# PHASE_ALIGN,...,mscnt_p2=8` (frame shift ≤ 20 µm).
2. **Signal quality.** Keys `1`, `2`, `3` move the stage to 15, 60 and 105 mm. Read the signal quality at each, then type, for example, `:Q 15mm=..% 60mm=..% 105mm=..%`.
3. **Isolation table:** type `:I active` or `:I passive`.
4. **Start the recordings:**
   - the IDS software export, with the ECU (air T, p, RH) and the motor probe, running continuously through both parts;
   - TwinCAT capture 1, at 1 kHz on the AquadB path.

   Note the PC clock time.
5. **Press `r`.** The firmware moves to P2 if needed and re-runs the register check. It prints the header: hashes, all registers, time since energizing, isolation state and the signal-quality note. Then it starts. The S1 excursion is the sync mark.
6. **At `# HOLD`,** after about 22 min:
   - stop TwinCAT capture 1;
   - start capture 2;
   - press `n`.

   Capture 2 needs about 32 min. S2 marks the start of part 2.
7. **At `# SEQ_DONE`,** wait for `# DUMP_DONE` (a few seconds), then stop capture 2 and the IDS export.

The firmware handles a fault in one of two ways:
- **Limit switch, soft limit or driver fault:** the motor is released.
- **Any other abort** (MSCNT, MRES, current readback, watchdog, Ctrl+C): the motor stays energized at CS 11, so the warm-up is kept. Press `h` before another run.

The log is dumped in every case.

## What to send back

- The full serial log, from boot to `# DUMP_DONE`.
- Both TwinCAT captures.
- The IDS export.
- Anything noted by hand.

Each `# SEG` line holds one segment with:
- row, block, type, MRES, side, part, arg, target;
- commanded steps and pulses emitted;
- MSCNT at start and end;
- start and end ms, and the last step edge in µs;
- DRV_STATUS, aux and flags (`# SEG_FORMAT` names the fields).

Processing follows section 6 of the instruction file.
