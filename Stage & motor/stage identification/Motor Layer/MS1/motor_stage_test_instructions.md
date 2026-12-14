# Stage microstep test (motor layer in the stage): instructions for the workspace agent

Purpose: close the gaps in Appendix C.3 ("The motor layer in the stage") with one session of about one hour on the 2 mm lead stage, before the flexure is installed.

Naming: call this experiment **MS1** (motor layer, stage). Do not use the E or F prefixes. The F prefix is reserved for the friction experiments that will be configured with the flexure.

The agent configures the segment table and firmware, compiles and checks it. The user runs the session and returns the data. The agent then processes it and reports the results listed in section 6.

---

## 1. What the session must answer

| Question (C.3) | Gap in existing data | Block |
|---|---|---|
| How closely does the carriage follow commanded microsteps at 1/16, 1/64 and 1/256, one-way and directly after a reversal? | Only 1/256 exists on the stage, at one position (60 mm); no single steps at 1/16 or 1/64 | A, B, C |
| How does executed travel grow with stroke size at 1/256 after a reversal, and where does the reversal loss saturate (distance)? | Ladder exists at 60 mm only; position dependence unknown | L |
| Is an electrical-cycle pattern (orders 1-4 per 40 um) visible on the stage, and does it match the rig scaled to 398 mA (order 2 about 0.11 um, order 4 about 0.05 um)? | Only the B3 bound from E5 (detection limit about 0.2 um) | C |
| What share of the reversal loss is the motor's own lag? | Not separable with existing data | E |
| Is the dwell long enough after single steps (creep)? | Creep measured only after long moves | D |

Single 1/256 steps sit close to the measurement floor (39 nm commanded; about 3 nm arrives directly after a reversal, against a minimum resolvable step of about 2 nm). The analysis therefore uses accumulated travel over a staircase and stroke sizes at 1/256, not individual 1/256 steps.

---

## 2. Conditions

- **Stage:** 2 mm lead stage as used in E1-E5, flexure NOT installed. Nothing realigned since the last runs; note the signal quality at 15, 60 and 105 mm before starting.
- **Firmware family:** the friction/campaign firmware (RMT step generation, sequence compiled in, RAM log dumped after the run). Reflash it (the ESP32 currently runs the scale-tracking firmware).
- **Driver:** CS 11 (398 mA RMS), IHOLD = IRUN, TPOWERDOWN = 0, IHOLDDELAY = 0, SpreadCycle (en_spreadCycle = 1, TPWMTHRS = 0), intpol = 0, I_scale_analog = 0, R_sense 0.10 ohm, vsense = 1. Read back all registers at start and print them; abort if any differs.
- **Motor state:** energized at 398 mA for at least 2 h before the first measurement block (warm-up: the scale settles within about 2 nm/mm after 1.5-2 h). If the motor stays energized after the scale-tracking or drift runs, keep it on and do not power-cycle. Log the time since energizing.
- **Metrology:** record through the TwinCAT/AquadB path at 1 kHz (the E-session path, floor about 0.5 nm at 0.5 s). In parallel, run the IDS software export with the ECU (air T, p, RH) and the motor probe, for temperature context. Mark the run start in both logs (sync event).
- **Recording limit:** TwinCAT records at most 60 min. Either split the table into two parts with a short hold in between (part 1: R1, D, L, A/B/C at P2; part 2: P1, P3, E, R3), or chain two TwinCAT captures with an overlap during a hold.
- **Isolation table:** note its state (active or passive) in the session header.
- **Homing:** once at the start, as in E5. No re-homing during the session.

---

## 3. Positions and microstep grid

- P1 = 20 mm, P2 = 60 mm, P3 = 100 mm.
- P2 on the electrical grid (phase 0, a multiple of 64 sixteenth-steps).
- P1 and P3 offset by +21 and +43 sixteenth-steps (about 1/3 and 2/3 of an electrical cycle), so that the single-step blocks sample three electrical phases.
- Change the microstep resolution only at positions that are multiples of 16 sixteenth-steps (full-step positions), as the existing firmware already does. Log MSCNT before and after every resolution change.
- All transits and pre-moves at 1/256 and 25.6 kHz (1 mm/s), as in the earlier campaign.

---

## 4. Blocks

Common settings:
- **Single step:** one pulse, then a 1.5 s dwell; the read window is the mean over 1.0-1.5 s after the pulse.
- **Saturating pre-move:** 25 um (well past the 7.5 um at which the reversal loss reaches 90 % of saturation), then a 6.8 s dwell (creep after long moves has dropped to about 3 nm/s by then).
- **Log per segment:** start and end time, MSCNT at start and end, DRV_STATUS, commanded step count.

| Block | Where | MRES | Sequence | Answers |
|---|---|---|---|---|
| R1 | 15 and 105 mm | 1/16 | E5-style reference: each position approached once from below and once from above over 3 mm, 2 s settle, 0.5 s read | Scale and offset of the session (two-point), drift anchor |
| D Creep after single steps | P2 | 1/256 | Pre-move -25 um, then reverse: 8 x (+1 step, 6.8 s dwell); then +25 um saturating; 8 x (+1 step, 6.8 s dwell) | Whether 1.5 s dwells are enough after a single step (creep from the 1.0-1.5 s window to 6.8 s) |
| L Stroke ladder | P2 | 1/256 | After a saturating pre-move in the opposite direction, settled strokes of 1, 2, 4, 8, 16, 32, 64, 128, 256 and 512 steps (39 nm to 20 um), each followed by a saturating move back in the opposite direction (25 um) and a 6.8 s dwell; then the same strokes in continuation (same direction as the pre-move). Both directions. Read 2.0-2.5 s after each stroke | Executed travel against stroke after a reversal and in continuation; the saturation distance |
| A 1/256 staircase | P2, P1, P3 | 1/256 | Per direction: saturating pre-move in the opposite direction; 40 single steps after the reversal (1.56 um in total); 25 um saturating move in the same direction; 24 single steps one-way. Both directions | Accumulated travel per step after a reversal and one-way, at three positions and phases |
| B 1/64 staircase | P2, P1, P3 | 1/64 | Same pattern: 20 single steps after the reversal (3.1 um), 25 um saturating, 20 single steps one-way. Both directions | Same at 156 nm per step |
| C 1/16 staircase | P2, P1, P3 | 1/16 | Saturating pre-move +25 um; 72 x +1/16 (45 um, 1.1 electrical cycles, one-way); then 72 x -1/16 (the first steps fall in the reversal transient, the rest are one-way) | Single 625 nm steps on the stage; the 1/16 reversal transient; in-stage electrical-cycle orders 1-4 over at least one cycle at three positions |
| R2 | 15 and 105 mm | 1/16 | As R1, after P1 | Drift anchor |
| E Current swap | P2 | 1/256 | Saturated reversals of +-25 um with 6.8 s dwells at both ends, 3 cycles per visit; current per visit interleaved CS 11 / 7 / 9 / 11 / 7 / 9 (398 / 265 / 331 mA). Write IHOLD_IRUN over UART at the start of each visit, read it back, wait 10 s before the first reversal | Motor share of the reversal: rotor lag scales with 1/I, the pre-sliding of nut and guides does not |
| R3 | 15 and 105 mm | 1/16 | As R1 | Closing anchor |

Order: setup and register readback -> R1 -> D -> L -> A, B, C at P2 -> A, B, C at P1 -> R2 -> A, B, C at P3 -> E -> R3 -> end of sequence and RAM log dump.

Time budget (estimate; the agent recomputes from the table):

| Item | Time |
|---|---|
| Setup, R1, D | about 5 min |
| L (two directions, reversal and continuation) | about 8 min |
| A + B + C at P2 | about 10 min |
| A + B + C at P1, plus transit | about 11 min |
| R2 | about 1 min |
| A + B + C at P3, plus transit | about 11 min |
| E | about 5 min |
| R3 and dump | about 3 min |
| Total | about 54 min |

If it runs over the hour, drop in this order: B at P3, then B at P1, then the continuation half of L.

---

## 5. Firmware and safety checks before running

1. **Capacity:** segment table and per-segment RAM records for about 1400 segments (single steps as separate segments). If that does not fit, add a staircase segment type (n steps, per-step dwell, per-step record).
2. **Current-write segment** for block E (write IHOLD_IRUN, read back, abort on mismatch). Keep all currents at or below 398 mA (motor rated 400 mA).
3. **MRES-write segment** with MSCNT logged before and after; abort if MSCNT is not at a full-step value after a change.
4. **Watchdog** set to the planned duration plus 10 %.
5. **Dry run** on the bench (or with the stage at a safe position) to check timing, segment count and the log dump, without the interferometer.
6. **Session header:** print the SHA-256 of the table, all register values, the time since energizing, the table state, and the signal quality noted by the user.

---

## 6. What to report after processing

For every number: value, uncertainty, block, positions, and the figure path.

1. **Measurement floor in this session:** noise at the 0.5 s and 1.0-1.5 s windows from the dwells; drift from R1-R3 (offset and slope change over the session).
2. **Creep (D):** change from the 1.0-1.5 s window to 6.8 s after a single step. Is the 1.5 s dwell adequate (below about 5 nm)?
3. **Stroke ladder (L):** executed travel and arrival fraction (travel / commanded) per stroke, after a reversal and in continuation; the lost motion at saturation and the distance at which it reaches 90 %. Compare with the existing 60 mm ladder (saturation 2.30 um at 7.5 um).
4. **Staircases (A, B, C):** per resolution and position, the accumulated travel against commanded over the first N steps after a reversal and over the one-way steps; mean travel per step against nominal (Eq. p/(N m)); the number of steps until the per-step travel reaches nominal. Separate the electrical-phase effect (P1/P2/P3) from the position effect where possible.
5. **Electrical cycle (C):** orders 1-4 per 40 um from the one-way 1/16 steps at each position, after removing the screw-periodic slope (frozen E2 model or a local polynomial) and the drift; amplitudes with standard errors; comparison with the rig scaled to 398 mA (orders 1/2/3/4: 0.075 / 0.11 / 0.006 / 0.05-0.07 um).
6. **Current swap (E):** lost motion per current; fit L(I) = L_mech + c/I; the motor share c/I at 398 mA with its uncertainty, or an upper bound if c is not resolved.
7. **Temperature context:** air temperature range and motor probe over the session; whether any result needs a thermal correction.
8. **Figures (thesis style):** (a) arrival fraction against commanded stroke, after a reversal and in continuation, with the nominal line, at each position; (b) accumulated travel against commanded steps for 1/16, 1/64 and 1/256 after a reversal; (c) in-stage electrical-cycle profile from block C with the rig profile overlaid; (d) lost motion against 1/I from block E.
9. **Anything unexpected:** lost steps (MSCNT or interferometer jumps), register mismatches, gaps in the recording.
