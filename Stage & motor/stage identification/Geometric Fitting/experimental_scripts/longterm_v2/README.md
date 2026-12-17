# longterm_v2 - autonomous long-term slope campaign after CAL 0

Firmware for the ESP32-S3 + TMC2209 stage controller. It runs the long-term program that follows
the CAL 0 calibration of 17 Dec 2026, with the model v2 correction table compiled in. Only the
wall clock is needed (SETTIME, sent by the logger). With `AUTO_START` and `AUTO_CONFIRM` (both on
by default since 17 Dec 2026, 12:18) the registration starts by itself 10 s after the clock is
set, and REG_DONE arms the campaign at once. After that it runs on its own for 17 days (51 cycles).
Set either constant to `false` in `longterm_v2_fw.cpp` for the manual START / CONFIRM_REGISTRATION
flow described below.

The running build (longterm_v1) cannot take a plan over the serial port (no `PLAN BEGIN` /
`START_LONGTERM`). The plan is therefore compiled in and flashed. Flashing reboots the board and
loses the homing, so the firmware starts with a registration (HOME, warm-up, two ISO U runs).
These runs are compared with the CAL 0 U runs before the campaign is armed.

## Files

| file | what |
|---|---|
| `firmware/longterm_v2/longterm_v2.ino` | Arduino sketch entry (empty; opens the folder in the IDE) |
| `firmware/longterm_v2/longterm_v2_fw.cpp` | the whole firmware: plan, sequences, scheduler, logging, commands |
| `firmware/longterm_v2/tables_v2.h` | the correction table ctable_v2 and the nominal table utable (48 stops each), their CRCs, the model hash |

The tables are generated from `out/ctable_v2.csv` and `out/utable.csv`, with model
`geom_model_v2.json` (sha256 `9dab7fb5…aa42e1`), by `scripts/s5_firmware_tables.py`. Do not
edit them by hand. At boot the firmware recomputes the CRCs (ctable 0xDF2CDF24, utable
0x334C3E0F) and refuses to start if they do not match.

Model v2: kappa -17.03 nm/mm and bow q +0.497 nm/mm^2, both against the E2 model;
beta0 -1.757 um, unchanged.

## What it does

**Registration** (`START`, or by itself with `AUTO_START`):
1. HOME: both switches.
2. CENTRE: park at 61.35 mm from below.
3. WARMUP: 45 min of run-in between 10 and 110 mm at 3 mm/s, ending at the 10 mm end.
4. Two ISO U runs over the 24 E0 targets: up and down, 2 mm/s, 2.5 s dwell, overruns to 2.000 and 120.500 mm. These log as cycle -1.
5. PARK, wait 60 s, motor off.
6. `REG_DONE`. With `AUTO_CONFIRM` the campaign is armed at once (`EV,CONFIRMED,...,by=auto_confirm`).
   Without it, the firmware waits, motor off, for `CONFIRM_REGISTRATION`.

AUTO_START details: it runs only in phase NEW, with the clock valid, the board idle and the tables
and driver OK. A failed registration is retried after 10 min (a fault from it is cleared, as the
retry re-homes), at most 3 times per boot (`EV,AUTO_START_GAVE_UP`). `ABORT` blocks the automatic
start until `START` is typed. A reset during the registration sets the phase back to NEW, so the
registration starts again once the clock is valid (kept across watchdog, panic and brownout resets;
lost at power-on or a USB reset, which then needs SETTIME).

**Cycle k**, every 8 h at 01:00, 09:00 and 17:00 CET. The first cycle is the first slot at
least 4 h after REG_DONE; there are 51 cycles (17 days).
1. MOTOR_ON, wait 60 s. If the position is not trusted, it re-homes first.
2. BLOCK A COLD, then BLOCK B COLD.
3. RUNIN for 120 min between 10 and 110 mm at 3 mm/s and 40 mm/s^2, ending at 10 mm.
4. Two ISO runs: U then C when k is even, C then U when k is odd. C uses ctable_v2, U uses utable.
5. BLOCK WARM: A when k is even, B when k is odd.
6. PARK, 60 s, MOTOR_OFF.
7. COOL blocks at WARM_END + 30, 60, 120 and 180 min. Each is MOTOR_ON, 60 s, the block, PARK, 60 s, MOTOR_OFF. The block type alternates: other, same, other, same as the warm block.
8. Idle, parked with the motor off.

**Blocks:**
- Block A: 15U 40U 80U 105U 105D 80D 40D 15D, then the datum 61.35 mm from below.
- Block B: the same targets in the reverse order.
- 2 mm/s, 8 s dwell, no repeat stop.

**Timing** (simulated): a cycle takes 5.4 h, the motor is on for 2.7 h, and each cycle ends
2.6 h before the next slot.

Driver settings are as in CAL 0: 1/16, SpreadCycle, IRUN = IHOLD = 11 (400 mA),
CHOPCONF 0x04028055. At boot `DRIVER_CONFIG ... as_cal0=1` confirms this.

## Flashing

1. Arduino IDE with Arduino-ESP32 core 3.x and the TMCStepper library.
2. Board: ESP32S3 Dev Module. Set USB CDC On Boot = Enabled. Set PSRAM = OPI/QSPI if the module has it: the log ring is then 2 MB (about 20 days) instead of 128 kB (about 1.3 days).
3. Set Erase All Flash Before Sketch Upload = **Disabled**, so the LittleFS files (the v1 logs) survive. Use the partition scheme with the 1.5 MB LittleFS/SPIFFS partition (the default).
4. Close the serial monitor and logger, open `firmware/longterm_v2/`, upload.
5. The board boots with the motor off and moves nothing.

## Start-up (operator checklist)

1. Start the PC logger. It sends HELLO and SETTIME, then SETTIME again every hour:
   `python longterm_logger.py --port /dev/cu.usbmodem3101 --outdir <dir>`
   The logger is in `esp32/pc/` in the CAL0_LongTerm_2026-12-17 folder on the share.
   Without the logger, type `SETTIME <unix_seconds> 60` by hand.
2. Check the boot output:
   - `TABLE_INFO ... ok=1` for both tables;
   - `DRIVER_CONFIG ... as_cal0=1`;
   - `READY driver=1,rmt=1,tables=1`.
3. Type `LOGS` to see the free flash. The campaign needs about 1.1 MB. If `WARN_FLASH` appears at START, use `LOGDUMP` to copy old files and `LOGDEL /<file>` to delete them. The PC logger record is not affected either way.
4. Start the IDS logging, then type `START`. The registration takes about 1 h. Wait for `EV,REG_DONE`.
5. Run the registration check (stage 6.4). It compares the two U runs with CAL 0 and passes if:
   - the rms after removing each run's own line is at most 0.3 um;
   - both screw harmonics of the difference are below 0.25 um.

   `python scripts/s6_registration_check.py --log <logger csv files> --ids <IDS export>`
6. If the check passes, type `CONFIRM_REGISTRATION`. The firmware prints the first and last cycle times (`PLAN`).
   If it fails, do not confirm. Dense windows and a refit are needed.
7. After the first cycle (the next morning), run the stage-7 acceptance on its C and U runs.

## Commands

| command | effect |
|---|---|
| `SETTIME <unix_s[.mmm]> [utc_offset_min]` | set the clock (the logger does this) |
| `HELLO [boot seq tag]` | replay the log from the RAM ring (the logger does this) |
| `STATUS`, `PLAN`, `TABLE [ROWS]`, `HELP` | information |
| `START` | registration; `START NEW` resets the campaign |
| `CONFIRM_REGISTRATION` | arm the campaign after REG_DONE (not needed with `AUTO_CONFIRM`) |
| `DISARM` / `ARM` | pause / resume. A running cycle continues; use `ABORT` to stop it |
| `ABORT` (or Ctrl+C) | finish the move, park, motor off, disarm |
| `CLEARFAULT` | clear a fault (after HALT: `CLEARFAULT`, then `ARM`) |
| `HOME` | home and park (idle only) |
| `LOGS`, `LOGDUMP <YYYYMMDD or /path>`, `LOGDEL </path>`, `FSFORMAT CONFIRM` | flash log files |

## Autonomy and faults

**State and clock:**
- The campaign state (phase, first cycle, last handled cycle, fault counters) is in NVS, so it survives any reset.
- After a software, panic, watchdog or brownout reset, the clock is restored from the RTC system time. After a power-on reset it waits for SETTIME.
- A task watchdog (60 s) reboots a hung board. The campaign continues at the next slot.
- The clock is corrected for the ESP32 rate (CLOCK_PPM -25.6, from nights 2-3). The hourly SETTIME corrections stay within about 2 ms.

**Missed slots and lost position:**
- SKIP_IF_LATE: a slot missed by more than 2 min is skipped (`CYCLE_SKIPPED`). A cycle never starts late.
- AUTO_REHOME: the board re-homes at the next cycle start (`EV,REHOMED`) when:
  - the board was reset;
  - MSCNT no longer matches the position;
  - a switch was hit while the motor was off;
  - there was a fault.

**Faults:**
- A fault switches the motor off at once and the rest of that cycle is skipped.
- At the next slot the fault is cleared (`FAULT_AUTOCLEAR`) and the stage re-homes.
- Three faulty cycles in a row cause `HALT`.

## Logging

**Line format:** `<wall_ms UTC>,<boot>,<seq>,<TYPE>,...`. The column lists (COLS lines) are
printed at boot.

- `STOP` (ISO runs), fields in order:
  - `ms`, `cycle`, `run`, `mode`, `dir`, `target_id`, `step_cmd`, `step_count`, `mscnt`;
  - `arrive_ms`, `leave_ms` (wall clock);
  - `mscnt_err`, `drv_status`.
- `BSTOP` (blocks), fields in order:
  - `ms`, `block`, `type`, `tag`, `stop_no`, `target_mm`, `dir`, `step`, `mscnt`;
  - `arrive_ms`, `leave_ms`;
  - `cycle`, `mscnt_err`, `drv_status`.
- `EV` lines mark every step: `CYCLE_BEGIN/END`, `BLOCK_BEGIN/END`, `RUN_BEGIN/END`, `RUNIN_START/END`, `WARM_END`, `MOTOR_ON/OFF`, `REHOMED`, `FAULT` and others.
- `STAT` every 60 s with the motor on, every 600 s with it off.

**Primary record:** the PC logger. It writes hourly files and replays anything it missed from
the RAM ring when it reconnects.

**Backup:** daily LittleFS files `/log/YYYYMMDD.csv`. They hold STOP, BSTOP, the events, STAT
every 30 min and the operator commands, about 21 kB per cycle and 1.07 MB for the whole
campaign. Below 20 % free (`FLASH_LOW`) only STOP, BSTOP and the events are kept. Below 64 kB the
flash log stops (`FLASH_FULL`); the run continues. The firmware never writes flash during a move
or a record window.

## Tests (no hardware)

`esp32/test/run_tests.py` in the share folder runs three checks:
- a strict compile against stub headers;
- a WebAssembly simulation of the real firmware code, covering registration, the whole 17-day campaign, panic and power-on resets, faults, HALT, ABORT and a driver reset;
- the logger protocol test.

All pass. The Arduino IDE compile on the bench remains the check of the real ESP32 APIs.
