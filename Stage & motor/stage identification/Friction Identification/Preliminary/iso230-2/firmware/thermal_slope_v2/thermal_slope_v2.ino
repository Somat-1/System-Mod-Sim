/*
 * Thermal slope run v2 (overnight 9 -> 10 Dec 2026) - ESP32-S3 + TMC2209.
 *
 * Adapted from thermal_slope.ino (the 8 -> 9 Dec run). The interferometer and
 * the temperature sensors are logged separately; this board moves the stage on
 * a fixed grid of times counted from T0 = the end of homing (no SETTIME, no
 * wall clock), so every stop can be found in the interferometer trace.
 *
 * No motion on boot. RUN starts the sequence:
 *
 *   HOME  E-session homing (negative switch first), soft limits 2 mm in.
 *         T0 = HOMED.
 *   B0    T0          one block (type A); then hold, driver enabled.
 *   W     T0+5 min -> T0+90 min: run-in traverse 10 <-> 110 mm at 5 mm/s.
 *         Blocks at T0+30, +60, +90 min: finish the current pass, run the
 *         block, resume the traverse (not after the +90 min block).
 *   H     T0+90 min -> T0+9.5 h: driver ENABLED, holding at the datum.
 *         Blocks every 60 min from T0+2 h (2 h ... 9 h).
 *   L1    T0+9.5 h -> T0+11.5 h: driver DISABLED between blocks.
 *         Blocks every 30 min from T0+10 h (10 h ... 11.5 h).
 *   L2    T0+11.5 h -> T0+20 h: driver DISABLED between blocks.
 *         Blocks every 60 min (12 h ... 20 h).
 *   END   after the T0+20 h block: park at the datum, wait 60 s, driver off.
 *
 *   A phase owns the blocks in (start, end]; 25 blocks in all. PLAN prints
 *   the list. In L1/L2 the driver is switched on 60 s before BLOCK_BEGIN and
 *   off 60 s after the block has parked at the datum.
 *
 * BLOCKS alternate A, B, A, B, ... in the order they run (block 0 = A).
 *   A: via 12 -> 15U 40U 80U 105U -> via 108 -> 105D 80D 40D 15D -> via 12
 *      -> 15U -> via 58.35 -> DATUM
 *   B: via 108 -> 105D 80D 40D 15D -> via 12 -> 15U 40U 80U 105U -> via 108
 *      -> 105D -> via 58.35 -> DATUM
 *   Within a pass the stage moves straight to the next target; the 3 mm
 *   overrun is used only at the reversals. Every stop: 8.0 s dwell from
 *   arrival. Moves 2 mm/s, 40 mm/s^2. About 4 min per block.
 *   Targets in microsteps from the homed datum (1600 per mm):
 *     15 mm 24000, 40 mm 64000, 80 mm 128000, 105 mm 168000 (64-microstep
 *     electrical grid), datum 61.35 mm 98160 (as before; full-step grid),
 *     approached from below via 58.35 mm.
 *
 * COMMANDS (any time during a run; read between step chunks, acted on when
 * the stage stands still):
 *   BLOCKNOW   one extra block now, with the phase's driver handling, then
 *              back to what the phase was doing
 *   ABORT      or Ctrl+C: finish the current block (or traverse pass), park
 *              at the datum, wait 60 s, driver off, RUN_END
 *   STATUS     one STAT line
 *   PLAN       the block schedule
 *   RUN        (idle only) start
 *
 * SAFETY: FAULT on an end switch, a soft limit, ot, a short, drv_err or a
 * driver reset (GSTAT reset/uv_cp) -> park at the datum if possible, wait
 * 60 s, driver off, RUN_END. RUN is refused after a FAULT until the board is
 * reset, and the board never starts by itself after a reset. WARN lines for a
 * CS_ACTUAL change, otpw and a lost driver UART. The driver UART is read only
 * while the stage stands still: at every arrival, every 1 s while standing,
 * and for STAT every 60 s.
 *
 * LOG LINES
 *   STOP,<ms>,<block>,<A|B>,<phase>,<stop_no>,<target_mm>,<U|D>,<step_count>,
 *        <MSCNT>,<arrive_ms>,<leave_ms>          printed when the dwell ends
 *   EV,<ms>,T0,<step_count>,<MSCNT>,<travel_mm>
 *   EV,<ms>,PHASE_START,<phase>,<t_rel_s>,<nominal_s>,<hold ON|OFF|RUNIN>
 *        (H and L2 start when the block on their boundary has finished)
 *   EV,<ms>,BLOCK_BEGIN,<block>,<A|B>,<phase>,<SCHED|NOW>,<slot>,<slot_s>,<late_ms>
 *   EV,<ms>,BLOCK_END,<block>,<A|B>,<phase>,<duration_ms>
 *   EV,<ms>,MOTOR_ON|MOTOR_OFF,<reason>,<step_count>,<MSCNT>,<phase>
 *   EV,<ms>,RUNIN_START|RUNIN_RESUME|RUNIN_PAUSE|RUNIN_END,<passes>,<x_mm>
 *   EV,<ms>,RUN_BEGIN   EV,<ms>,RUN_END,<reason>,<x_mm>,<step_count>,<MSCNT>,<blocks>
 *   FAULT,<ms>,<cause>,<detail>,<x_mm>,<step_count>,<phase>
 *   WARN,<ms>,CS_ACTUAL,<old>,<new>,<expected> | WARN,<ms>,OTPW,<0|1> | WARN,<ms>,UART_LOST
 *   STAT,<ms>,<enabled>,<step_count>,<MSCNT>,<CS_ACTUAL>,<stst>,<otpw>,<ot>,
 *        <GSTAT>,<uv_cp>,<phase>   on a 60 s grid; one due during a move comes
 *        at the next standstill (at most ~25 s late)
 *   PLAN,<slot>,<t_rel_s>,<h:mm>,<phase>,<type>
 *
 * Kept from thermal_slope: homing, RMT step trains, 1/16, 400 mA with
 * IHOLD = IRUN, SpreadCycle, CoolStep off, Serial TX never blocks.
 *
 * WIRING as the ISO firmware: STEP 7, DIR 8, EN 9 (active low), TMC UART
 * TX 17 / RX 18, end switches NEG 10 / POS 11 (NO to ground, pull-up).
 */

#include <Arduino.h>
#include <TMCStepper.h>
#include <esp_system.h>
#include "driver/rmt_tx.h"

// ---- pins -----------------------------------------------------------------
constexpr uint8_t STEP_PIN = 7;
constexpr uint8_t DIR_PIN = 8;
constexpr uint8_t EN_PIN = 9;
constexpr uint8_t UART_RX_PIN = 18;
constexpr uint8_t UART_TX_PIN = 17;
constexpr uint8_t SW_NEG_PIN = 10;
constexpr uint8_t SW_POS_PIN = 11;
constexpr int SWITCH_ACTIVE_LEVEL = LOW;

// ---- driver ---------------------------------------------------------------
constexpr uint8_t DRIVER_ADDRESS = 0;
constexpr float R_SENSE_OHM = 0.10F;
constexpr uint32_t DRIVER_BAUD = 115200;
constexpr uint16_t RUN_CURRENT_MA = 400;
constexpr uint16_t MRES = 16;
constexpr uint8_t TMC2209_VERSION = 0x21;

// ---- geometry -------------------------------------------------------------
constexpr double LEAD_MM = 2.0;
constexpr double STEPS_PER_REV = 200.0;
constexpr double FS_PER_MM = STEPS_PER_REV / LEAD_MM;      // 100
constexpr double PULSES_PER_MM = FS_PER_MM * MRES;         // 1600

// ---- RMT ------------------------------------------------------------------
constexpr uint32_t RMT_HZ = 1000000;
constexpr uint16_t STEP_HIGH_US = 3;
constexpr size_t CHUNK_SYMBOLS = 128;
constexpr size_t HOME_CHUNK = 16;
constexpr size_t RING = 6;
constexpr size_t QUEUE_DEPTH = 4;
constexpr uint32_t MAX_PERIOD_US = 30000;

// ---- homing ---------------------------------------------------------------
constexpr double ACCEL_MM_S2 = 40.0;
constexpr double HOME_SEEK_MM_S = 2.0;
constexpr double HOME_SLOW_MM_S = 0.15;
constexpr double HOME_BACKOFF_MM = 2.0;
constexpr uint8_t HOME_TOUCHES = 3;
constexpr double HOME_TOL_MM = 0.02;
constexpr double END_MARGIN_MM = 2.0;
constexpr double HOME_MAX_TRAVEL_MM = 200.0;

// ---- targets (microsteps from the homed datum) ----------------------------
constexpr int64_t P_15 = 24000, P_40 = 64000, P_80 = 128000, P_105 = 168000;
constexpr int64_t P_VIA_LO = 19200;     // 12 mm  (15 - 3 mm overrun)
constexpr int64_t P_VIA_HI = 172800;    // 108 mm (105 + 3 mm overrun)
constexpr int64_t P_DATUM = 98160;      // 61.35 mm
constexpr int64_t P_PRE = 93360;        // 58.35 mm
constexpr int64_t P_RUNIN_LO = 16000;   // 10 mm
constexpr int64_t P_RUNIN_HI = 176000;  // 110 mm
static_assert(P_15 % 64 == 0 && P_40 % 64 == 0 && P_80 % 64 == 0 && P_105 % 64 == 0,
              "targets on the 64-microstep electrical grid");
static_assert(P_VIA_LO % 64 == 0 && P_VIA_HI % 64 == 0, "vias on the electrical grid");
static_assert(P_DATUM % 16 == 0 && P_PRE % 16 == 0, "datum and pre-datum on full steps");
static_assert(P_DATUM - P_PRE == 4800, "datum approached over 3 mm from below");

// ---- schedule -------------------------------------------------------------
constexpr double V_BLOCK_MM_S = 2.0;
constexpr double V_RUNIN_MM_S = 5.0;
constexpr uint32_t DWELL_MS = 8000;
constexpr uint32_t ENERGISE_MS = 60000;     // driver on before BLOCK_BEGIN (L1/L2)
constexpr uint32_t POSTPARK_MS = 60000;     // standing at the datum before driver off
constexpr uint32_t STAT_PERIOD_MS = 60000;
constexpr uint32_t CHECK_PERIOD_MS = 1000;
constexpr double SWITCH_GUARD_MM = 5.0;     // a switch closed further in than this = FAULT

struct PhaseDef {
  const char *name;
  uint32_t start_s;      // from T0
  bool holdEnabled;      // driver enabled between blocks
  bool runIn;            // run-in traverse between blocks
  uint32_t first_s, period_s, last_s;   // blocks owned by the phase
};
const PhaseDef PHASES[] = {
  {"B0", 0,     true,  false, 0,     0,    0},
  {"W",  300,   true,  true,  1800,  1800, 5400},
  {"H",  5400,  true,  false, 7200,  3600, 32400},
  {"L1", 34200, false, false, 36000, 1800, 41400},
  {"L2", 41400, false, false, 43200, 3600, 72000},
};
constexpr uint8_t N_PHASES = sizeof(PHASES) / sizeof(PHASES[0]);
constexpr uint32_t END_S = 72000;           // T0 + 20 h

struct Slot { uint32_t t_s; uint8_t phase; };
constexpr uint8_t MAX_SLOTS = 64;
Slot slots[MAX_SLOTS];
uint8_t nSlots = 0;

struct Step { int64_t target; bool stop; };
const Step BLOCK_A[] = {
  {P_VIA_LO, false}, {P_15, true}, {P_40, true}, {P_80, true}, {P_105, true},
  {P_VIA_HI, false}, {P_105, true}, {P_80, true}, {P_40, true}, {P_15, true},
  {P_VIA_LO, false}, {P_15, true}, {P_PRE, false}, {P_DATUM, true}};
const Step BLOCK_B[] = {
  {P_VIA_HI, false}, {P_105, true}, {P_80, true}, {P_40, true}, {P_15, true},
  {P_VIA_LO, false}, {P_15, true}, {P_40, true}, {P_80, true}, {P_105, true},
  {P_VIA_HI, false}, {P_105, true}, {P_PRE, false}, {P_DATUM, true}};
constexpr uint8_t N_STEPS = sizeof(BLOCK_A) / sizeof(BLOCK_A[0]);
static_assert(sizeof(BLOCK_B) == sizeof(BLOCK_A), "mirrored blocks");

// ---- state ----------------------------------------------------------------
rmt_channel_handle_t rmtChannel = nullptr;
rmt_encoder_handle_t rmtEncoder = nullptr;
rmt_symbol_word_t ringBuf[RING][CHUNK_SYMBOLS];
size_t ringIndex = 0;

HardwareSerial TmcSerial(1);
TMC2209Stepper driver(&TmcSerial, R_SENSE_OHM, DRIVER_ADDRESS);

int64_t posPulses = 0;          // signed, from the homed datum: step_count
bool homed = false, driverReady = false;
bool lastDirPositive = true, dirKnown = false;
int64_t limNegPulses = 0, limPosPulses = 0, travelPulses = 0;
bool enabled = false;           // EN low
uint8_t expectedCs = 0;

bool runActive = false, homingActive = false, startRequested = false;
bool abortRequested = false, blockNowRequested = false, statusPending = false;
bool faultLatched = false, inFault = false, faultParkable = false;
const char *faultCause = nullptr;
bool t0Set = false;
uint32_t T0 = 0;
uint8_t curPhase = 0, nextSlot = 0;
uint32_t blocksDone = 0;
uint32_t motorOnMs = 0, lastArriveMs = 0;
bool atDatum = false;
bool runInHi = false, runInActive = false;
uint32_t runInPasses = 0;
int16_t lastCs = -1;
uint8_t lastOtpw = 0;
bool uartLost = false;
uint32_t lastStatMs = 0, lastCheckMs = 0;
char line[48];
size_t lineLen = 0;

// ------------------------------------------------------------------ helpers

inline double mmOf(int64_t pulses) { return (double)pulses / PULSES_PER_MM; }
inline int64_t pulsesOf(double mm) { return (int64_t)llround(mm * PULSES_PER_MM); }
inline bool reached(uint32_t t) { return (int32_t)(millis() - t) >= 0; }
inline uint32_t slotMs(uint8_t i) { return T0 + slots[i].t_s * 1000UL; }
inline unsigned long ms() { return (unsigned long)millis(); }
const char *phaseName(uint8_t p) { return t0Set ? PHASES[p].name : "HOME"; }

bool switchPressed(uint8_t pin) {
  if (digitalRead(pin) != SWITCH_ACTIVE_LEVEL) return false;
  delayMicroseconds(300);
  return digitalRead(pin) == SWITCH_ACTIVE_LEVEL;
}
bool switchNeg() { return switchPressed(SW_NEG_PIN); }
bool switchPos() { return switchPressed(SW_POS_PIN); }
bool switchAhead(bool positive) { return positive ? switchPos() : switchNeg(); }

void setEnabled(bool on) {
  digitalWrite(EN_PIN, on ? LOW : HIGH);
  enabled = on;
}

void pollSerial();

// -------------------------------------------------------------------- RMT

bool rmtBegin() {
  rmt_tx_channel_config_t cfg = {};
  cfg.gpio_num = (gpio_num_t)STEP_PIN;
  cfg.clk_src = RMT_CLK_SRC_DEFAULT;
  cfg.resolution_hz = RMT_HZ;
  cfg.mem_block_symbols = 64;
  cfg.trans_queue_depth = QUEUE_DEPTH;
  cfg.flags.invert_out = false;
  cfg.flags.with_dma = false;
  if (rmt_new_tx_channel(&cfg, &rmtChannel) != ESP_OK) return false;
  rmt_copy_encoder_config_t enc = {};
  if (rmt_new_copy_encoder(&enc, &rmtEncoder) != ESP_OK) return false;
  return rmt_enable(rmtChannel) == ESP_OK;
}

inline void makeSymbol(rmt_symbol_word_t &s, uint32_t period_us) {
  if (period_us <= STEP_HIGH_US) period_us = STEP_HIGH_US + 1;
  if (period_us > MAX_PERIOD_US) period_us = MAX_PERIOD_US;
  s.level0 = 1; s.duration0 = STEP_HIGH_US;
  s.level1 = 0; s.duration1 = period_us - STEP_HIGH_US;
}

void setDirection(bool positive) {
  if (dirKnown && positive == lastDirPositive) return;
  digitalWrite(DIR_PIN, positive ? HIGH : LOW);
  delayMicroseconds(20);
  lastDirPositive = positive;
  dirKnown = true;
}

/* Trapezoidal step train, precomputed into RMT symbols (as thermal_slope).
 * Between chunks: the USB serial port is read (commands are only queued) and
 * the switch ahead is checked; the driver UART is not touched. Stops early at
 * a switch, at a soft limit, or (homing only) on ABORT. */
uint32_t emitPulses(uint32_t pulses, bool positive, double v_mm_s,
                    double a_mm_s2, size_t chunk, bool seeking) {
  if (pulses == 0) return 0;
  setDirection(positive);

  const double vMax = v_mm_s * PULSES_PER_MM;
  const double accel = a_mm_s2 * PULSES_PER_MM;
  uint32_t nAcc = (uint32_t)(vMax * vMax / (2.0 * accel));
  if (2 * nAcc > pulses) nAcc = pulses / 2;

  uint32_t done = 0;
  while (done < pulses) {
    pollSerial();
    if (homingActive && abortRequested) break;
    if (switchAhead(positive)) break;
    const uint32_t n = (uint32_t)min((size_t)(pulses - done), chunk);
    if (!seeking && homed) {
      // Block only motion that goes further outside the soft limits: after
      // homing the stage sits on the positive switch, 2 mm past the limit.
      const int64_t next = posPulses + (positive ? (int64_t)n : -(int64_t)n);
      if ((positive && next > limPosPulses) || (!positive && next < limNegPulses)) break;
    }
    rmt_symbol_word_t *buf = ringBuf[ringIndex];
    ringIndex = (ringIndex + 1) % RING;
    for (uint32_t k = 0; k < n; ++k) {
      const uint32_t i = done + k;
      double v;
      if (i < nAcc)                 v = sqrt(2.0 * accel * (double)(i + 1));
      else if (i >= pulses - nAcc)  v = sqrt(2.0 * accel * (double)(pulses - i));
      else                          v = vMax;
      if (v < 1.0) v = 1.0;
      makeSymbol(buf[k], (uint32_t)llround(1000000.0 / v));
    }
    rmt_transmit_config_t tx = {};
    tx.loop_count = 0;
    if (rmt_transmit(rmtChannel, rmtEncoder, buf,
                     n * sizeof(rmt_symbol_word_t), &tx) != ESP_OK) break;
    done += n;
    posPulses += positive ? (int64_t)n : -(int64_t)n;
  }
  rmt_tx_wait_all_done(rmtChannel, -1);
  return done;
}

uint32_t moveTo(int64_t target, double v_mm_s, double a_mm_s2,
                size_t chunk = CHUNK_SYMBOLS, bool seeking = false) {
  const int64_t delta = target - posPulses;
  if (delta == 0) return 0;
  const bool positive = delta > 0;
  const uint32_t want = (uint32_t)(positive ? delta : -delta);
  return emitPulses(want, positive, v_mm_s, a_mm_s2, chunk, seeking);
}

// ----------------------------------------------------------------- driver

/* Written at boot and after a driver reset; leaves EN as it found it. */
bool writeDriverConfig() {
  driver.begin();
  driver.toff(5);
  driver.blank_time(24);
  driver.pdn_disable(true);
  driver.mstep_reg_select(true);
  driver.I_scale_analog(false);
  driver.rms_current(RUN_CURRENT_MA);
  driver.ihold(driver.irun());
  driver.iholddelay(0);
  driver.TPOWERDOWN(0);
  driver.en_spreadCycle(true);
  driver.TPWMTHRS(0);
  driver.intpol(false);
  driver.pwm_autoscale(false);
  driver.semin(0);                     // CoolStep off
  driver.TCOOLTHRS(0);
  uint8_t code = 8;
  for (uint16_t v = MRES; v > 1; v >>= 1) --code;
  const uint32_t MASK = 0x0F000000UL;
  driver.CHOPCONF((driver.CHOPCONF() & ~MASK) | ((uint32_t)code << 24));
  expectedCs = driver.irun();
  uint8_t connection = 2;
  for (uint8_t i = 0; i < 5 && connection; ++i) {
    connection = driver.test_connection();
    if (connection) delay(50);
  }
  if (connection) return false;
  const uint32_t gconf = driver.GCONF();
  return ((driver.CHOPCONF() & MASK) >> 24) == code &&
         (gconf & (1UL << 2)) &&       // en_spreadCycle
         !(gconf & (1UL << 0));        // I_scale_analog off
}

void printDriverConfig(const char *tag, uint8_t ifcntBefore) {
  const uint32_t gconf = driver.GCONF();
  const uint32_t chop = driver.CHOPCONF();
  const uint32_t pwm = driver.PWMCONF();
  const uint32_t ioin = driver.IOIN();
  const uint8_t ifcnt = driver.IFCNT();
  Serial.printf("# REG,%s,GCONF=0x%08lX,en_spreadCycle=%u,I_scale_analog=%u,"
                "pdn_disable=%u,mstep_reg_select=%u\n",
                tag, (unsigned long)gconf, (unsigned)((gconf >> 2) & 1),
                (unsigned)(gconf & 1), (unsigned)((gconf >> 6) & 1),
                (unsigned)((gconf >> 7) & 1));
  Serial.printf("# REG,%s,CHOPCONF=0x%08lX,mres_code=%lu,microsteps=%u,"
                "intpol=%lu,vsense=%lu,toff=%lu,tbl=%lu\n",
                tag, (unsigned long)chop, (unsigned long)((chop >> 24) & 0xF),
                (unsigned)driver.microsteps(), (unsigned long)((chop >> 28) & 1),
                (unsigned long)((chop >> 17) & 1), (unsigned long)(chop & 0xF),
                (unsigned long)((chop >> 15) & 3));
  Serial.printf("# REG,%s,PWMCONF=0x%08lX,pwm_autoscale=%lu\n", tag,
                (unsigned long)pwm, (unsigned long)((pwm >> 18) & 1));
  Serial.printf("# REG,%s,written,IRUN=%u,IHOLD=%u,IHOLDDELAY=%u,TPOWERDOWN=%u,"
                "TPWMTHRS=%lu,TCOOLTHRS=%lu,SEMIN=%u,rms_ma=%u\n",
                tag, (unsigned)driver.irun(), (unsigned)driver.ihold(),
                (unsigned)driver.iholddelay(), (unsigned)driver.TPOWERDOWN(),
                (unsigned long)driver.TPWMTHRS(), (unsigned long)driver.TCOOLTHRS(),
                (unsigned)driver.semin(), (unsigned)driver.rms_current());
  Serial.printf("# REG,%s,IOIN=0x%08lX,version=0x%02X,IFCNT=%u,writes_accepted=%u\n",
                tag, (unsigned long)ioin, (unsigned)(ioin >> 24), (unsigned)ifcnt,
                (unsigned)(uint8_t)(ifcnt - ifcntBefore));
}

bool configureDriver(const char *tag) {
  const uint8_t before = driver.IFCNT();
  const bool ok = writeDriverConfig();
  printDriverConfig(tag, before);
  driver.GSTAT(0x07);                  // write 1s to clear reset, drv_err, uv_cp
  Serial.printf("# DRIVER_CONFIG,%s,ok=%u,expected_CS=%u\n", tag, ok ? 1u : 0u,
                (unsigned)expectedCs);
  return ok;
}

// ----------------------------------------------------------------- homing

bool homeEnd(bool positive, int64_t *trigger) {
  if (switchAhead(positive))
    moveTo(posPulses + (positive ? -pulsesOf(HOME_BACKOFF_MM)
                                 : pulsesOf(HOME_BACKOFF_MM)),
           HOME_SLOW_MM_S, ACCEL_MM_S2, HOME_CHUNK);
  moveTo(posPulses + (positive ? pulsesOf(HOME_MAX_TRAVEL_MM)
                               : -pulsesOf(HOME_MAX_TRAVEL_MM)),
         HOME_SEEK_MM_S, ACCEL_MM_S2, HOME_CHUNK, true);
  if (abortRequested || !switchAhead(positive)) return false;
  int64_t touch[HOME_TOUCHES];
  for (uint8_t t = 0; t < HOME_TOUCHES; ++t) {
    moveTo(posPulses + (positive ? -pulsesOf(HOME_BACKOFF_MM)
                                 : pulsesOf(HOME_BACKOFF_MM)),
           HOME_SLOW_MM_S, ACCEL_MM_S2, HOME_CHUNK);
    moveTo(posPulses + (positive ? pulsesOf(3 * HOME_BACKOFF_MM)
                                 : -pulsesOf(3 * HOME_BACKOFF_MM)),
           HOME_SLOW_MM_S, ACCEL_MM_S2, HOME_CHUNK, true);
    if (abortRequested || !switchAhead(positive)) return false;
    touch[t] = posPulses;
  }
  int64_t lo = touch[0], hi = touch[0];
  for (uint8_t t = 1; t < HOME_TOUCHES; ++t) {
    if (touch[t] < lo) lo = touch[t];
    if (touch[t] > hi) hi = touch[t];
  }
  if (mmOf(hi - lo) > HOME_TOL_MM) return false;
  *trigger = positive ? lo : hi;
  return true;
}

bool homeBoth() {
  homed = false;
  Serial.printf("HOMING %lu\n", ms());
  int64_t negT = 0, posT = 0;
  if (!homeEnd(false, &negT)) { Serial.println("# ERR,home_neg"); return false; }
  moveTo(posPulses + pulsesOf(HOME_BACKOFF_MM), HOME_SLOW_MM_S, ACCEL_MM_S2,
         HOME_CHUNK);
  if (!homeEnd(true, &posT)) { Serial.println("# ERR,home_pos"); return false; }
  travelPulses = posT - negT;
  posPulses -= negT;                       // datum at the negative switch
  limNegPulses = pulsesOf(END_MARGIN_MM);
  limPosPulses = travelPulses - pulsesOf(END_MARGIN_MM);
  homed = true;
  Serial.printf("HOMED %lu travel_mm=%.4f lim_mm=%.3f..%.3f step_count=%lld\n",
                ms(), mmOf(travelPulses), mmOf(limNegPulses), mmOf(limPosPulses),
                (long long)posPulses);
  return true;
}

// ------------------------------------------------------- status and faults

void printStat() {
  const uint32_t drv = driver.DRV_STATUS();
  const uint8_t gstat = driver.GSTAT();
  const uint16_t mscnt = (uint16_t)driver.MSCNT();
  Serial.printf("STAT,%lu,%u,%lld,%u,%u,%u,%u,%u,0x%02X,%u,%s\n", ms(),
                enabled ? 1u : 0u, (long long)posPulses, (unsigned)mscnt,
                (unsigned)((drv >> 16) & 0x1F), (unsigned)((drv >> 31) & 1),
                (unsigned)(drv & 1), (unsigned)((drv >> 1) & 1), (unsigned)gstat,
                (unsigned)((gstat >> 2) & 1), runActive ? phaseName(curPhase) : "IDLE");
}

/* Records the first fault of a run; the caller unwinds and the run ends in
 * faultShutdown(). Always returns false. */
bool fault(const char *cause, unsigned long detail, bool parkable) {
  if (!faultCause) {
    faultCause = cause;
    faultParkable = parkable;
    Serial.printf("FAULT,%lu,%s,0x%lX,%.4f,%lld,%s\n", ms(), cause, detail,
                  mmOf(posPulses), (long long)posPulses, phaseName(curPhase));
  }
  return false;
}

/* Standing still only. A suspicious register value is read a second time
 * before it counts, so a single bad UART frame cannot end the run. */
bool checkDriver() {
  if (inFault) return true;
  const uint8_t version = (uint8_t)(driver.IOIN() >> 24);
  if (version != TMC2209_VERSION) {
    if (!uartLost) Serial.printf("WARN,%lu,UART_LOST,version=0x%02X\n", ms(), (unsigned)version);
    uartLost = true;
    return true;
  }
  if (uartLost) Serial.printf("WARN,%lu,UART_OK\n", ms());
  uartLost = false;

  uint8_t gstat = driver.GSTAT();
  if (gstat & 0x07) { delay(2); gstat = driver.GSTAT(); }
  if (gstat & 0x05) return fault("driver_reset", gstat, true);
  uint32_t drv = driver.DRV_STATUS();
  if (drv & 0x3E) { delay(2); drv = driver.DRV_STATUS(); }
  if (drv & 0x02) return fault("ot", drv, false);
  if (drv & 0x3C) return fault("short", drv, false);
  if (gstat & 0x02) return fault("drv_err", gstat, false);

  const uint8_t otpw = (uint8_t)(drv & 1);
  if (otpw != lastOtpw) Serial.printf("WARN,%lu,OTPW,%u\n", ms(), (unsigned)otpw);
  lastOtpw = otpw;
  const int16_t cs = (int16_t)((drv >> 16) & 0x1F);
  if (lastCs >= 0 && cs != lastCs)
    Serial.printf("WARN,%lu,CS_ACTUAL,%d,%d,%u\n", ms(), lastCs, cs, (unsigned)expectedCs);
  lastCs = cs;

  if (homed) {
    const int64_t guard = pulsesOf(SWITCH_GUARD_MM);
    if (posPulses > guard && posPulses < travelPulses - guard) {
      const unsigned sw = (switchNeg() ? 1u : 0u) | (switchPos() ? 2u : 0u);
      if (sw) return fault("end_switch", sw, true);
    }
  }
  return true;
}

/* Idle (no run): a driver reset is reconfigured, as in thermal_slope, so RUN
 * works once VM is switched on after the board. */
void checkDriverIdle() {
  const uint8_t version = (uint8_t)(driver.IOIN() >> 24);
  if (version != TMC2209_VERSION) {
    if (!uartLost) Serial.printf("WARN,%lu,UART_LOST,version=0x%02X\n", ms(), (unsigned)version);
    uartLost = true;
    return;
  }
  if (uartLost) Serial.printf("WARN,%lu,UART_OK\n", ms());
  uartLost = false;
  const uint8_t gstat = driver.GSTAT();
  if (!(gstat & 0x05)) return;
  Serial.printf("DRIVER_RESET %lu GSTAT=0x%02X (idle)\n", ms(), (unsigned)gstat);
  const bool wasEnabled = enabled;
  setEnabled(false);
  driverReady = configureDriver("after_reset_idle");
  setEnabled(wasEnabled);
}

// ------------------------------------------------------------- commands

void printPlan() {
  Serial.printf("# PLAN,T0=end of homing,phases:");
  for (uint8_t p = 0; p < N_PHASES; ++p)
    Serial.printf(" %s@%lus(%s)", PHASES[p].name, (unsigned long)PHASES[p].start_s,
                  PHASES[p].runIn ? "run-in" : (PHASES[p].holdEnabled ? "on" : "off"));
  Serial.printf(" END@%lus,blocks=%u\n", (unsigned long)END_S, (unsigned)nSlots);
  for (uint8_t i = 0; i < nSlots; ++i)
    Serial.printf("PLAN,%u,%lu,%lu:%02lu,%s,%c\n", (unsigned)i, (unsigned long)slots[i].t_s,
                  (unsigned long)(slots[i].t_s / 3600), (unsigned long)(slots[i].t_s / 60 % 60),
                  PHASES[slots[i].phase].name, i % 2 ? 'B' : 'A');
}

void onCommand(char *s) {
  for (char *p = s; *p; ++p) *p = (char)toupper((unsigned char)*p);
  if (runActive) {
    if (!strcmp(s, "ABORT")) {
      if (!abortRequested)
        Serial.printf("# CMD,%lu,ABORT,accepted (finish the current block, park, driver off)\n", ms());
      abortRequested = true;
    } else if (!strcmp(s, "BLOCKNOW")) {
      if (!t0Set) Serial.printf("# IGNORED,BLOCKNOW,homing\n");
      else { blockNowRequested = true; Serial.printf("# CMD,%lu,BLOCKNOW,queued\n", ms()); }
    } else if (!strcmp(s, "STATUS")) {
      statusPending = true;          // printed when the stage next stands still
    } else if (!strcmp(s, "PLAN")) {
      printPlan();
    } else {
      Serial.printf("# IGNORED,%s (run active: BLOCKNOW ABORT STATUS PLAN, Ctrl+C = ABORT)\n", s);
    }
  } else {
    if (!strcmp(s, "RUN")) startRequested = true;
    else if (!strcmp(s, "STATUS")) printStat();
    else if (!strcmp(s, "PLAN")) printPlan();
    else if (!strcmp(s, "ABORT") || !strcmp(s, "BLOCKNOW"))
      Serial.printf("# IGNORED,%s,no run active\n", s);
    else if (*s) Serial.printf("# UNKNOWN,%s (RUN PLAN STATUS)\n", s);
  }
}

void pollSerial() {
  while (Serial.available()) {
    const int c = Serial.read();
    if (c == 3) {                      // Ctrl+C = ABORT
      lineLen = 0;
      char a[] = "ABORT";
      onCommand(a);
    } else if (c == '\r' || c == '\n') {
      line[lineLen] = '\0';
      if (lineLen) onCommand(line);
      lineLen = 0;
    } else if (c >= 0 && lineLen < sizeof(line) - 1) {
      line[lineLen++] = (char)c;
    }
  }
}

// ------------------------------------------------------------- sequence

void buildSlots() {
  nSlots = 0;
  for (uint8_t p = 0; p < N_PHASES; ++p) {
    const PhaseDef &d = PHASES[p];
    if (d.period_s == 0) { slots[nSlots++] = {d.first_s, p}; continue; }
    for (uint32_t t = d.first_s; t <= d.last_s && nSlots < MAX_SLOTS; t += d.period_s)
      slots[nSlots++] = {t, p};
  }
}

/* Standing still: commands, the driver check every 1 s, STAT every 60 s.
 * False on a fault. */
bool service() {
  pollSerial();
  const uint32_t now = millis();
  if (now - lastCheckMs >= CHECK_PERIOD_MS) {
    lastCheckMs = now;
    if (!checkDriver()) return false;
  }
  if (now - lastStatMs >= STAT_PERIOD_MS) {
    // on a 60 s grid: a STAT that fell due during a move comes at the next
    // standstill, and the following ones keep their slots
    lastStatMs = (now - lastStatMs < 2 * STAT_PERIOD_MS) ? lastStatMs + STAT_PERIOD_MS : now;
    printStat();
  }
  if (statusPending) { statusPending = false; printStat(); }
  return true;
}

bool waitMs(uint32_t wait) {
  const uint32_t t0 = millis();
  while (millis() - t0 < wait) {
    if (!service()) return false;
    delay(5);
  }
  return true;
}

void motorOn(const char *why) {
  setEnabled(true);
  motorOnMs = millis();
  Serial.printf("EV,%lu,MOTOR_ON,%s,%lld,%u,%s\n", ms(), why, (long long)posPulses,
                (unsigned)driver.MSCNT(), phaseName(curPhase));
}

void motorOff(const char *why) {
  setEnabled(false);
  Serial.printf("EV,%lu,MOTOR_OFF,%s,%lld,%u,%s\n", ms(), why, (long long)posPulses,
                (unsigned)driver.MSCNT(), phaseName(curPhase));
}

/* Move and check the arrival: exact step_count, then the driver (reset, ot,
 * shorts) and the switches, read now that the stage stands still. */
bool goTo(int64_t target, double v) {
  atDatum = false;
  moveTo(target, v, ACCEL_MM_S2);
  lastArriveMs = millis();
  if (posPulses != target) {
    const unsigned sw = (switchNeg() ? 1u : 0u) | (switchPos() ? 2u : 0u);
    return fault(sw ? "end_switch" : "move_incomplete", (unsigned long)target, true);
  }
  return checkDriver();
}

bool parkDatum() {
  if (atDatum) return true;
  if (!goTo(P_PRE, V_BLOCK_MM_S) || !goTo(P_DATUM, V_BLOCK_MM_S)) return false;
  atDatum = true;
  return true;
}

bool doStop(uint32_t block, char type, const char *phase, uint8_t stopNo, int64_t target) {
  if (!goTo(target, V_BLOCK_MM_S)) return false;
  const uint32_t arrive = lastArriveMs;
  const char dir = lastDirPositive ? 'U' : 'D';
  const uint16_t mscnt = (uint16_t)driver.MSCNT();
  const int32_t left = (int32_t)(arrive + DWELL_MS - millis());
  if (left > 0 && !waitMs((uint32_t)left)) return false;
  const uint32_t leave = millis();
  Serial.printf("STOP,%lu,%lu,%c,%s,%u,%.4f,%c,%lld,%u,%lu,%lu\n", (unsigned long)leave,
                (unsigned long)block, type, phase, (unsigned)stopNo, mmOf(target), dir,
                (long long)posPulses, (unsigned)mscnt, (unsigned long)arrive,
                (unsigned long)leave);
  return true;
}

/* One block (slot < 0: BLOCKNOW). In a driver-off phase the driver is on for
 * at least ENERGISE_MS before BLOCK_BEGIN and stays on POSTPARK_MS after the
 * datum park. */
bool doBlock(int slot) {
  const uint8_t ph = slot >= 0 ? slots[slot].phase : curPhase;
  const bool offPhase = !PHASES[ph].holdEnabled;
  if (runInActive) {
    Serial.printf("EV,%lu,RUNIN_PAUSE,%lu,%.4f\n", ms(), (unsigned long)runInPasses, mmOf(posPulses));
    runInActive = false;
  }
  if (!enabled) motorOn(slot >= 0 ? "pre_block" : "blocknow");
  if (offPhase) {
    const int32_t w = (int32_t)(motorOnMs + ENERGISE_MS - millis());
    if (w > 0 && !waitMs((uint32_t)w)) return false;
  }
  const uint32_t block = blocksDone;
  const char type = block % 2 ? 'B' : 'A';
  const char *pn = PHASES[ph].name;
  const uint32_t begin = millis();
  Serial.printf("EV,%lu,BLOCK_BEGIN,%lu,%c,%s,%s,%d,%lu,%ld\n", (unsigned long)begin,
                (unsigned long)block, type, pn, slot >= 0 ? "SCHED" : "NOW", slot,
                (unsigned long)(slot >= 0 ? slots[slot].t_s : (begin - T0) / 1000),
                slot >= 0 ? (long)(int32_t)(begin - slotMs(slot)) : 0L);
  const Step *steps = type == 'A' ? BLOCK_A : BLOCK_B;
  uint8_t stopNo = 0;
  for (uint8_t i = 0; i < N_STEPS; ++i) {
    const bool ok = steps[i].stop ? doStop(block, type, pn, ++stopNo, steps[i].target)
                                  : goTo(steps[i].target, V_BLOCK_MM_S);
    if (!ok) return false;
  }
  atDatum = true;
  Serial.printf("EV,%lu,BLOCK_END,%lu,%c,%s,%lu\n", ms(), (unsigned long)block, type, pn,
                (unsigned long)(millis() - begin));
  ++blocksDone;
  if (offPhase) {
    if (!waitMs(POSTPARK_MS)) return false;
    const uint8_t up = slot >= 0 ? (uint8_t)(slot + 1) : nextSlot;
    if (!(up < nSlots && reached(slotMs(up) - ENERGISE_MS))) motorOff("post_block");
  }
  return true;
}

void enterPhase() {
  const PhaseDef &d = PHASES[curPhase];
  Serial.printf("EV,%lu,PHASE_START,%s,%lu,%lu,%s\n", ms(), d.name,
                (unsigned long)((millis() - T0) / 1000), (unsigned long)d.start_s,
                d.runIn ? "RUNIN" : (d.holdEnabled ? "ON" : "OFF"));
  if (d.runIn) { runInHi = false; runInPasses = 0; runInActive = false; }
  if (!d.holdEnabled && enabled &&
      !(nextSlot < nSlots && reached(slotMs(nextSlot) - ENERGISE_MS)))
    motorOff("phase");
}

void updatePhase() {
  while (curPhase + 1 < N_PHASES && reached(T0 + PHASES[curPhase + 1].start_s * 1000UL)) {
    if (PHASES[curPhase].runIn)
      Serial.printf("EV,%lu,RUNIN_END,%lu,%.4f\n", ms(), (unsigned long)runInPasses, mmOf(posPulses));
    runInActive = false;
    ++curPhase;
    enterPhase();
  }
}

bool runInPass() {
  if (!runInActive) {
    Serial.printf("EV,%lu,%s,%lu,%.4f\n", ms(), runInPasses ? "RUNIN_RESUME" : "RUNIN_START",
                  (unsigned long)runInPasses, mmOf(posPulses));
    runInActive = true;
  }
  if (!goTo(runInHi ? P_RUNIN_HI : P_RUNIN_LO, V_RUNIN_MM_S)) return false;
  runInHi = !runInHi;
  ++runInPasses;
  return true;
}

/* The schedule. True when it ends normally (T0+20 h or ABORT), false on a
 * fault. Blocks come before phase changes, so a block on a phase boundary
 * belongs to the phase that ends there. */
bool runLoop() {
  for (;;) {
    if (!service()) return false;
    if (abortRequested) return true;
    if (blockNowRequested) {
      blockNowRequested = false;
      if (!doBlock(-1)) return false;
      continue;
    }
    if (nextSlot < nSlots && reached(slotMs(nextSlot))) {
      if (!doBlock(nextSlot)) return false;
      ++nextSlot;
      continue;
    }
    if (nextSlot >= nSlots && reached(T0 + END_S * 1000UL)) return true;
    updatePhase();
    if (!PHASES[curPhase].holdEnabled && !enabled && nextSlot < nSlots &&
        reached(slotMs(nextSlot) - ENERGISE_MS))
      motorOn("pre_block");
    if (PHASES[curPhase].runIn) {
      if (!runInPass()) return false;
      continue;
    }
    delay(5);
  }
}

void runEnd(const char *reason) {
  Serial.printf("EV,%lu,RUN_END,%s,%.4f,%lld,%u,%lu\n", ms(), reason, mmOf(posPulses),
                (long long)posPulses, (unsigned)driver.MSCNT(), (unsigned long)blocksDone);
  runActive = false;
}

void faultShutdown() {
  inFault = true;
  bool park = faultParkable && enabled && homed;
  if (!strcmp(faultCause, "driver_reset")) {
    driverReady = configureDriver("after_reset_fault");
    park = park && driverReady;
  }
  if (park && parkDatum()) waitMs(POSTPARK_MS);
  if (enabled) motorOff("fault");
  char reason[40];
  snprintf(reason, sizeof(reason), "fault:%s", faultCause);
  runEnd(reason);
  faultLatched = true;
  inFault = false;
  Serial.println("# FAULT latched: RUN is refused until the board is reset");
}

void endNormal(const char *reason) {
  if (enabled) {
    if (!parkDatum() || !waitMs(POSTPARK_MS)) { faultShutdown(); return; }
    motorOff("end");
  }
  runEnd(reason);
}

void runSequence() {
  if (faultLatched) { Serial.println("# REFUSED,RUN,fault latched (reset the board)"); return; }
  if (!driverReady) { Serial.println("# REFUSED,RUN,driver not ready (is VM on?)"); return; }
  runActive = true;
  abortRequested = blockNowRequested = statusPending = false;
  faultCause = nullptr; faultParkable = false; inFault = false;
  t0Set = false; curPhase = 0; nextSlot = 0; blocksDone = 0;
  atDatum = false; runInActive = false; lastCs = -1; lastOtpw = 0;
  buildSlots();
  Serial.printf("EV,%lu,RUN_BEGIN\n", ms());
  printPlan();
  motorOn("homing");
  homingActive = true;
  const bool homedOk = homeBoth();
  homingActive = false;
  if (!homedOk) {
    motorOff("home_failed");
    runEnd(abortRequested ? "aborted_homing" : "home_failed");
    return;
  }
  T0 = millis();
  t0Set = true;
  Serial.printf("EV,%lu,T0,%lld,%u,%.4f\n", (unsigned long)T0, (long long)posPulses,
                (unsigned)driver.MSCNT(), mmOf(travelPulses));
  lastCheckMs = lastStatMs = millis();
  enterPhase();
  if (!runLoop() || faultCause) { faultShutdown(); return; }
  endNormal(abortRequested ? "abort" : "end");
}

// ----------------------------------------------------------------- boot

void setup() {
  pinMode(EN_PIN, OUTPUT); digitalWrite(EN_PIN, HIGH);
  pinMode(STEP_PIN, OUTPUT); digitalWrite(STEP_PIN, LOW);
  pinMode(DIR_PIN, OUTPUT); digitalWrite(DIR_PIN, HIGH);
  pinMode(SW_NEG_PIN, INPUT_PULLUP);
  pinMode(SW_POS_PIN, INPUT_PULLUP);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);            // never block when no host is reading
  const uint32_t start = millis();
  while (!Serial && millis() - start < 2000) delay(10);
  delay(200);
  TmcSerial.begin(DRIVER_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  delay(100);
  Serial.printf("BOOT %lu fw=thermal_slope_v2 GSTAT=0x%02X\n", ms(), (unsigned)driver.GSTAT());
  if (!rmtBegin()) Serial.println("# ERR,rmt_init_failed");
  driverReady = configureDriver("boot");
  if (!driverReady) Serial.println("# ERR,driver_config_failed (is VM on?)");
  buildSlots();
  printPlan();
  Serial.printf("# SCHEDULE,blocks A/B alternating,stops=10/block,dwell_ms=%lu,v=%.1f mm/s,"
                "a=%.0f mm/s2,run-in 10<->110 mm at %.1f mm/s,energise_ms=%lu,postpark_ms=%lu\n",
                (unsigned long)DWELL_MS, V_BLOCK_MM_S, ACCEL_MM_S2, V_RUNIN_MM_S,
                (unsigned long)ENERGISE_MS, (unsigned long)POSTPARK_MS);
  Serial.println("# No motion on boot; send RUN to start (RUN PLAN STATUS)");
  lastStatMs = lastCheckMs = millis();
}

void loop() {
  pollSerial();
  if (startRequested) {
    startRequested = false;
    runSequence();
    lastStatMs = lastCheckMs = millis();
  }
  const uint32_t now = millis();
  if (now - lastCheckMs >= CHECK_PERIOD_MS) { lastCheckMs = now; checkDriverIdle(); }
  if (now - lastStatMs >= STAT_PERIOD_MS) { lastStatMs = now; printStat(); }
  delay(5);
}
