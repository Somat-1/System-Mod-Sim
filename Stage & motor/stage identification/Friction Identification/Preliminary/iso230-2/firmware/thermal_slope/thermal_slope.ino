/*
 * Thermal slope run - ESP32-S3 + TMC2209, autonomous.
 *
 * Long unattended run (24-48 h) for tracking the scale slope of the stage
 * against temperature. The interferometer records the carriage and the
 * temperature sensors are logged separately; this firmware only moves the
 * stage on a fixed, deterministic schedule, so the stops can be found in the
 * interferometer trace without this board's log.
 *
 * Starts by itself at every power-up, after BOOT_DELAY_S (any key cancels):
 *   1. HOME   E-session homing (negative switch first), soft limits 2 mm in.
 *   2. WARM   shuttle between the soft limits at 5 mm/s for 30 min.
 *   3. BLOCK  every 30 min, counted from the end of the warm-up:
 *               R15U  15 mm from below (3 mm overrun)   dwell 2.5 s
 *               R15D  15 mm from above                  dwell 2.5 s
 *               R105U 105 mm from below                 dwell 2.5 s
 *               R105D 105 mm from above                 dwell 2.5 s
 *               DATUM 61.35 mm from below (58.35 mm)    dwell 2.5 s
 *             1/16, 2 mm/s, 40 mm/s^2 (the E-session settings). About
 *             2.5 min of motion per block.
 *   4. HOLD   motor OFF (EN high) at the datum until the next block; the
 *             datum is a whole full step, so the rotor does not jump. The
 *             driver is re-enabled 1 s before each block.
 *   Repeats until power is removed; after MAX_RUN_H it parks at the datum
 *   with the motor off and stops.
 *
 * Opening the serial port restarts the ESP32-S3, and with it the whole run
 * (home, warm-up, blocks). Do not open the port during a run unless that is
 * intended. Ctrl+C (0x03) stops the run; STATUS prints one STAT line; RUN
 * starts it again from homing.
 *
 * Log lines (when a host is reading):
 *   STOP,<ms>,<block>,<label>,<x_mm>,<step_count>   start of a dwell
 *   BLOCK_BEGIN,<ms>,<block>    BLOCK_END,<ms>,<block>
 *   MOTOR_OFF,<ms>,<block>      MOTOR_ON,<ms>,<block>
 *   STAT,<ms>,<enabled>,<step_count>,<MSCNT>,<CS_ACTUAL>,<stst>,<otpw>,<ot>,
 *        <GSTAT>,<uv_cp>                                    every 60 s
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
constexpr double UM_PER_PULSE = 1000.0 / PULSES_PER_MM;    // 0.625

// ---- RMT ------------------------------------------------------------------
constexpr uint32_t RMT_HZ = 1000000;
constexpr uint16_t STEP_HIGH_US = 3;
constexpr size_t CHUNK_SYMBOLS = 128;
constexpr size_t HOME_CHUNK = 16;
constexpr size_t RING = 6;
constexpr size_t QUEUE_DEPTH = 4;
constexpr uint32_t MAX_PERIOD_US = 30000;

// ---- motion ---------------------------------------------------------------
constexpr double ACCEL_MM_S2 = 40.0;
constexpr double PARK_MM_S = 2.0;
constexpr double HOME_SEEK_MM_S = 2.0;
constexpr double HOME_SLOW_MM_S = 0.15;
constexpr double HOME_BACKOFF_MM = 2.0;
constexpr uint8_t HOME_TOUCHES = 3;
constexpr double HOME_TOL_MM = 0.02;
constexpr double END_MARGIN_MM = 2.0;
constexpr double HOME_MAX_TRAVEL_MM = 200.0;
constexpr double PRE_MM = 58.35;
constexpr double XREF_MM = 61.35;
constexpr double SWEEP_MM_S = 1.0;      // default alignment sweep speed
constexpr double SWEEP_MIN_MM_S = 0.05;
constexpr double SWEEP_MAX_MM_S = 2.0;

// ---- hold monitoring ------------------------------------------------------
constexpr uint32_t STAT_PERIOD_MS = 60000;
constexpr uint32_t GSTAT_PERIOD_MS = 1000;

rmt_channel_handle_t rmtChannel = nullptr;
rmt_encoder_handle_t rmtEncoder = nullptr;
rmt_symbol_word_t ringBuf[RING][CHUNK_SYMBOLS];
size_t ringIndex = 0;

HardwareSerial TmcSerial(1);
TMC2209Stepper driver(&TmcSerial, R_SENSE_OHM, DRIVER_ADDRESS);

int64_t posPulses = 0;          // signed, from the homed datum: step_count
bool homed = false, driverReady = false, abortRequested = false;
bool lastDirPositive = true, dirKnown = false;
int64_t limNegPulses = 0, limPosPulses = 0;

bool enabled = false;           // EN low
bool holding = false;           // HOLD: HOME/PARK need CONFIRM
uint8_t expectedCs = 0;         // IRUN = IHOLD written at configuration
int64_t holdSteps = 0;          // step_count when HOLD began
uint16_t holdMscnt = 0;
uint32_t lastStatMs = 0, lastGstatMs = 0;
char line[48];
size_t lineLen = 0;

// ------------------------------------------------------------------ helpers

inline double mmOf(int64_t pulses) { return (double)pulses / PULSES_PER_MM; }
inline int64_t pulsesOf(double mm) { return (int64_t)llround(mm * PULSES_PER_MM); }

/* Between RMT chunks only Ctrl+C is honoured; anything else typed during a
 * move is discarded, so no command can start while the stage is moving. */
bool pollStop() {
  while (Serial.available())
    if (Serial.read() == 3) abortRequested = true;
  return abortRequested;
}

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

/* Trapezoidal step train, precomputed into RMT symbols; unchanged from
 * step_timing_test.ino. Returns the number of pulses emitted. */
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
    if (pollStop()) break;
    if (switchAhead(positive)) break;
    const uint32_t n = (uint32_t)min((size_t)(pulses - done), chunk);
    if (!seeking && homed) {
      // Block only motion that goes further outside the soft limits: after
      // homing the stage sits on the positive switch, 2 mm past the limit.
      // The check uses this chunk's actual length, so a move may end exactly
      // on a limit (SWEEP turns there).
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

/* Section 3 of the task. Written at boot and after any driver reset; leaves
 * EN as it found it. */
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
  driver.semin(0);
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

/* Readable registers come from the chip. IHOLD_IRUN, TPOWERDOWN, TPWMTHRS,
 * TCOOLTHRS and COOLCONF are write-only on the TMC2209, so they are printed
 * as written, and IFCNT (the count of writes the chip accepted) proves they
 * arrived. */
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
                driver.microsteps(), (unsigned long)((chop >> 28) & 1),
                (unsigned long)((chop >> 17) & 1), (unsigned long)(chop & 0xF),
                (unsigned long)((chop >> 15) & 3));
  Serial.printf("# REG,%s,PWMCONF=0x%08lX,pwm_autoscale=%lu\n", tag,
                (unsigned long)pwm, (unsigned long)((pwm >> 18) & 1));
  Serial.printf("# REG,%s,written,IRUN=%u,IHOLD=%u,IHOLDDELAY=%u,TPOWERDOWN=%u,"
                "TPWMTHRS=%lu,TCOOLTHRS=%lu,SEMIN=%u,rms_ma=%u\n",
                tag, driver.irun(), driver.ihold(), driver.iholddelay(),
                driver.TPOWERDOWN(), (unsigned long)driver.TPWMTHRS(),
                (unsigned long)driver.TCOOLTHRS(), driver.semin(),
                driver.rms_current());
  Serial.printf("# REG,%s,IOIN=0x%08lX,version=0x%02X,IFCNT=%u,writes_accepted=%u\n",
                tag, (unsigned long)ioin, (unsigned)(ioin >> 24), ifcnt,
                (uint8_t)(ifcnt - ifcntBefore));
}

bool configureDriver(const char *tag) {
  const uint8_t before = driver.IFCNT();
  const bool ok = writeDriverConfig();
  printDriverConfig(tag, before);
  driver.GSTAT(0x07);                  // write 1s to clear reset, drv_err, uv_cp
  Serial.printf("# DRIVER_CONFIG,%s,ok=%u,expected_CS=%u\n", tag, ok ? 1u : 0u,
                expectedCs);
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
  homed = false; abortRequested = false;
  Serial.printf("HOMING %lu\n", (unsigned long)millis());
  Serial.flush();
  int64_t negT = 0, posT = 0;
  if (!homeEnd(false, &negT)) { Serial.println("# ERR,home_neg"); return false; }
  moveTo(posPulses + pulsesOf(HOME_BACKOFF_MM), HOME_SLOW_MM_S, ACCEL_MM_S2,
         HOME_CHUNK);
  if (!homeEnd(true, &posT)) { Serial.println("# ERR,home_pos"); return false; }
  const int64_t travel = posT - negT;
  posPulses -= negT;                       // datum at the negative switch
  limNegPulses = pulsesOf(END_MARGIN_MM);
  limPosPulses = travel - pulsesOf(END_MARGIN_MM);
  homed = true;
  Serial.printf("HOMED %lu travel_mm=%.4f lim_mm=%.3f..%.3f step_count=%lld\n",
                (unsigned long)millis(), mmOf(travel), mmOf(limNegPulses),
                mmOf(limPosPulses), (long long)posPulses);
  return true;
}

// ------------------------------------------------------------ hold / status
// -------------------------------------------------------------- schedule

constexpr uint32_t BOOT_DELAY_S = 60;
constexpr double WARMUP_MM_S = 5.0;
constexpr uint32_t WARMUP_MIN = 30;
constexpr uint32_t BLOCK_PERIOD_MIN = 30;
constexpr double TRAVERSE_MM_S = 2.0;          // block moves, as the E sessions
constexpr double OVERRUN_MM = 3.0;
constexpr uint32_t DWELL_MS = 2500;            // 2.0 s settling + 0.5 s record
constexpr uint32_t ENERGISE_MS = 1000;         // driver on before a block
constexpr uint32_t MAX_RUN_H = 72;
constexpr double R_LOW_MM = 15.0, R_HIGH_MM = 105.0;

bool runActive = false;
uint32_t runStartMs = 0;

/* Standing still: service the serial port (Ctrl+C stops the run), the driver
 * reset check every second and a STAT line every 60 s. False on abort. */
void checkDriverReset();
void printStat();
bool waitMs(uint32_t ms) {
  const uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    while (Serial.available()) {
      const int c = Serial.read();
      if (c == 3) abortRequested = true;
    }
    if (abortRequested) return false;
    const uint32_t now = millis();
    if (now - lastGstatMs >= GSTAT_PERIOD_MS) { lastGstatMs = now; checkDriverReset(); }
    if (now - lastStatMs >= STAT_PERIOD_MS) { lastStatMs = now; printStat(); }
    delay(5);
  }
  return true;
}

void checkDriverReset() {
  static bool uartLost = false;
  const uint8_t gstat = driver.GSTAT();
  const uint8_t version = (uint8_t)(driver.IOIN() >> 24);
  if (version != TMC2209_VERSION) {
    if (!uartLost)
      Serial.printf("WARN_UART %lu version=0x%02X\n", (unsigned long)millis(), version);
    uartLost = true;
    return;
  }
  if (uartLost) Serial.printf("UART_OK %lu\n", (unsigned long)millis());
  uartLost = false;
  if (!(gstat & 0x05)) return;
  Serial.printf("DRIVER_RESET %lu GSTAT=0x%02X\n", (unsigned long)millis(), gstat);
  const bool wasEnabled = enabled;
  setEnabled(false);
  driverReady = configureDriver("after_reset");
  setEnabled(wasEnabled);
}

void printStat() {
  const uint32_t drv = driver.DRV_STATUS();
  const uint8_t gstat = driver.GSTAT();
  const uint16_t mscnt = (uint16_t)driver.MSCNT();
  const uint8_t cs = (uint8_t)((drv >> 16) & 0x1F);
  const unsigned otpw = (unsigned)(drv & 1), ot = (unsigned)((drv >> 1) & 1);
  Serial.printf("STAT,%lu,%u,%lld,%u,%u,%u,%u,%u,0x%02X,%u\n",
                (unsigned long)millis(), enabled ? 1u : 0u, (long long)posPulses,
                mscnt, cs, (unsigned)((drv >> 31) & 1), otpw, ot, gstat,
                (unsigned)((gstat >> 2) & 1));
  if (enabled && cs != expectedCs)
    Serial.printf("WARN_CURRENT %lu CS_ACTUAL=%u expected=%u\n",
                  (unsigned long)millis(), cs, expectedCs);
  if (otpw || ot)
    Serial.printf("WARN_TEMP %lu otpw=%u ot=%u\n", (unsigned long)millis(), otpw, ot);
}

/* Move, then report whether the target was reached (a switch, a soft limit
 * or Ctrl+C stops a move early). */
bool goTo(double mm, double v) {
  const int64_t target = pulsesOf(mm);
  moveTo(target, v, ACCEL_MM_S2);
  if (posPulses != target) {
    Serial.printf("# ERR,move_incomplete,target_mm=%.4f,x_mm=%.4f,aborted=%u\n", mm,
                  mmOf(posPulses), abortRequested ? 1u : 0u);
    return false;
  }
  return true;
}

/* One stop: approach from below (up) or above, then dwell standing still. */
bool stop(uint32_t block, const char *label, double mm, bool up) {
  if (!goTo(mm + (up ? -OVERRUN_MM : OVERRUN_MM), TRAVERSE_MM_S)) return false;
  if (!goTo(mm, TRAVERSE_MM_S)) return false;
  Serial.printf("STOP,%lu,%lu,%s,%.4f,%lld\n", (unsigned long)millis(),
                (unsigned long)block, label, mmOf(posPulses), (long long)posPulses);
  return waitMs(DWELL_MS);
}

bool runBlock(uint32_t block) {
  Serial.printf("BLOCK_BEGIN,%lu,%lu\n", (unsigned long)millis(), (unsigned long)block);
  const bool ok = stop(block, "R15U", R_LOW_MM, true) &&
                  stop(block, "R15D", R_LOW_MM, false) &&
                  stop(block, "R105U", R_HIGH_MM, true) &&
                  stop(block, "R105D", R_HIGH_MM, false) &&
                  stop(block, "DATUM", XREF_MM, true);
  if (ok) Serial.printf("BLOCK_END,%lu,%lu\n", (unsigned long)millis(), (unsigned long)block);
  return ok;
}

bool warmUp() {
  const uint32_t t0 = millis();
  Serial.printf("WARMUP_BEGIN,%lu,v_mm_s=%.2f,min=%lu\n", (unsigned long)t0,
                WARMUP_MM_S, (unsigned long)WARMUP_MIN);
  uint32_t passes = 0;
  bool toPos = true;
  if (!goTo(mmOf(limNegPulses), WARMUP_MM_S)) return false;
  while (millis() - t0 < WARMUP_MIN * 60000UL) {
    if (!goTo(mmOf(toPos ? limPosPulses : limNegPulses), WARMUP_MM_S)) return false;
    ++passes; toPos = !toPos;
    if (!waitMs(0)) return false;
  }
  Serial.printf("WARMUP_END,%lu,passes=%lu\n", (unsigned long)millis(), (unsigned long)passes);
  return true;
}

void endRun(const char *why) {
  setEnabled(false);
  runActive = false;
  Serial.printf("RUN_END,%lu,%s,x_mm=%.4f,step_count=%lld,motor=off\n",
                (unsigned long)millis(), why, mmOf(posPulses), (long long)posPulses);
}

void runSequence() {
  runActive = true;
  abortRequested = false;
  runStartMs = millis();
  Serial.printf("RUN_BEGIN,%lu\n", (unsigned long)runStartMs);
  if (!driverReady) { endRun("driver_not_ready"); return; }
  setEnabled(true);
  if (!homeBoth()) { endRun("home_failed"); return; }
  if (!warmUp()) { endRun(abortRequested ? "aborted" : "warmup_failed"); return; }
  const uint32_t t0 = millis();
  for (uint32_t k = 0;; ++k) {
    if (millis() - runStartMs >= MAX_RUN_H * 3600000UL) {
      if (!enabled) { setEnabled(true); waitMs(ENERGISE_MS); }
      goTo(PRE_MM, TRAVERSE_MM_S) && goTo(XREF_MM, TRAVERSE_MM_S);
      endRun("max_run");
      return;
    }
    if (!enabled) {
      setEnabled(true);
      Serial.printf("MOTOR_ON,%lu,%lu\n", (unsigned long)millis(), (unsigned long)k);
      if (!waitMs(ENERGISE_MS)) { endRun("aborted"); return; }
    }
    if (!runBlock(k)) { endRun(abortRequested ? "aborted" : "block_failed"); return; }
    setEnabled(false);
    Serial.printf("MOTOR_OFF,%lu,%lu\n", (unsigned long)millis(), (unsigned long)k);
    const uint32_t next = t0 + (k + 1) * BLOCK_PERIOD_MIN * 60000UL - ENERGISE_MS;
    const int32_t wait = (int32_t)(next - millis());
    if (wait > 0 && !waitMs((uint32_t)wait)) { endRun("aborted"); return; }
  }
}

// ----------------------------------------------------------------- boot

void handleLine(char *s) {
  for (char *p = s; *p; ++p) *p = (char)toupper((unsigned char)*p);
  if (!strcmp(s, "STATUS")) printStat();
  else if (!strcmp(s, "RUN")) runSequence();
  else if (!strcmp(s, "OFF")) { setEnabled(false); Serial.println("MOTOR_OFF,manual"); }
  else if (*s) Serial.printf("# UNKNOWN,%s (RUN STATUS OFF, Ctrl+C stops a run)\n", s);
}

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
  Serial.printf("BOOT %lu fw=thermal_slope GSTAT=0x%02X\n", (unsigned long)millis(),
                driver.GSTAT());
  if (!rmtBegin()) Serial.println("# ERR,rmt_init_failed");
  driverReady = configureDriver("boot");
  if (!driverReady) Serial.println("# ERR,driver_config_failed (is VM on?)");
  Serial.printf("# SCHEDULE,warmup=%lu min at %.1f mm/s,block every %lu min,"
                "stops=R15U R15D R105U R105D DATUM,dwell_ms=%lu,motor_off_in_holds=1,"
                "max_run_h=%lu\n", (unsigned long)WARMUP_MIN, WARMUP_MM_S,
                (unsigned long)BLOCK_PERIOD_MIN, (unsigned long)DWELL_MS,
                (unsigned long)MAX_RUN_H);
  Serial.printf("# AUTOSTART in %lu s (any key cancels)\n", (unsigned long)BOOT_DELAY_S);
  lastStatMs = lastGstatMs = millis();
  const uint32_t t0 = millis();
  while (millis() - t0 < BOOT_DELAY_S * 1000UL) {
    if (Serial.available()) {
      while (Serial.available()) Serial.read();
      Serial.println("# AUTOSTART cancelled; commands: RUN STATUS OFF");
      return;
    }
    delay(20);
  }
  runSequence();
}

void loop() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      line[lineLen] = '\0';
      if (lineLen) handleLine(line);
      lineLen = 0;
    } else if (c == 3) {
      lineLen = 0;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = c;
    }
  }
  const uint32_t now = millis();
  if (now - lastGstatMs >= GSTAT_PERIOD_MS) { lastGstatMs = now; checkDriverReset(); }
  if (now - lastStatMs >= STAT_PERIOD_MS) { lastStatMs = now; printStat(); }
  delay(5);
}
