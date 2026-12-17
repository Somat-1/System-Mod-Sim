/*
 * Stationary drift hold - ESP32-S3 + TMC2209.
 *
 * Parks the stage at the datum x_ref = 61.35 mm and holds it there with the
 * driver energised at 400 mA and no step pulses, for as long as the board has
 * power, while the interferometer records the drift. Homing, the RMT step
 * train and the driver set-up are step_timing_test.ino's (the E-session
 * firmware); there is no new motion code.
 *
 * BOOT never moves and never enables the driver. Opening the serial port can
 * reset the ESP32 (DTR/RTS), and an automatic re-home in the middle of a hold
 * would destroy the measurement. Motion only happens on HOME or PARK.
 *
 * Commands, one per line (case-insensitive):
 *   HOME    E-session homing: negative (motor-side) switch first, 2 mm/s
 *           seek and three 0.15 mm/s touches, then the positive switch;
 *           soft limits 2 mm inside each switch.
 *   PARK    1/16, 2 mm/s, 40 mm/s^2 to 58.35 mm, then up to 61.35 mm, so the
 *           final 3 mm approach is from below. Prints PARKED and enters HOLD.
 *   HOLD    driver enabled, no step pulses. While holding, HOME and PARK are
 *           refused unless followed by CONFIRM ("PARK CONFIRM").
 *   OFF     driver disabled (EN high).     ON  driver enabled, no motion.
 *   STATUS  one STAT line now.
 *   SWEEP [v]  interferometer alignment: shuttles continuously between the
 *           two soft limits at v mm/s (default 1.0, 0.05-2.0), 40 mm/s^2,
 *           until Ctrl+C. Prints SWEEP_END at every turn and SWEEP_DONE when
 *           stopped; the stage then stands still with the driver enabled.
 *   END NEG|POS [v]  one move to the motor-side (NEG) or far (POS) soft
 *           limit at v mm/s (default 1.0), then stands still, driver enabled.
 *           Prints AT_END on arrival.
 *   Ctrl+C  aborts a HOME, PARK or SWEEP between RMT chunks.
 *
 * Every 60 s while standing still:
 *   STAT,<millis>,<enabled>,<step_count>,<MSCNT>,<CS_ACTUAL>,<stst>,<otpw>,
 *        <ot>,<GSTAT>,<uv_cp>
 * step_count is the signed microstep count from the homed datum (1/16,
 * 0.625 um each). GSTAT is checked every second as well: a driver reset or
 * charge-pump undervoltage rewrites the configuration and re-enables the
 * driver if it was enabled, without moving.
 *
 * Nothing is read from the driver during HOME or PARK; driver polling
 * resumes only once the stage is standing still.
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

void enterHold() {
  setEnabled(true);
  holding = true;
  holdSteps = posPulses;
  holdMscnt = (uint16_t)driver.MSCNT();
  lastStatMs = millis();
  Serial.printf("HOLD %lu %lld %u\n", (unsigned long)millis(),
                (long long)posPulses, holdMscnt);
}

/* GSTAT.reset or GSTAT.uv_cp: the driver lost its configuration (and may now
 * be in StealthChop or at another current). Rewrite it and restore EN as it
 * was, without a single step. */
void checkDriverReset() {
  static bool uartLost = false;
  const uint8_t gstat = driver.GSTAT();
  const uint8_t version = (uint8_t)(driver.IOIN() >> 24);
  if (version != TMC2209_VERSION) {
    // No answer (VM off?): report once, not every second.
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
  if (holding) {
    // A reset restarts the microstep counter; log the new reference once.
    const uint16_t mscnt = (uint16_t)driver.MSCNT();
    Serial.printf("HOLD_REBASE %lu MSCNT=%u was=%u\n", (unsigned long)millis(),
                  mscnt, holdMscnt);
    holdMscnt = mscnt;
  }
}

void printStat() {
  const uint32_t drv = driver.DRV_STATUS();
  const uint8_t gstat = driver.GSTAT();
  const uint16_t mscnt = (uint16_t)driver.MSCNT();
  const uint8_t cs = (uint8_t)((drv >> 16) & 0x1F);
  const unsigned stst = (unsigned)((drv >> 31) & 1);
  const unsigned otpw = (unsigned)(drv & 1);
  const unsigned ot = (unsigned)((drv >> 1) & 1);
  Serial.printf("STAT,%lu,%u,%lld,%u,%u,%u,%u,%u,0x%02X,%u\n",
                (unsigned long)millis(), enabled ? 1u : 0u,
                (long long)posPulses, mscnt, cs, stst, otpw, ot, gstat,
                (unsigned)((gstat >> 2) & 1));
  if (enabled && cs != expectedCs)
    Serial.printf("WARN_CURRENT %lu CS_ACTUAL=%u expected=%u\n",
                  (unsigned long)millis(), cs, expectedCs);
  if (holding && posPulses != holdSteps)
    Serial.printf("WARN_STEPS %lu step_count=%lld hold=%lld\n",
                  (unsigned long)millis(), (long long)posPulses,
                  (long long)holdSteps);
  if (holding && mscnt != holdMscnt)
    Serial.printf("WARN_MSCNT %lu MSCNT=%u hold=%u\n", (unsigned long)millis(),
                  mscnt, holdMscnt);
  if (otpw || ot)
    Serial.printf("WARN_TEMP %lu otpw=%u ot=%u\n", (unsigned long)millis(), otpw, ot);
}

// ----------------------------------------------------------------- commands

void cmdPark() {
  if (!homed) { Serial.println("# ERR,not_homed (send HOME first)"); return; }
  if (!driverReady) { Serial.println("# ERR,driver_not_ready"); return; }
  holding = false;
  abortRequested = false;
  setEnabled(true);
  Serial.printf("PARKING %lu pre_mm=%.3f xref_mm=%.3f\n", (unsigned long)millis(),
                PRE_MM, XREF_MM);
  Serial.flush();
  moveTo(pulsesOf(PRE_MM), PARK_MM_S, ACCEL_MM_S2);
  if (!abortRequested) moveTo(pulsesOf(XREF_MM), PARK_MM_S, ACCEL_MM_S2);
  if (abortRequested || posPulses != pulsesOf(XREF_MM)) {
    Serial.printf("# ERR,park_incomplete,x_mm=%.6f,aborted=%u\n",
                  mmOf(posPulses), abortRequested ? 1u : 0u);
    return;
  }
  Serial.printf("PARKED %lu %lld %u\n", (unsigned long)millis(),
                (long long)posPulses, (unsigned)driver.MSCNT());
  enterHold();
}

/* Continuous shuttle between the soft limits for aligning the interferometer
 * over the travel. Nothing is read from the driver while it runs; one line is
 * printed at each turn, between moves. */
void cmdSweep(double v) {
  if (!homed) { Serial.println("# ERR,not_homed (send HOME first)"); return; }
  if (!driverReady) { Serial.println("# ERR,driver_not_ready"); return; }
  if (v < SWEEP_MIN_MM_S || v > SWEEP_MAX_MM_S) {
    Serial.printf("# ERR,sweep_speed %.3f outside %.2f..%.2f mm/s\n", v,
                  SWEEP_MIN_MM_S, SWEEP_MAX_MM_S);
    return;
  }
  holding = false;
  abortRequested = false;
  setEnabled(true);
  Serial.printf("SWEEP_BEGIN %lu v_mm_s=%.3f lim_mm=%.3f..%.3f x_mm=%.4f "
                "(Ctrl+C stops)\n", (unsigned long)millis(), v, mmOf(limNegPulses),
                mmOf(limPosPulses), mmOf(posPulses));
  Serial.flush();
  moveTo(limNegPulses, v, ACCEL_MM_S2);
  uint32_t passes = 0;
  bool toPos = true;
  while (!abortRequested) {
    if (posPulses != (toPos ? limNegPulses : limPosPulses)) break;   // blocked
    Serial.printf("SWEEP_END %lu pass=%lu at=%s x_mm=%.4f\n", (unsigned long)millis(),
                  (unsigned long)passes, toPos ? "neg" : "pos", mmOf(posPulses));
    moveTo(toPos ? limPosPulses : limNegPulses, v, ACCEL_MM_S2);
    if (!abortRequested) ++passes;
    toPos = !toPos;
  }
  Serial.printf("SWEEP_DONE %lu passes=%lu x_mm=%.4f step_count=%lld aborted=%u\n",
                (unsigned long)millis(), (unsigned long)passes, mmOf(posPulses),
                (long long)posPulses, abortRequested ? 1u : 0u);
  if (!abortRequested) Serial.println("# ERR,sweep_blocked (switch or limit before the end)");
  abortRequested = false;
}

/* One move to a soft limit, for moving the stage end to end on command. */
void cmdEnd(char *arg) {
  if (!homed) { Serial.println("# ERR,not_homed (send HOME first)"); return; }
  if (!driverReady) { Serial.println("# ERR,driver_not_ready"); return; }
  const bool pos = arg && !strncmp(arg, "POS", 3);
  const bool neg = arg && !strncmp(arg, "NEG", 3);
  if (!pos && !neg) { Serial.println("# ERR,end_needs NEG or POS"); return; }
  const char *vs = arg + 3;
  while (*vs == ' ') ++vs;
  const double v = *vs ? atof(vs) : SWEEP_MM_S;
  if (v < SWEEP_MIN_MM_S || v > SWEEP_MAX_MM_S) {
    Serial.printf("# ERR,end_speed %.3f outside %.2f..%.2f mm/s\n", v,
                  SWEEP_MIN_MM_S, SWEEP_MAX_MM_S);
    return;
  }
  holding = false;
  abortRequested = false;
  setEnabled(true);
  const int64_t target = pos ? limPosPulses : limNegPulses;
  Serial.printf("MOVING %lu to=%s v_mm_s=%.3f from_mm=%.4f to_mm=%.4f (Ctrl+C stops)\n",
                (unsigned long)millis(), pos ? "pos" : "neg", v, mmOf(posPulses),
                mmOf(target));
  Serial.flush();
  moveTo(target, v, ACCEL_MM_S2);
  if (abortRequested || posPulses != target) {
    Serial.printf("# ERR,end_incomplete,x_mm=%.4f,aborted=%u\n", mmOf(posPulses),
                  abortRequested ? 1u : 0u);
    abortRequested = false;
    return;
  }
  Serial.printf("AT_END %lu %s x_mm=%.4f step_count=%lld MSCNT=%u\n",
                (unsigned long)millis(), pos ? "pos" : "neg", mmOf(posPulses),
                (long long)posPulses, (unsigned)driver.MSCNT());
}

void handleLine(char *s) {
  for (char *p = s; *p; ++p) *p = (char)toupper((unsigned char)*p);
  char *arg = strchr(s, ' ');
  if (arg) { *arg++ = '\0'; while (*arg == ' ') ++arg; }
  const bool confirmed = arg && strcmp(arg, "CONFIRM") == 0;
  const bool motion = !strcmp(s, "HOME") || !strcmp(s, "PARK") || !strcmp(s, "SWEEP") ||
                      !strcmp(s, "END");

  if (motion && holding && !confirmed) {
    Serial.printf("# IGNORED,%s,holding (send '%s CONFIRM' to move)\n", s, s);
    return;
  }
  if (!strcmp(s, "HOME")) {
    if (!driverReady) { Serial.println("# ERR,driver_not_ready"); return; }
    holding = false;
    setEnabled(true);
    homeBoth();
    Serial.println("# homed and standing still; PARK to go to x_ref");
  } else if (!strcmp(s, "PARK")) {
    cmdPark();
  } else if (!strcmp(s, "SWEEP")) {
    cmdSweep(arg && *arg && !confirmed ? atof(arg) : SWEEP_MM_S);
  } else if (!strcmp(s, "END")) {
    cmdEnd(arg);
  } else if (!strcmp(s, "HOLD")) {
    enterHold();
  } else if (!strcmp(s, "OFF")) {
    setEnabled(false);
    Serial.printf("MOTOR_OFF %lu %u\n", (unsigned long)millis(),
                  (unsigned)driver.MSCNT());
  } else if (!strcmp(s, "ON")) {
    setEnabled(true);
    Serial.printf("MOTOR_ON %lu %u\n", (unsigned long)millis(),
                  (unsigned)driver.MSCNT());
  } else if (!strcmp(s, "STATUS")) {
    printStat();
  } else if (*s) {
    Serial.printf("# UNKNOWN,%s (HOME PARK SWEEP END HOLD OFF ON STATUS)\n", s);
  }
  lastGstatMs = millis();
}

const char *resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "poweron";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "int_wdt";
    case ESP_RST_TASK_WDT: return "task_wdt";
    case ESP_RST_WDT: return "wdt";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_USB: return "usb";
    case ESP_RST_EXT: return "external";
    default: return "other";
  }
}

void setup() {
  pinMode(EN_PIN, OUTPUT); digitalWrite(EN_PIN, HIGH);   // disabled, and stays so
  pinMode(STEP_PIN, OUTPUT); digitalWrite(STEP_PIN, LOW);
  pinMode(DIR_PIN, OUTPUT); digitalWrite(DIR_PIN, HIGH);
  pinMode(SW_NEG_PIN, INPUT_PULLUP);
  pinMode(SW_POS_PIN, INPUT_PULLUP);
  Serial.begin(115200);
  const uint32_t start = millis();
  while (!Serial && millis() - start < 3000) delay(10);
  delay(200);

  TmcSerial.begin(DRIVER_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  delay(100);
  const uint8_t bootGstat = driver.GSTAT();
  const uint32_t bootIoin = driver.IOIN();
  const uint32_t bootDrv = driver.DRV_STATUS();
  Serial.printf("BOOT %lu fw=drift_hold reset=%s GSTAT=0x%02X IOIN=0x%08lX "
                "DRV_STATUS=0x%08lX\n",
                (unsigned long)millis(), resetReason(), bootGstat,
                (unsigned long)bootIoin, (unsigned long)bootDrv);
  if (!rmtBegin()) Serial.println("# ERR,rmt_init_failed");
  driverReady = configureDriver("boot");
  if (!driverReady) Serial.println("# ERR,driver_config_failed (is VM on?)");
  Serial.printf("# READY,driver=%u,rmt=%u,enabled=0,homed=0,um_per_pulse=%.4f,"
                "xref_mm=%.3f\n",
                driverReady ? 1u : 0u, rmtChannel ? 1u : 0u, UM_PER_PULSE, XREF_MM);
  Serial.println("# No motion on boot. Commands: HOME PARK SWEEP END HOLD OFF ON STATUS");
  lastStatMs = lastGstatMs = millis();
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
  if (now - lastGstatMs >= GSTAT_PERIOD_MS) {
    lastGstatMs = now;
    checkDriverReset();
  }
  if (now - lastStatMs >= STAT_PERIOD_MS) {
    lastStatMs = now;
    printStat();
  }
  delay(5);
}
