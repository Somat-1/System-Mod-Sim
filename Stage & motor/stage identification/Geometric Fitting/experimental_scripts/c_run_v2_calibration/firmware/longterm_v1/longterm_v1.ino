/*
 * longterm_v1 - ESP32-S3 + TMC2209.  MODE=CAL: the short calibration for model v2
 * (C_run_v2_calibration_1h.md): warm-up beforehand, CAL 0, the table upload and
 * CHECK 0, all on ONE homing.
 * The long-term program (the second document) is not in this build:
 * START_LONGTERM is refused with a message, and the board stays in WAIT_TABLE.
 *
 * Motion engine, homing, the A/B blocks, the driver checks and the flash log
 * are those of thermal_slope_v3 (nights 2-3); the TMC2209 read fix is MS1's.
 *
 * COMMANDS (one per line; Ctrl+C = ABORT)
 *   CAL [runin_min]  cycle 0: HOME (only if not homed) -> PARK -> RUN-IN runin_min
 *                    (default 0 = none) -> ISO U run 1 -> ISO U run 2 -> block A
 *                    -> block B -> PARK, EV CAL_DONE, state WAIT_TABLE, motor
 *                    stays ON (MOTOR OFF or WARMUP next)
 *   HOME             home and park at the datum (refused once a calibration
 *                    exists; HOME FORCE overrides, logged)
 *   CENTRE           park at the datum 61.35 mm from below via 58.35 mm
 *   WARMUP [min]     run-in 10 <-> 110 mm at 3 mm/s, then park; without min (or 0)
 *                    it runs until STOP or CAL.  In WAIT_TABLE it returns to
 *                    WAIT_TABLE with the motor off.
 *   CAL (during a WARMUP started in READY) ends the warm-up at the 10 mm end of a
 *                    pass and runs CAL 0 directly from there (no park between)
 *   STOP             end a WARMUP after the current pass
 *   MOTOR ON|OFF     only while parked
 *   TABLE BEGIN <name> <n_lines> <crc32> / <n lines> / TABLE END   (motor off)
 *   TABLE ACTIVATE <name> | TABLE INFO | TABLE LIST
 *   CHECK [runin_min] RUN-IN runin_min (default 0) -> ISO C (active table) -> ISO U
 *                    -> block A -> PARK, motor off, WAIT_TABLE
 *   DENSE <center_mm> 101 targets at 0.12 mm over 12 mm (E1 design), both passes
 *   START_LONGTERM   refused in this build
 *   STATUS  PLAN  LOGS  LOGDUMP [n]  ABORT
 *
 * During a sequence only ABORT, STATUS and PLAN are acted on.  ABORT finishes
 * the current stop or pass, parks and returns to the state the sequence started
 * from (CAL -> READY with the motor on; CHECK, DENSE -> WAIT_TABLE).  STOP ends a
 * WARMUP at the end of the current pass and parks.
 *
 * LOG LINES (USB, and the flash log /log_NNN.log, one file per boot)
 *   STOP,<ms>,<cycle>,<run_id>,<U|C|D>,<up|down>,<target_id>,<step_cmd>,
 *        <step_count>,<MSCNT>,<arrive_ms>,<leave_ms>    (ISO and dense stops;
 *        record window = the last 0.5 s before leave_ms)
 *   BSTOP,<ms>,<block>,<A|B>,<seq>,<stop_no>,<target_mm>,<U|D>,<step_count>,
 *        <MSCNT>,<arrive_ms>,<leave_ms>                 (block stops, 8 s dwell)
 *   EV,<ms>,RUN_BEGIN,<run_id>,<mode>,<table>,<crc32>  EV,<ms>,RUN_END,<run_id>,<stops>
 *   EV,<ms>,T0 | SEQ_BEGIN | SEQ_END | PARKED | MOTOR_ON | MOTOR_OFF | RUNIN_* |
 *        BLOCK_BEGIN | BLOCK_END | CAL_DONE | WAIT_TABLE | DENSE_BEGIN | DENSE_END
 *   STAT,<ms>,<enabled>,<step_count>,<MSCNT>,<CS_ACTUAL>,<stst>,<otpw>,<ot>,<GSTAT>,
 *        <uv_cp>,<state>                                (60 s grid, at standstill)
 *   TABLE_OK <name> <crc32> <model_sha256> | TABLE_ERR <reason> | FAULT,... | WARN,...
 *
 * SAFETY: an end switch, a soft limit, ot, a short, drv_err or a driver reset
 * (also while the motor is off: MSCNT would restart and the step count would
 * no longer match the rotor) is a FAULT: park if possible, motor off, the
 * homing is declared invalid and motion is refused until the board is reset.
 * The driver UART is read only while the stage stands still.  No motion on boot.
 *
 * WIRING as the ISO firmware: STEP 7, DIR 8, EN 9 (active low), TMC UART
 * TX 17 / RX 18, end switches NEG 10 / POS 11 (NO to ground, pull-up).
 */

#include <Arduino.h>
#include <TMCStepper.h>
#include <esp_system.h>
#include <LittleFS.h>
#include <Preferences.h>
#include "driver/rmt_tx.h"
#include "cal_tables.h"
#include "cal_types.h"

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
constexpr double PULSES_PER_MM = 1600.0;    // 2 mm lead, 200 steps, 1/16
constexpr double STEP_UM = 1000.0 / PULSES_PER_MM;

// ---- RMT ------------------------------------------------------------------
constexpr uint32_t RMT_HZ = 1000000;
constexpr uint16_t STEP_HIGH_US = 3;
constexpr size_t CHUNK_SYMBOLS = 128;
constexpr size_t HOME_CHUNK = 16;
constexpr size_t RING = 6;
constexpr size_t QUEUE_DEPTH = 4;
constexpr uint32_t MAX_PERIOD_US = 30000;

// ---- homing (as all E-sessions) -------------------------------------------
constexpr double ACCEL_MM_S2 = 40.0;
constexpr double HOME_SEEK_MM_S = 2.0;
constexpr double HOME_SLOW_MM_S = 0.15;
constexpr double HOME_BACKOFF_MM = 2.0;
constexpr uint8_t HOME_TOUCHES = 3;
constexpr double HOME_TOL_MM = 0.02;
constexpr double END_MARGIN_MM = 2.0;
constexpr double HOME_MAX_TRAVEL_MM = 200.0;

// ---- positions (microsteps from the homed datum) ---------------------------
constexpr int64_t P_15 = 24000, P_40 = 64000, P_80 = 128000, P_105 = 168000;
constexpr int64_t P_VIA_LO = 19200, P_VIA_HI = 172800;
constexpr int64_t P_DATUM = 98160, P_PRE = 93360;
constexpr int64_t P_RUNIN_LO = 16000, P_RUNIN_HI = 176000;
constexpr int64_t ISO_OVERRUN = 4800;           // 3 mm
constexpr int64_t DENSE_SPACING = 192;          // 0.12 mm, three motor cycles
constexpr uint8_t DENSE_N = 101;
static_assert(P_DATUM % 16 == 0 && P_DATUM - P_PRE == 4800, "datum on a full step, from below");

// ---- timing ---------------------------------------------------------------
constexpr double V_MOVE_MM_S = 2.0;
constexpr double V_RUNIN_MM_S = 3.0;
constexpr uint32_t SETTLE_MS = 2000, RECORD_MS = 500;    // ISO and dense stops (E5)
constexpr uint32_t BLOCK_DWELL_MS = 8000;                 // blocks (nights 2-3)
constexpr uint32_t RUNIN_DEFAULT_MIN = 0, WARMUP_DEFAULT_MIN = 0, RUNIN_MAX_MIN = 600;
constexpr uint32_t STAT_PERIOD_MS = 60000, CHECK_PERIOD_MS = 1000;
constexpr double SWITCH_GUARD_MM = 5.0;

// ---- tables ---------------------------------------------------------------
constexpr double TABLE_MAX_CORR_UM = 10.0;
constexpr uint32_t UPLOAD_IDLE_MS = 30000;

// ---- blocks (thermal_slope_v2) ---------------------------------------------
struct Step { int64_t target; bool stop; };
const Step BLOCK_A[] = {
  {P_VIA_LO, false}, {P_15, true}, {P_40, true}, {P_80, true}, {P_105, true},
  {P_VIA_HI, false}, {P_105, true}, {P_80, true}, {P_40, true}, {P_15, true},
  {P_VIA_LO, false}, {P_15, true}, {P_PRE, false}, {P_DATUM, true}};
const Step BLOCK_B[] = {
  {P_VIA_HI, false}, {P_105, true}, {P_80, true}, {P_40, true}, {P_15, true},
  {P_VIA_LO, false}, {P_15, true}, {P_40, true}, {P_80, true}, {P_105, true},
  {P_VIA_HI, false}, {P_105, true}, {P_PRE, false}, {P_DATUM, true}};
constexpr uint8_t N_BLOCK_STEPS = sizeof(BLOCK_A) / sizeof(BLOCK_A[0]);

// ---- driver with the zero-CRC read fix (MS1, 14 Dec 2026) -------------------
#ifndef SIM_HOST
class FixedDriver : public TMC2209Stepper {
 public:
  using TMC2209Stepper::TMC2209Stepper;

 protected:
  // TMCStepper 0.7.3 throws away a valid reply whose CRC byte is 0 and returns
  // 0; only a timeout (the whole reply 0) is an error.
  uint32_t read(uint8_t addr) override {
    uint8_t request[4] = {0x05, DRIVER_ADDRESS, addr, 0x00};
    request[3] = calcCRC(request, 3);
    for (uint8_t attempt = 0; attempt < 2; ++attempt) {
      const uint64_t reply = _sendDatagram(request, 3, 5);
      delay(2);
      uint8_t bytes[7];
      for (uint8_t i = 0; i < 7; ++i) bytes[i] = (uint8_t)(reply >> (56 - 8 * i));
      CRCerror = reply == 0 || calcCRC(bytes, 7) != (uint8_t)reply;
      if (!CRCerror) return (uint32_t)(reply >> 8);
    }
    return 0;
  }
};
#else
using FixedDriver = TMC2209Stepper;
#endif

// ---- log to USB and flash ---------------------------------------------------
constexpr size_t LOG_RAM = 48 * 1024;
constexpr size_t LOG_MIN_FREE = 200 * 1024;

uint32_t crc32Update(uint32_t crc, const uint8_t *p, size_t n) {
  crc = ~crc;
  while (n--) {
    crc ^= *p++;
    for (uint8_t k = 0; k < 8; ++k) crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1)));
  }
  return ~crc;
}

class SessionLog {
 public:
  void begin() {
    ready_ = LittleFS.begin(false) || LittleFS.begin(true);
    if (!ready_) return;
    while (next_ < 1000 && LittleFS.exists(nameOf(next_))) ++next_;
    open_ = next_ < 1000 && freeBytes() >= LOG_MIN_FREE;
    current_ = next_;
    if (open_) ++next_;
  }
  bool ready() const { return ready_; }
  size_t freeBytes() { return ready_ ? LittleFS.totalBytes() - LittleFS.usedBytes() : 0; }
  // Only while the stage stands still: a flash write stalls the CPU.
  void flush() {
    if (!open_ || len_ == 0) return;
    File f = LittleFS.open(nameOf(current_), "a");
    const size_t n = f ? f.write((const uint8_t *)buf_, len_) : 0;
    if (f) f.close();
    if (n < len_) ++errors_;
    stored_ += n;
    if (n && n < len_) memmove(buf_, buf_ + n, len_ - n);
    len_ -= n;
  }
  int printf(const char *fmt, ...) __attribute__((format(printf, 2, 3))) {
    char b[400];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    if (n < 0) return 0;
    if (n >= (int)sizeof(b)) n = sizeof(b) - 1;
    Serial.printf("%s", b);
    if (open_) {
      if (len_ + n <= LOG_RAM) { memcpy(buf_ + len_, b, n); len_ += n; }
      else lost_ += n;
    }
    return n;
  }
  void println(const char *s) { printf("%s\n", s); }
  const char *nameOf(uint16_t i) {
    snprintf(name_, sizeof(name_), "/log_%03u.log", (unsigned)i);
    return name_;
  }
  const char *currentName() { return open_ ? nameOf(current_) : "NONE"; }
  uint16_t count() const { return next_; }
  uint32_t lost() const { return lost_; }
  uint32_t errors() const { return errors_; }

 private:
  char buf_[LOG_RAM];
  char name_[20];
  size_t len_ = 0;
  uint16_t next_ = 0, current_ = 0;
  uint32_t lost_ = 0, errors_ = 0, stored_ = 0;
  bool ready_ = false, open_ = false;
};
SessionLog Out;

// ---- tables -----------------------------------------------------------------
Table utab, ctab, scratch;


// ---- state ------------------------------------------------------------------
rmt_channel_handle_t rmtChannel = nullptr;
rmt_encoder_handle_t rmtEncoder = nullptr;
rmt_symbol_word_t ringBuf[RING][CHUNK_SYMBOLS];
size_t ringIndex = 0;
HardwareSerial TmcSerial(1);
FixedDriver driver(&TmcSerial, R_SENSE_OHM, DRIVER_ADDRESS);

int64_t posPulses = 0;
bool homed = false, driverReady = false, rmtReady = false;
bool lastDirPositive = true, dirKnown = false;
int64_t limNegPulses = 0, limPosPulses = 0, travelPulses = 0;
bool enabled = false;
uint8_t expectedCs = 0;
State state = S_IDLE;
bool busy = false;                       // a sequence is running
bool abortRequested = false, stopRequested = false, statusPending = false;
const char *faultCause = nullptr;
bool faultParkable = false, inFault = false;
bool calDone = false;                    // cycle 0 finished on this homing
bool calAfterWarmup = false;             // CAL was sent during WARMUP: CAL 0 follows directly
bool chainedCal = false;                 // this CAL follows the warm-up without a park
bool atDatum = false;
uint32_t T0 = 0;
uint16_t runId = 0;
uint32_t blocksDone = 0;
int16_t lastCs = -1;
uint8_t lastOtpw = 0;
bool uartLost = false;
uint32_t lastStatMs = 0, lastCheckMs = 0, lastFlushMs = 0;
uint32_t lastArriveMs = 0;
int64_t mscntRefPos = 0;
uint16_t mscntRef = 0;
int8_t mscntSigma = 0;                   // +1/-1 once known: MSCNT per pulse sign
char line[200];
size_t lineLen = 0;
// upload
bool uploading = false;
char upName[25];
uint16_t upExpected = 0, upCount = 0;
uint32_t upCrcExpected = 0, upCrc = 0, upLastMs = 0;
String upText;

inline double mmOf(int64_t p) { return (double)p / PULSES_PER_MM; }
inline int64_t pulsesOf(double mm) { return (int64_t)llround(mm * PULSES_PER_MM); }
inline unsigned long ms() { return (unsigned long)millis(); }

bool switchPressed(uint8_t pin) {
  if (digitalRead(pin) != SWITCH_ACTIVE_LEVEL) return false;
  delayMicroseconds(300);
  return digitalRead(pin) == SWITCH_ACTIVE_LEVEL;
}
bool switchNeg() { return switchPressed(SW_NEG_PIN); }
bool switchPos() { return switchPressed(SW_POS_PIN); }
bool switchAhead(bool positive) { return positive ? switchPos() : switchNeg(); }

void pollSerial();

// ---- RMT ----------------------------------------------------------------------
bool rmtBegin() {
  rmt_tx_channel_config_t cfg = {};
  cfg.gpio_num = (gpio_num_t)STEP_PIN;
  cfg.clk_src = RMT_CLK_SRC_DEFAULT;
  cfg.resolution_hz = RMT_HZ;
  cfg.mem_block_symbols = 64;
  cfg.trans_queue_depth = QUEUE_DEPTH;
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

/* Trapezoidal step train (thermal_slope).  Between chunks the USB port is read
 * (commands are only queued) and the switch ahead is checked; the driver UART
 * is not touched.  Stops early at a switch or a soft limit. */
uint32_t emitPulses(uint32_t pulses, bool positive, double v_mm_s, size_t chunk, bool seeking) {
  if (pulses == 0) return 0;
  setDirection(positive);
  const double vMax = v_mm_s * PULSES_PER_MM;
  const double accel = ACCEL_MM_S2 * PULSES_PER_MM;
  uint32_t nAcc = (uint32_t)(vMax * vMax / (2.0 * accel));
  if (2 * nAcc > pulses) nAcc = pulses / 2;
  uint32_t done = 0;
  while (done < pulses) {
    pollSerial();
    if (state == S_HOMING && abortRequested) break;
    if (switchAhead(positive)) break;
    const uint32_t n = (uint32_t)min((size_t)(pulses - done), chunk);
    if (!seeking && homed) {
      const int64_t next = posPulses + (positive ? (int64_t)n : -(int64_t)n);
      if ((positive && next > limPosPulses) || (!positive && next < limNegPulses)) break;
    }
    rmt_symbol_word_t *buf = ringBuf[ringIndex];
    ringIndex = (ringIndex + 1) % RING;
    for (uint32_t k = 0; k < n; ++k) {
      const uint32_t i = done + k;
      double v;
      if (i < nAcc) v = sqrt(2.0 * accel * (double)(i + 1));
      else if (i >= pulses - nAcc) v = sqrt(2.0 * accel * (double)(pulses - i));
      else v = vMax;
      if (v < 1.0) v = 1.0;
      makeSymbol(buf[k], (uint32_t)llround(1000000.0 / v));
    }
    rmt_transmit_config_t tx = {};
    tx.loop_count = 0;
    if (rmt_transmit(rmtChannel, rmtEncoder, buf, n * sizeof(rmt_symbol_word_t), &tx) != ESP_OK) break;
    done += n;
    posPulses += positive ? (int64_t)n : -(int64_t)n;
  }
  rmt_tx_wait_all_done(rmtChannel, -1);
  return done;
}

uint32_t moveTo(int64_t target, double v, size_t chunk = CHUNK_SYMBOLS, bool seeking = false) {
  const int64_t delta = target - posPulses;
  if (delta == 0) return 0;
  const bool positive = delta > 0;
  return emitPulses((uint32_t)(positive ? delta : -delta), positive, v, chunk, seeking);
}

// ---- driver -------------------------------------------------------------------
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
  return ((driver.CHOPCONF() & MASK) >> 24) == code && (gconf & (1UL << 2)) && !(gconf & 1UL);
}

bool configureDriver(const char *tag) {
  const uint8_t before = driver.IFCNT();
  const bool ok = writeDriverConfig();
  const uint32_t gconf = driver.GCONF(), chop = driver.CHOPCONF(), ioin = driver.IOIN();
  Out.printf("# REG,%s,GCONF=0x%08lX,CHOPCONF=0x%08lX,IOIN=0x%08lX,IRUN=%u,IHOLD=%u,"
             "microsteps=%u,intpol=%lu,writes_accepted=%u\n",
             tag, (unsigned long)gconf, (unsigned long)chop, (unsigned long)ioin,
             (unsigned)driver.irun(), (unsigned)driver.ihold(), (unsigned)driver.microsteps(),
             (unsigned long)((chop >> 28) & 1), (unsigned)(uint8_t)(driver.IFCNT() - before));
  driver.GSTAT(0x07);
  Out.printf("# DRIVER_CONFIG,%s,ok=%u,expected_CS=%u\n", tag, ok ? 1u : 0u, (unsigned)expectedCs);
  return ok;
}

void setEnabled(bool on, const char *why) {
  if (on == enabled) return;
  digitalWrite(EN_PIN, on ? LOW : HIGH);
  enabled = on;
  Out.printf("EV,%lu,%s,%s,%lld,%u,%s\n", ms(), on ? "MOTOR_ON" : "MOTOR_OFF", why,
             (long long)posPulses, (unsigned)driver.MSCNT(), STATE_NAMES[state]);
}

void printStat() {
  const uint32_t drv = driver.DRV_STATUS();
  const uint8_t gstat = driver.GSTAT();
  const uint16_t mscnt = (uint16_t)driver.MSCNT();
  Out.printf("STAT,%lu,%u,%lld,%u,%u,%u,%u,%u,0x%02X,%u,%s\n", ms(), enabled ? 1u : 0u,
             (long long)posPulses, (unsigned)mscnt, (unsigned)((drv >> 16) & 0x1F),
             (unsigned)((drv >> 31) & 1), (unsigned)(drv & 1), (unsigned)((drv >> 1) & 1),
             (unsigned)gstat, (unsigned)((gstat >> 2) & 1), STATE_NAMES[state]);
}

bool fault(const char *cause, unsigned long detail, bool parkable) {
  if (!faultCause) {
    faultCause = cause;
    faultParkable = parkable;
    Out.printf("FAULT,%lu,%s,0x%lX,%.4f,%lld,%s\n", ms(), cause, detail, mmOf(posPulses),
               (long long)posPulses, STATE_NAMES[state]);
  }
  return false;
}

/* Standing still only.  A suspicious value is read twice before it counts.
 * After homing a driver reset is a fault even with the motor off: MSCNT would
 * restart, and re-enabling would pull the rotor to a different microstep. */
bool checkDriver() {
  if (inFault) return true;
  const uint8_t version = (uint8_t)(driver.IOIN() >> 24);
  if (version != TMC2209_VERSION) {
    if (!uartLost) Out.printf("WARN,%lu,UART_LOST,version=0x%02X\n", ms(), (unsigned)version);
    uartLost = true;
    return true;
  }
  if (uartLost) Out.printf("WARN,%lu,UART_OK\n", ms());
  uartLost = false;
  uint8_t gstat = driver.GSTAT();
  if (gstat & 0x07) { delay(2); gstat = driver.GSTAT(); }
  if (gstat & 0x05) {
    if (!homed && !busy) {
      Out.printf("# DRIVER_RESET,%lu,GSTAT=0x%02X,not homed: reconfigured\n", ms(), (unsigned)gstat);
      const bool was = enabled;
      digitalWrite(EN_PIN, HIGH);
      driverReady = configureDriver("after_reset_idle");
      digitalWrite(EN_PIN, was ? LOW : HIGH);
      return true;
    }
    return fault("driver_reset", gstat, true);
  }
  uint32_t drv = driver.DRV_STATUS();
  if (drv & 0x3E) { delay(2); drv = driver.DRV_STATUS(); }
  if (drv & 0x02) return fault("ot", drv, false);
  if (drv & 0x3C) return fault("short", drv, false);
  if (gstat & 0x02) return fault("drv_err", gstat, false);
  const uint8_t otpw = (uint8_t)(drv & 1);
  if (otpw != lastOtpw) Out.printf("WARN,%lu,OTPW,%u\n", ms(), (unsigned)otpw);
  lastOtpw = otpw;
  const int16_t cs = (int16_t)((drv >> 16) & 0x1F);
  if (enabled && lastCs >= 0 && cs != lastCs)
    Out.printf("WARN,%lu,CS_ACTUAL,%d,%d,%u\n", ms(), lastCs, cs, (unsigned)expectedCs);
  if (enabled) lastCs = cs;
  if (homed) {
    const int64_t guard = pulsesOf(SWITCH_GUARD_MM);
    if (posPulses > guard && posPulses < travelPulses - guard) {
      const unsigned sw = (switchNeg() ? 1u : 0u) | (switchPos() ? 2u : 0u);
      if (sw) return fault("end_switch", sw, true);
    }
  }
  return true;
}

/* MSCNT must follow the step count: 16 counts per pulse at 1/16.  A mismatch
 * means lost pulses in the driver; it is logged, not fatal. */
void checkMscnt(uint16_t m) {
  const int64_t d = posPulses - mscntRefPos;
  if (mscntSigma == 0) {
    if (d % 64 == 0) return;
    const int32_t plus = (int32_t)((((int64_t)mscntRef + 16 * d) % 1024 + 1024) % 1024);
    const int32_t minus = (int32_t)((((int64_t)mscntRef - 16 * d) % 1024 + 1024) % 1024);
    mscntSigma = m == plus ? 1 : m == minus ? -1 : 0;
    if (!mscntSigma) Out.printf("WARN,%lu,MSCNT,%u,undetermined\n", ms(), (unsigned)m);
    return;
  }
  const uint16_t want = (uint16_t)((((int64_t)mscntRef + mscntSigma * 16 * d) % 1024 + 1024) % 1024);
  if (m != want) {
    Out.printf("WARN,%lu,MSCNT,%u,expected=%u,step_count=%lld\n", ms(), (unsigned)m,
               (unsigned)want, (long long)posPulses);
    mscntRef = m;
    mscntRefPos = posPulses;
  }
}

// ---- standstill services --------------------------------------------------------
bool service() {
  pollSerial();
  const uint32_t now = millis();
  if (now - lastCheckMs >= CHECK_PERIOD_MS) {
    lastCheckMs = now;
    if (driverReady && !checkDriver()) return false;
  }
  if (now - lastStatMs >= STAT_PERIOD_MS) {
    lastStatMs = (now - lastStatMs < 2 * STAT_PERIOD_MS) ? lastStatMs + STAT_PERIOD_MS : now;
    if (driverReady) printStat();
  }
  if (statusPending) { statusPending = false; if (driverReady) printStat(); }
  return !faultCause;
}

bool waitMs(uint32_t wait) {
  const uint32_t t0 = millis();
  while (millis() - t0 < wait) {
    if (!service()) return false;
    delay(2);
  }
  return true;
}

bool goTo(int64_t target, double v) {
  atDatum = false;
  moveTo(target, v);
  lastArriveMs = millis();
  if (posPulses != target) {
    const unsigned sw = (switchNeg() ? 1u : 0u) | (switchPos() ? 2u : 0u);
    return fault(sw ? "end_switch" : "move_incomplete", (unsigned long)target, true);
  }
  return checkDriver();
}

bool parkDatum() {
  if (atDatum) return true;
  if (!goTo(P_PRE, V_MOVE_MM_S) || !goTo(P_DATUM, V_MOVE_MM_S)) return false;
  atDatum = true;
  const uint16_t m = (uint16_t)driver.MSCNT();
  checkMscnt(m);
  Out.printf("EV,%lu,PARKED,%lld,%u\n", ms(), (long long)posPulses, (unsigned)m);
  Out.flush();
  return true;
}

// ---- homing -----------------------------------------------------------------------
bool homeEnd(bool positive, int64_t *trigger) {
  if (switchAhead(positive))
    moveTo(posPulses + (positive ? -pulsesOf(HOME_BACKOFF_MM) : pulsesOf(HOME_BACKOFF_MM)),
           HOME_SLOW_MM_S, HOME_CHUNK);
  moveTo(posPulses + (positive ? pulsesOf(HOME_MAX_TRAVEL_MM) : -pulsesOf(HOME_MAX_TRAVEL_MM)),
         HOME_SEEK_MM_S, HOME_CHUNK, true);
  if (abortRequested || !switchAhead(positive)) return false;
  int64_t touch[HOME_TOUCHES];
  for (uint8_t t = 0; t < HOME_TOUCHES; ++t) {
    moveTo(posPulses + (positive ? -pulsesOf(HOME_BACKOFF_MM) : pulsesOf(HOME_BACKOFF_MM)),
           HOME_SLOW_MM_S, HOME_CHUNK);
    moveTo(posPulses + (positive ? pulsesOf(3 * HOME_BACKOFF_MM) : -pulsesOf(3 * HOME_BACKOFF_MM)),
           HOME_SLOW_MM_S, HOME_CHUNK, true);
    if (abortRequested || !switchAhead(positive)) return false;
    touch[t] = posPulses;
  }
  int64_t lo = touch[0], hi = touch[0];
  for (uint8_t t = 1; t < HOME_TOUCHES; ++t) { lo = min(lo, touch[t]); hi = max(hi, touch[t]); }
  Out.printf("# HOME_END,%s,spread_mm=%.4f\n", positive ? "pos" : "neg", mmOf(hi - lo));
  if (mmOf(hi - lo) > HOME_TOL_MM) return false;
  *trigger = positive ? lo : hi;
  return true;
}

/* HOME + PARK.  T0 = the end of homing. */
bool doHome() {
  state = S_HOMING;
  homed = false;
  calDone = false;
  atDatum = false;
  mscntSigma = 0;
  Out.printf("HOMING %lu\n", ms());
  int64_t negT = 0, posT = 0;
  bool ok = homeEnd(false, &negT);
  if (ok) {
    moveTo(posPulses + pulsesOf(HOME_BACKOFF_MM), HOME_SLOW_MM_S, HOME_CHUNK);
    ok = homeEnd(true, &posT);
  }
  if (!ok) {
    Out.printf("# ERR,home_failed,aborted=%u\n", abortRequested ? 1u : 0u);
    return false;
  }
  travelPulses = posT - negT;
  posPulses -= negT;
  limNegPulses = pulsesOf(END_MARGIN_MM);
  limPosPulses = travelPulses - pulsesOf(END_MARGIN_MM);
  homed = true;
  T0 = millis();
  mscntRef = (uint16_t)driver.MSCNT();
  mscntRefPos = posPulses;
  Out.printf("HOMED %lu travel_mm=%.4f lim_mm=%.3f..%.3f step_count=%lld\n", ms(),
             mmOf(travelPulses), mmOf(limNegPulses), mmOf(limPosPulses), (long long)posPulses);
  Out.printf("EV,%lu,T0,%lld,%u,%.4f\n", (unsigned long)T0, (long long)posPulses,
             (unsigned)mscntRef, mmOf(travelPulses));
  if (utab.n && (utab.s[utab.n / 2 - 1].stepCmd + ISO_OVERRUN > limPosPulses ||
                 utab.s[0].stepCmd - ISO_OVERRUN < limNegPulses))
    Out.printf("WARN,%lu,ISO_OVERRUN_OUTSIDE_SOFT_LIMITS\n", ms());
  state = S_READY;
  lastCheckMs = lastStatMs = millis();
  return parkDatum();
}

// ---- run-in -------------------------------------------------------------------------
/* 10 <-> 110 mm at 3 mm/s for durMin minutes (the pass in progress is finished),
 * or until STOP/ABORT.  The flash log is written between passes. */
bool runIn(uint32_t durMin, const char *tag) {
  const uint32_t t0 = millis();
  uint32_t passes = 0;
  bool hi = posPulses < (P_RUNIN_LO + P_RUNIN_HI) / 2;
  stopRequested = false;
  Out.printf("EV,%lu,RUNIN_START,%s,%lu,%.1f\n", ms(), tag, (unsigned long)durMin, V_RUNIN_MM_S);
  // durMin 0 = until STOP (or CAL during WARMUP, which ends the run-in at the 10 mm end)
  while (!abortRequested) {
    if (stopRequested && !(calAfterWarmup && posPulses != P_RUNIN_LO)) break;
    if (durMin && millis() - t0 >= durMin * 60000UL) break;
    if (!service()) return false;
    if (!goTo(hi ? P_RUNIN_HI : P_RUNIN_LO, V_RUNIN_MM_S)) return false;
    hi = !hi;
    ++passes;
    Out.flush();
  }
  Out.printf("EV,%lu,RUNIN_END,%s,%lu,%.4f,%lu\n", ms(), tag, (unsigned long)passes,
             mmOf(posPulses), (unsigned long)((millis() - t0) / 1000));
  return true;
}

// ---- ISO and dense stops --------------------------------------------------------------
bool isoStop(char mode, bool up, uint16_t id, int64_t target) {
  if (!goTo(target, V_MOVE_MM_S)) return false;
  const uint32_t arrive = lastArriveMs;
  Out.flush();                                     // early in the 2.0 s settle
  const int32_t left = (int32_t)(arrive + SETTLE_MS + RECORD_MS - millis());
  if (left > 0 && !waitMs((uint32_t)left)) return false;
  const uint32_t leave = millis();
  const uint16_t m = (uint16_t)driver.MSCNT();
  Out.printf("STOP,%lu,0,%u,%c,%s,%u,%lld,%lld,%u,%lu,%lu\n", (unsigned long)leave,
             (unsigned)runId, mode, up ? "up" : "down", (unsigned)id, (long long)target,
             (long long)posPulses, (unsigned)m, (unsigned long)arrive, (unsigned long)leave);
  checkMscnt(m);
  return true;
}

/* One bidirectional ISO run through a table: lower overrun, P1..P24 up, upper
 * overrun, P24..P1 down, lower overrun.  Overruns from the nominal targets, so
 * U and C runs travel the same path apart from the stops. */
bool isoRun(const Table &t, char mode) {
  if (!t.valid) return fault("table_invalid", 0, true);
  ++runId;
  const uint8_t nUp = t.n / 2;
  const int64_t lo = t.s[0].stepNom - ISO_OVERRUN, hi = t.s[nUp - 1].stepNom + ISO_OVERRUN;
  Out.printf("EV,%lu,RUN_BEGIN,%u,%c,%s,0x%08lX\n", ms(), (unsigned)runId, mode, t.name,
             (unsigned long)t.crc);
  if (!goTo(lo, V_MOVE_MM_S)) return false;
  uint16_t stops = 0;
  for (uint8_t i = 0; i < t.n; ++i) {
    if (abortRequested) {
      Out.printf("EV,%lu,RUN_END,%u,%u,aborted\n", ms(), (unsigned)runId, (unsigned)stops);
      return true;
    }
    if (i == nUp && !goTo(hi, V_MOVE_MM_S)) return false;
    if (!isoStop(mode, t.s[i].dir > 0, t.s[i].target, t.s[i].stepCmd)) return false;
    ++stops;
  }
  if (!goTo(lo, V_MOVE_MM_S)) return false;
  Out.printf("EV,%lu,RUN_END,%u,%u\n", ms(), (unsigned)runId, (unsigned)stops);
  return true;
}

/* E1 window: 101 targets 192 microsteps apart (three motor cycles), centred on
 * center_mm and starting on the 64-microstep grid; up pass from 3 mm below,
 * down pass from 3 mm above. */
bool denseWindow(double centerMm) {
  int64_t first = pulsesOf(centerMm) - (DENSE_N / 2) * DENSE_SPACING;
  first -= ((first % 64) + 64) % 64;
  const int64_t last = first + (DENSE_N - 1) * DENSE_SPACING;
  ++runId;
  Out.printf("EV,%lu,DENSE_BEGIN,%u,%.3f,%lld,%lld\n", ms(), (unsigned)runId, centerMm,
             (long long)first, (long long)last);
  if (!goTo(first - ISO_OVERRUN, V_MOVE_MM_S)) return false;
  for (uint8_t i = 0; i < DENSE_N; ++i) {
    if (abortRequested) break;
    if (!isoStop('D', true, i + 1, first + i * DENSE_SPACING)) return false;
  }
  if (!abortRequested && !goTo(last + ISO_OVERRUN, V_MOVE_MM_S)) return false;
  for (int i = DENSE_N - 1; i >= 0 && !abortRequested; --i)
    if (!isoStop('D', false, (uint16_t)(i + 1), first + i * DENSE_SPACING)) return false;
  Out.printf("EV,%lu,DENSE_END,%u,aborted=%u\n", ms(), (unsigned)runId, abortRequested ? 1u : 0u);
  return true;
}

// ---- blocks ---------------------------------------------------------------------------
bool blockStop(uint32_t block, char type, const char *seq, uint8_t stopNo, int64_t target) {
  if (!goTo(target, V_MOVE_MM_S)) return false;
  const uint32_t arrive = lastArriveMs;
  const char dir = lastDirPositive ? 'U' : 'D';
  const uint16_t mscnt = (uint16_t)driver.MSCNT();
  Out.flush();
  const int32_t left = (int32_t)(arrive + BLOCK_DWELL_MS - millis());
  if (left > 0 && !waitMs((uint32_t)left)) return false;
  const uint32_t leave = millis();
  Out.printf("BSTOP,%lu,%lu,%c,%s,%u,%.4f,%c,%lld,%u,%lu,%lu\n", (unsigned long)leave,
             (unsigned long)block, type, seq, (unsigned)stopNo, mmOf(target), dir,
             (long long)posPulses, (unsigned)mscnt, (unsigned long)arrive, (unsigned long)leave);
  checkMscnt(mscnt);
  return true;
}

bool doBlock(char type, const char *seq) {
  const uint32_t block = blocksDone;
  const uint32_t begin = millis();
  Out.printf("EV,%lu,BLOCK_BEGIN,%lu,%c,%s\n", (unsigned long)begin, (unsigned long)block, type, seq);
  const Step *steps = type == 'A' ? BLOCK_A : BLOCK_B;
  uint8_t stopNo = 0;
  for (uint8_t i = 0; i < N_BLOCK_STEPS; ++i) {
    const bool ok = steps[i].stop ? blockStop(block, type, seq, ++stopNo, steps[i].target)
                                  : goTo(steps[i].target, V_MOVE_MM_S);
    if (!ok) return false;
  }
  atDatum = true;
  Out.printf("EV,%lu,BLOCK_END,%lu,%c,%s,%lu\n", ms(), (unsigned long)block, type, seq,
             (unsigned long)(millis() - begin));
  ++blocksDone;
  return true;
}

// ---- sequences ------------------------------------------------------------------------
void faultShutdown() {
  inFault = true;
  bool park = faultParkable && enabled && homed;
  if (!strcmp(faultCause, "driver_reset")) {
    driverReady = configureDriver("after_reset_fault");
    park = park && driverReady;
  }
  if (park) parkDatum();
  setEnabled(false, "fault");
  homed = false;
  calDone = false;
  state = S_FAULT;
  Out.printf("EV,%lu,SEQ_END,fault:%s\n", ms(), faultCause);
  Out.println("# FAULT latched: the homing is invalid; motion is refused until the board is reset");
  Out.flush();
  inFault = false;
}

/* Runs body, then parks at the datum.  Returns true when it ended normally
 * (state = s); after ABORT the state is backState (motor off if that is
 * WAIT_TABLE).  A failed or aborted homing leaves the board IDLE; any other
 * failure is a latched FAULT. */
template <typename F>
bool sequence(State s, const char *name, State backState, F body) {
  if (state == S_FAULT) { Out.printf("# REFUSED,%s,fault latched (reset the board)\n", name); return false; }
  if (!driverReady) { Out.printf("# REFUSED,%s,driver not ready (is VM on?)\n", name); return false; }
  busy = true;
  abortRequested = stopRequested = false;
  faultCause = nullptr;
  state = s;
  Out.printf("EV,%lu,SEQ_BEGIN,%s,%lld,%u\n", ms(), name, (long long)posPulses, (unsigned)driver.MSCNT());
  const bool ok = body();
  bool normal = false;
  if (faultCause) {
    faultShutdown();
  } else if (!homed) {
    setEnabled(false, "not_homed");
    state = S_IDLE;
    Out.printf("EV,%lu,SEQ_END,%s,not_homed\n", ms(), name);
  } else if (!ok) {
    fault("sequence", 0, true);
    faultShutdown();
  } else if (!(calAfterWarmup && !abortRequested) && !parkDatum()) {   // CAL follows: no park
    faultShutdown();
  } else {
    normal = !abortRequested;
    if (!normal) {
      state = backState;
      if (backState == S_WAIT_TABLE) setEnabled(false, "abort");
    }
    Out.printf("EV,%lu,SEQ_END,%s,%s,%lld,%u\n", ms(), name, normal ? "done" : "abort",
               (long long)posPulses, (unsigned)driver.MSCNT());
  }
  abortRequested = stopRequested = false;
  busy = false;
  Out.flush();
  return normal;
}

void enterWaitTable(const char *why, bool motorOff = true) {
  state = S_WAIT_TABLE;
  if (motorOff) setEnabled(false, why);
  Out.printf("EV,%lu,WAIT_TABLE,%lld,%u,active=%s\n", ms(), (long long)posPulses,
             (unsigned)driver.MSCNT(), ctab.valid ? ctab.name : "NONE");
  Out.flush();
}

static uint32_t seqRuninMin = 0;

void cmdCal(uint32_t runinMin) {
  if (state != S_IDLE && state != S_READY) { Out.printf("# REFUSED,CAL,state %s\n", STATE_NAMES[state]); return; }
  seqRuninMin = runinMin;
  Out.printf("# CAL,runin_min=%lu\n", (unsigned long)runinMin);
  const bool done = sequence(S_CAL, "CAL", S_READY, [] {
    setEnabled(true, "cal");
    if (!homed) {
      if (!doHome()) return false;
      state = S_CAL;
    } else {
      Out.printf("# CAL,homing reused,T0=%lu\n", (unsigned long)T0);
    }
    if (chainedCal) Out.printf("# CAL,directly after the warm-up at %.3f mm\n", mmOf(posPulses));
    else if (!parkDatum()) return false;
    if (seqRuninMin && !runIn(seqRuninMin, "CAL")) return false;
    for (uint8_t r = 0; r < 2 && !abortRequested; ++r)
      if (!isoRun(utab, 'U')) return false;
    const char types[] = {'A', 'B'};
    for (uint8_t b = 0; b < 2 && !abortRequested; ++b)
      if (!doBlock(types[b], "CAL")) return false;
    return true;
  });
  if (done) {
    calDone = true;
    Out.printf("EV,%lu,CAL_DONE,%lld,%u\n", ms(), (long long)posPulses, (unsigned)driver.MSCNT());
    enterWaitTable("cal_done", false);           // motor stays on until the next command
  }
}

void cmdHome(bool force) {
  if (state == S_FAULT) { Out.println("# REFUSED,HOME,fault latched (reset the board)"); return; }
  if (calDone && !force) { Out.println("# REFUSED,HOME,cycle 0 is done on this homing; HOME FORCE re-homes and voids it"); return; }
  if (force && calDone) Out.printf("# HOME_FORCED,%lu,calibration voided\n", ms());
  if (sequence(S_HOMING, "HOME", S_IDLE, [] { setEnabled(true, "home"); return doHome(); })) state = S_READY;
}

void cmdCheck(uint32_t runinMin) {
  if (state != S_WAIT_TABLE) { Out.printf("# REFUSED,CHECK,state %s (needs WAIT_TABLE)\n", STATE_NAMES[state]); return; }
  if (!ctab.valid) { Out.println("# REFUSED,CHECK,no active table (TABLE ACTIVATE <name>)"); return; }
  Out.printf("# CHECK,table=%s,crc32=0x%08lX,model_sha256=%s,runin_min=%lu\n", ctab.name, (unsigned long)ctab.crc,
             ctab.modelSha, (unsigned long)runinMin);
  seqRuninMin = runinMin;
  const bool done = sequence(S_CHECK, "CHECK", S_WAIT_TABLE, [] {
    setEnabled(true, "check");
    if (seqRuninMin && !runIn(seqRuninMin, "CHECK")) return false;
    if (!abortRequested && !isoRun(ctab, 'C')) return false;
    if (!abortRequested && !isoRun(utab, 'U')) return false;
    if (!abortRequested && !doBlock('A', "CHECK")) return false;
    return true;
  });
  if (done) enterWaitTable("check_done");
}

void cmdDense(double c) {
  if (state != S_WAIT_TABLE && state != S_READY) { Out.printf("# REFUSED,DENSE,state %s\n", STATE_NAMES[state]); return; }
  int64_t first = pulsesOf(c) - (DENSE_N / 2) * DENSE_SPACING;
  first -= ((first % 64) + 64) % 64;
  if (first - ISO_OVERRUN < limNegPulses ||
      first + (DENSE_N - 1) * DENSE_SPACING + ISO_OVERRUN > limPosPulses) {
    Out.printf("# REFUSED,DENSE,%.3f mm: window with overruns outside the soft limits\n", c);
    return;
  }
  const State back = state;
  static double centre;
  centre = c;
  if (sequence(S_DENSE, "DENSE", back, [] { setEnabled(true, "dense"); return denseWindow(centre); })) {
    if (back == S_WAIT_TABLE) enterWaitTable("dense_done");
    else state = S_READY;
  }
}

State warmupBack = S_READY;

void cmdWarmup(uint32_t minutes) {
  if (state != S_READY && state != S_WAIT_TABLE) { Out.printf("# REFUSED,WARMUP,state %s (HOME first)\n", STATE_NAMES[state]); return; }
  const State back = state;
  static uint32_t m;
  m = minutes;
  warmupBack = back;
  calAfterWarmup = false;
  const bool done = sequence(S_WARMUP, "WARMUP", back, [] { setEnabled(true, "warmup"); return runIn(m, "WARMUP"); });
  const bool chain = done && calAfterWarmup && back == S_READY;
  calAfterWarmup = false;
  if (!done) return;
  if (back == S_WAIT_TABLE) { enterWaitTable("warmup_done"); return; }
  state = S_READY;
  if (chain) {                                   // CAL 0 straight from the end of the warm-up
    chainedCal = true;
    cmdCal(0);
    chainedCal = false;
  }
}

void cmdCentre() {
  if (state != S_READY && state != S_WAIT_TABLE) { Out.printf("# REFUSED,CENTRE,state %s (HOME first)\n", STATE_NAMES[state]); return; }
  const State back = state;
  if (sequence(back, "CENTRE", back, [] { setEnabled(true, "centre"); atDatum = false; return true; }) &&
      back == S_WAIT_TABLE)
    setEnabled(false, "centre_done");
}

// ---- tables ----------------------------------------------------------------------------
void tableReset(Table &t, const char *name) {
  memset(&t, 0, sizeof(t));
  strncpy(t.name, name, sizeof(t.name) - 1);
  strcpy(t.modelSha, "none");
  strcpy(t.kappa, "none");
  strcpy(t.beta0, "none");
}

static void copyField(char *dst, size_t n, const char *v) {
  size_t i = 0;
  for (; v[i] && v[i] != '\r' && v[i] != '\n' && i < n - 1; ++i) dst[i] = v[i];
  dst[i] = 0;
}

/* One line of a table file; false + err on a malformed line. */
bool tableLine(Table &t, const char *l, const char **err) {
  ++t.lines;
  if (l[0] == '#') {
    const char *eq = strchr(l, '=');
    if (!eq) return true;
    const size_t k = eq - l - 1;
    if (k == 12 && !strncmp(l + 1, "model_sha256", 12)) copyField(t.modelSha, sizeof(t.modelSha), eq + 1);
    else if (k == 5 && !strncmp(l + 1, "kappa", 5)) copyField(t.kappa, sizeof(t.kappa), eq + 1);
    else if (k == 5 && !strncmp(l + 1, "beta0", 5)) copyField(t.beta0, sizeof(t.beta0), eq + 1);
    else if (k == 4 && !strncmp(l + 1, "kind", 4)) copyField(t.kind, sizeof(t.kind), eq + 1);
    return true;
  }
  if (!strncmp(l, "idx,", 4) || !l[0]) return true;
  if (t.n >= TABLE_MAX_STOPS) { *err = "too_many_stops"; return false; }
  long idx, target, dir, sn, sc;
  double xn, corr, rnd;
  if (sscanf(l, "%ld,%ld,%ld,%lf,%ld,%ld,%lf,%lf", &idx, &target, &dir, &xn, &sn, &sc, &corr, &rnd) != 8) {
    *err = "malformed_line";
    return false;
  }
  if (idx != t.n + 1) { *err = "idx_sequence"; return false; }
  TStop &s = t.s[t.n++];
  s.target = (uint8_t)target;
  s.dir = (int8_t)dir;
  s.stepNom = (int32_t)sn;
  s.stepCmd = (int32_t)sc;
  s.corrUm = (float)corr;
  s.roundUm = (float)rnd;
  if (fabs(xn * PULSES_PER_MM - sn) > 0.01) { *err = "x_nominal_vs_step_nominal"; return false; }
  return true;
}

/* The host checks of section 3, repeated.  U and C tables must hold the 24 E0
 * targets in the order of the built-in nominal table. */
bool tableValidate(Table &t, const char **err) {
  if (t.n != 2 * CFG_E0_COUNT) { *err = "stop_count"; return false; }
  const int64_t lo = homed ? limNegPulses : pulsesOf(2.0);
  const int64_t hi = homed ? limPosPulses : pulsesOf(120.695);
  for (uint8_t i = 0; i < t.n; ++i) {
    const TStop &s = t.s[i];
    const bool up = i < CFG_E0_COUNT;
    const uint8_t want = up ? i + 1 : (uint8_t)(2 * CFG_E0_COUNT - i);
    if (s.target != want || s.dir != (up ? 1 : -1) || s.stepNom != CFG_E0_U[want - 1]) { *err = "not_the_E0_targets"; return false; }
    if (fabs(s.corrUm) > TABLE_MAX_CORR_UM) { *err = "correction_above_10um"; return false; }
    if (fabs(s.roundUm) > STEP_UM / 2 + 1e-3) { *err = "rounding_above_0.3125um"; return false; }
    if (fabs((s.stepCmd - s.stepNom) * STEP_UM - s.corrUm - s.roundUm) > 0.002) { *err = "step_vs_corr_inconsistent"; return false; }
    if (s.stepCmd < lo || s.stepCmd > hi) { *err = "outside_soft_limits"; return false; }
    if (i > 0 && i != CFG_E0_COUNT) {
      const int32_t prev = t.s[i - 1].stepCmd;
      if (up ? s.stepCmd <= prev : s.stepCmd >= prev) { *err = "pass_not_monotonic"; return false; }
    }
  }
  if (CFG_E0_U[0] - ISO_OVERRUN < lo || CFG_E0_U[CFG_E0_COUNT - 1] + ISO_OVERRUN > hi) { *err = "overrun_outside_soft_limits"; return false; }
  t.valid = true;
  return true;
}

bool tableParseText(Table &t, const char *name, const char *text, size_t len, const char **err) {
  tableReset(t, name);
  t.crc = crc32Update(0, (const uint8_t *)text, len);
  char l[200];
  size_t k = 0;
  for (size_t i = 0; i < len; ++i) {
    if (text[i] == '\n') {
      l[k] = 0;
      if (!tableLine(t, l, err)) return false;
      k = 0;
    } else if (k < sizeof(l) - 1 && text[i] != '\r') {
      l[k++] = text[i];
    }
  }
  return tableValidate(t, err);
}

bool tableLoad(Table &t, const char *name, const char **err) {
  char path[48];
  snprintf(path, sizeof(path), "/tables/%s.csv", name);
  File f = LittleFS.open(path, "r");
  if (!f) { *err = "no_such_table"; return false; }
  String text;
  while (f.available()) text += (char)f.read();
  f.close();
  return tableParseText(t, name, text.c_str(), text.length(), err);
}

bool validName(const char *n) {
  const size_t len = strlen(n);
  if (len == 0 || len > 24) return false;
  for (size_t i = 0; i < len; ++i)
    if (!isalnum((unsigned char)n[i]) && n[i] != '_' && n[i] != '-') return false;
  return true;
}

void printPositionProof(const char *when) {
  Out.printf("# POSITION,%s,step_count=%lld,MSCNT=%u,enabled=%u\n", when, (long long)posPulses,
             (unsigned)driver.MSCNT(), enabled ? 1u : 0u);
}

void uploadBegin(const char *args) {
  char name[32] = "";
  unsigned n = 0;
  char crcText[16] = "";
  if (sscanf(args, "%31s %u %15s", name, &n, crcText) != 3 || !validName(name) || n == 0 || n > 400) {
    Out.println("TABLE_ERR bad_begin (TABLE BEGIN <name> <n_lines> <crc32>)");
    return;
  }
  if (busy || enabled) { Out.println("TABLE_ERR motor_on (upload only with the motor off, e.g. in WAIT_TABLE)"); return; }
  printPositionProof("before_upload");
  strcpy(upName, name);
  upExpected = (uint16_t)n;
  upCrcExpected = strtoul(crcText, nullptr, 0);
  upCount = 0;
  upCrc = 0;
  upText = "";
  upText.reserve(n * 64);
  uploading = true;
  upLastMs = millis();
  Out.printf("# TABLE_BEGIN,%s,lines=%u,crc32=0x%08lX\n", upName, (unsigned)upExpected, (unsigned long)upCrcExpected);
}

void uploadLine(const char *l) {
  upLastMs = millis();
  if (upCount < upExpected) {
    const size_t n = strlen(l);
    upCrc = crc32Update(upCrc, (const uint8_t *)l, n);
    upCrc = crc32Update(upCrc, (const uint8_t *)"\n", 1);
    upText += l;
    upText += '\n';
    ++upCount;
    Serial.printf("# TL,%u\n", (unsigned)upCount);       // ack, paces the host
    return;
  }
  uploading = false;
  if (strcasecmp(l, "TABLE END")) { Out.printf("TABLE_ERR expected_TABLE_END_after_%u_lines\n", (unsigned)upExpected); return; }
  if (upCrc != upCrcExpected) { Out.printf("TABLE_ERR crc32 got=0x%08lX want=0x%08lX\n", (unsigned long)upCrc, (unsigned long)upCrcExpected); return; }
  const char *err = "?";
  if (!tableParseText(scratch, upName, upText.c_str(), upText.length(), &err)) {
    Out.printf("TABLE_ERR %s\n", err);
    return;
  }
  if (!LittleFS.exists("/tables")) LittleFS.mkdir("/tables");
  char tmp[48], dst[48];
  snprintf(tmp, sizeof(tmp), "/tables/%s.tmp", upName);
  snprintf(dst, sizeof(dst), "/tables/%s.csv", upName);
  File f = LittleFS.open(tmp, "w");
  const size_t w = f ? f.write((const uint8_t *)upText.c_str(), upText.length()) : 0;
  if (f) f.close();
  if (w != upText.length()) { Out.println("TABLE_ERR flash_write"); return; }
  if (LittleFS.exists(dst)) LittleFS.remove(dst);
  if (!LittleFS.rename(tmp, dst)) { Out.println("TABLE_ERR flash_rename"); return; }
  Table check;
  if (!tableLoad(check, upName, &err) || check.crc != upCrcExpected) { Out.println("TABLE_ERR readback"); return; }
  upText = "";
  float maxCorr = 0;
  for (uint8_t i = 0; i < scratch.n; ++i) maxCorr = max(maxCorr, (float)fabs(scratch.s[i].corrUm));
  Out.printf("TABLE_OK %s 0x%08lX %s\n", upName, (unsigned long)scratch.crc, scratch.modelSha);
  Out.printf("# TABLE,%s,kind=%s,stops=%u,max_abs_corr_um=%.3f,kappa=%s,beta0=%s\n", upName,
             scratch.kind, (unsigned)scratch.n, maxCorr, scratch.kappa, scratch.beta0);
  printPositionProof("after_upload");
  Out.flush();
}

void tableInfo(const Table &t, const char *role) {
  if (!t.valid) { Out.printf("# TABLE_INFO,%s,NONE\n", role); return; }
  Out.printf("# TABLE_INFO,%s,%s,crc32=0x%08lX,model_sha256=%s,kappa=%s,beta0=%s,stops=%u,kind=%s\n",
             role, t.name, (unsigned long)t.crc, t.modelSha, t.kappa, t.beta0, (unsigned)t.n, t.kind);
}

void tableActivate(const char *name) {
  if (busy) { Out.println("TABLE_ERR busy"); return; }
  const char *err = "?";
  if (!validName(name) || !tableLoad(ctab, name, &err)) {
    ctab.valid = false;
    Out.printf("TABLE_ERR activate %s %s\n", name, err);
    return;
  }
  Preferences p;
  if (p.begin("calv2", false)) { p.putString("active", name); p.end(); }
  Out.printf("# TABLE_ACTIVE,%s,crc32=0x%08lX,model_sha256=%s\n", ctab.name, (unsigned long)ctab.crc, ctab.modelSha);
  Out.flush();
}

void tableList() {
  File dir = LittleFS.open("/tables", "r");
  if (dir) {
    for (File f = dir.openNextFile(); f; f = dir.openNextFile())
      Out.printf("# TABLE_FILE,%s,%lu\n", f.name(), (unsigned long)f.size());
  }
  tableInfo(ctab, "active");
}

// ---- log access -------------------------------------------------------------------------
void listLogs() {
  for (uint16_t i = 0; i < Out.count(); ++i) {
    File f = LittleFS.open(Out.nameOf(i), "r");
    if (!f) continue;
    Serial.printf("LOG,%u,%s,%lu\n", (unsigned)i, Out.nameOf(i), (unsigned long)f.size());
    f.close();
  }
  Serial.printf("# LOGS_DONE,count=%u,current=%s,free_bytes=%lu,lost=%lu,write_errors=%lu\n",
                (unsigned)Out.count(), Out.currentName(), (unsigned long)Out.freeBytes(),
                (unsigned long)Out.lost(), (unsigned long)Out.errors());
}

/* Standstill only.  The byte sum lets the reader check the transfer. */
void dumpLog(int i) {
  Out.flush();
  if (i < 0) i = (int)Out.count() - 1;
  if (i < 0 || i >= (int)Out.count()) { Serial.printf("# ERR,no_log\n"); return; }
  File f = LittleFS.open(Out.nameOf((uint16_t)i), "r");
  if (!f) { Serial.printf("# ERR,no_log\n"); return; }
  Serial.setTxTimeoutMs(1000);
  Serial.printf("# DUMP_BEGIN,%s,bytes=%lu\n", Out.nameOf((uint16_t)i), (unsigned long)f.size());
  uint32_t sum = 0, bytes = 0;
  uint8_t b[129];
  size_t n;
  while ((n = f.read(b, sizeof(b) - 1)) > 0) {
    for (size_t k = 0; k < n; ++k) sum += b[k];
    bytes += n;
    b[n] = 0;
    Serial.printf("%s", (const char *)b);
  }
  f.close();
  Serial.printf("# DUMP_END,bytes=%lu,sum=%lu\n", (unsigned long)bytes, (unsigned long)sum);
  Serial.setTxTimeoutMs(0);
}

// ---- commands ----------------------------------------------------------------------------
void printPlan() {
  Out.printf("# PLAN,before: HOME, CENTRE, WARMUP (10<->110 mm @%.1f mm/s, until CAL or STOP)\n", V_RUNIN_MM_S);
  Out.printf("# PLAN,CAL [runin_min=0]: HOME(if needed) PARK [RUNIN], ISO U x2 (%u stops each, %lu+%lu ms), "
             "block A, block B (8 s), PARK, CAL_DONE, WAIT_TABLE motor on\n",
             (unsigned)utab.n, (unsigned long)SETTLE_MS, (unsigned long)RECORD_MS);
  Out.printf("# PLAN,then: WARMUP 40 during the fit, STOP, upload (motor off), TABLE ACTIVATE, CHECK 0\n");
  Out.printf("# PLAN,CHECK [runin_min=0]: [RUNIN], ISO C (active %s), ISO U, block A, PARK, motor off, WAIT_TABLE\n",
             ctab.valid ? ctab.name : "NONE");
  Out.printf("# PLAN,state=%s,homed=%u,cal_done=%u,step_count=%lld,utable_crc32=0x%08lX\n",
             STATE_NAMES[state], homed, calDone, (long long)posPulses, (unsigned long)utab.crc);
}

void onCommand(char *s) {
  char cmd[24] = "", rest[160] = "";
  sscanf(s, "%23s %159[^\n]", cmd, rest);
  for (char *p = cmd; *p; ++p) *p = (char)toupper((unsigned char)*p);
  if (busy) {
    if (!strcmp(cmd, "ABORT")) {
      if (!abortRequested) Out.printf("# CMD,%lu,ABORT,accepted (finish the stop or pass, park)\n", ms());
      abortRequested = true;
    } else if (!strcmp(cmd, "CAL") && state == S_WARMUP && warmupBack == S_READY && !calDone &&
               (!rest[0] || !strcmp(rest, "0"))) {
      if (!calAfterWarmup)
        Out.printf("# CMD,%lu,CAL,the warm-up ends at the 10 mm end of a pass; CAL 0 follows directly\n", ms());
      calAfterWarmup = stopRequested = true;
    } else if (!strcmp(cmd, "STOP") && state == S_WARMUP) {
      stopRequested = true;
      Out.printf("# CMD,%lu,STOP,the warm-up ends after this pass\n", ms());
    } else if (!strcmp(cmd, "STATUS")) statusPending = true;
    else if (!strcmp(cmd, "PLAN")) printPlan();
    else Out.printf("# IGNORED,%s (%s running: ABORT STATUS PLAN%s)\n", cmd, STATE_NAMES[state],
                    state == S_WARMUP ? " STOP CAL" : "");
    return;
  }
  if (!strcmp(cmd, "CAL") || !strcmp(cmd, "CHECK")) {
    char *end = rest;
    const long m = rest[0] ? strtol(rest, &end, 10) : (long)RUNIN_DEFAULT_MIN;
    if (*end || m < 0 || m > (long)RUNIN_MAX_MIN) Out.printf("# REFUSED,%s,runin_min '%s' (0..%lu)\n", cmd, rest, (unsigned long)RUNIN_MAX_MIN);
    else if (cmd[1] == 'A') cmdCal((uint32_t)m);
    else cmdCheck((uint32_t)m);
  }
  else if (!strcmp(cmd, "HOME")) {
    cmdHome(!strcasecmp(rest, "FORCE"));
  } else if (!strcmp(cmd, "CENTRE") || !strcmp(cmd, "CENTER") || !strcmp(cmd, "PARK")) cmdCentre();
  else if (!strcmp(cmd, "WARMUP")) cmdWarmup(rest[0] ? (uint32_t)atoi(rest) : WARMUP_DEFAULT_MIN);
  else if (!strcmp(cmd, "DENSE")) {
    if (!rest[0]) Out.println("# REFUSED,DENSE,needs <center_mm>");
    else cmdDense(atof(rest));
  } else if (!strcmp(cmd, "START_LONGTERM")) {
    Out.printf("# REFUSED,START_LONGTERM,the long-term program is not in this build (state %s, active %s)\n",
               STATE_NAMES[state], ctab.valid ? ctab.name : "NONE");
  } else if (!strcmp(cmd, "TABLE")) {
    char sub[16] = "", arg[140] = "";
    sscanf(rest, "%15s %139[^\n]", sub, arg);
    for (char *p = sub; *p; ++p) *p = (char)toupper((unsigned char)*p);
    if (!strcmp(sub, "BEGIN")) uploadBegin(arg);
    else if (!strcmp(sub, "ACTIVATE")) tableActivate(arg);
    else if (!strcmp(sub, "INFO")) { tableInfo(ctab, "active"); tableInfo(utab, "nominal"); }
    else if (!strcmp(sub, "LIST")) tableList();
    else Out.println("TABLE_ERR unknown (BEGIN ACTIVATE INFO LIST)");
  } else if (!strcmp(cmd, "MOTOR")) {
    const bool on = !strcasecmp(rest, "ON");
    if (homed && !atDatum) Out.println("# REFUSED,MOTOR,only while parked at the datum");
    else setEnabled(on, "command");
  } else if (!strcmp(cmd, "STATUS")) {
    Out.printf("# STATUS,state=%s,homed=%u,cal_done=%u,x_mm=%.4f,step_count=%lld,enabled=%u,active=%s,log=%s\n",
               STATE_NAMES[state], homed, calDone, mmOf(posPulses), (long long)posPulses, enabled,
               ctab.valid ? ctab.name : "NONE", Out.currentName());
    if (driverReady) printStat();
  } else if (!strcmp(cmd, "PLAN")) printPlan();
  else if (!strcmp(cmd, "LOGS")) listLogs();
  else if (!strcmp(cmd, "LOGDUMP")) dumpLog(rest[0] ? atoi(rest) : -1);
  else if (!strcmp(cmd, "ABORT") || !strcmp(cmd, "STOP")) Out.printf("# IGNORED,%s,nothing running\n", cmd);
  else if (cmd[0]) Out.printf("# UNKNOWN,%s (CAL HOME CENTRE WARMUP CHECK DENSE TABLE MOTOR STATUS PLAN LOGS LOGDUMP START_LONGTERM)\n", cmd);
}

void pollSerial() {
  while (Serial.available()) {
    const int c = Serial.read();
    if (c == 3 && !uploading) {
      lineLen = 0;
      char a[] = "ABORT";
      onCommand(a);
    } else if (c == '\r' || c == '\n') {
      // A sequence runs inside onCommand and reads the port again: take the
      // line out of the buffer first, so the next command starts empty.
      char cmd[sizeof(line)];
      memcpy(cmd, line, lineLen);
      cmd[lineLen] = '\0';
      const size_t n = lineLen;
      lineLen = 0;
      if (uploading) { if (n || upCount < upExpected) uploadLine(cmd); }
      else if (n) onCommand(cmd);
    } else if (c >= 0 && lineLen < sizeof(line) - 1) {
      line[lineLen++] = (char)c;
    }
  }
}

// ---- boot -------------------------------------------------------------------------------
void setup() {
  pinMode(EN_PIN, OUTPUT); digitalWrite(EN_PIN, HIGH);
  pinMode(STEP_PIN, OUTPUT); digitalWrite(STEP_PIN, LOW);
  pinMode(DIR_PIN, OUTPUT); digitalWrite(DIR_PIN, HIGH);
  pinMode(SW_NEG_PIN, INPUT_PULLUP);
  pinMode(SW_POS_PIN, INPUT_PULLUP);
  Serial.setRxBufferSize(1024);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);            // never block when no host is reading
  const uint32_t start = millis();
  while (!Serial && millis() - start < 2000) delay(10);
  delay(200);
  Out.begin();
  TmcSerial.begin(DRIVER_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  delay(100);
  Out.printf("BOOT %lu fw=longterm_v1 mode=CAL reset_reason=%d log=%s free_bytes=%lu\n", ms(),
             (int)esp_reset_reason(), Out.currentName(), (unsigned long)Out.freeBytes());
  rmtReady = rmtBegin();
  if (!rmtReady) Out.println("# ERR,rmt_init_failed");
  driverReady = configureDriver("boot");
  if (!driverReady) Out.println("# ERR,driver_config_failed (is VM on?)");
  const char *err = "?";
  if (!tableParseText(utab, "utable", CFG_UTABLE, strlen(CFG_UTABLE), &err) || utab.crc != CFG_UTABLE_CRC32)
    Out.printf("# ERR,utable,%s,crc32=0x%08lX\n", err, (unsigned long)utab.crc);
  tableInfo(utab, "nominal");
  Preferences p;
  char active[32] = "";
  if (p.begin("calv2", true)) { p.getString("active", active, sizeof(active)); p.end(); }
  if (active[0] && !tableLoad(ctab, active, &err)) Out.printf("# WARN,active table %s: %s\n", active, err);
  tableInfo(ctab, "active");
  Out.println("# No motion on boot. Calibration: HOME, CENTRE, WARMUP (runs until you send CAL),");
  Out.println("# CAL -> CAL 0 directly: ISO U run 1, ISO U run 2, block A, block B, PARK, CAL_DONE.");
  Out.println("# Other: DENSE <mm> TABLE ... MOTOR ON|OFF STATUS PLAN LOGS LOGDUMP [n] ABORT");
  lastStatMs = lastCheckMs = lastFlushMs = millis();
  Out.flush();
}

void loop() {
  pollSerial();
  if (uploading && millis() - upLastMs > UPLOAD_IDLE_MS) {
    uploading = false;
    upText = "";
    Out.printf("TABLE_ERR timeout after %u of %u lines\n", (unsigned)upCount, (unsigned)upExpected);
  }
  if (!uploading) {
    if (!service() && faultCause && state != S_FAULT) faultShutdown();
    if (millis() - lastFlushMs > 5000) { lastFlushMs = millis(); Out.flush(); }
  }
  delay(5);
}
