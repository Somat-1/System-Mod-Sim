/*
 * MS1 - motor layer in the stage.  ESP32-S3 + TMC2209, 2 mm lead stage,
 * flexure NOT installed.  Staircases at 1/16, 1/64, 1/256 at three
 * electrical phases, stroke ladder, creep after single steps, current swap.
 *
 * The host-generated ms1_config.h holds every command in execution order;
 * this sketch only times them.  Motion engine and homing are F0b_pt2's
 * (RMT step generation, one internal unit of 1/256 counts, windows timed
 * from the last step edge, RAM log dumped after the run), with these
 * additions for MS1:
 *
 *   1  REGISTERS WRITTEN WHOLE AND READ BACK.  GCONF, CHOPCONF, IHOLD_IRUN,
 *      TPOWERDOWN, TPWMTHRS, TCOOLTHRS, COOLCONF are written with fixed
 *      values at boot and again at the start of every run.  Readable ones are
 *      compared with what was written; write-only ones must each raise IFCNT
 *      by exactly one, and DRV_STATUS.CS_ACTUAL must equal CS 11.  The motor
 *      is energized only after a passing check, and a run refuses to start
 *      without one.
 *
 *   2  PHASE-LOCKED FRAME.  After centring, the frame is shifted once (at
 *      most 512 counts) so that MSCNT = CFG_MSCNT_P2 (8) at P2.  The table
 *      places every MRES switch where MSCNT already sits on the new grid,
 *      so a switch must leave MSCNT unchanged: before = after = the value
 *      predicted from the commanded position, on the target grid.  Anything
 *      else aborts.  MSCNT is also compared with the prediction at the end
 *      of every segment, so a lost pulse aborts the run where it happened.
 *
 *   3  SINGLE STEP segment (one pulse, rest until end_offset_ms after it),
 *      CURRENT segment (IHOLD = IRUN = CS, read back as IFCNT + 1 and
 *      CS_ACTUAL, never above CFG_CS_MAX), WAIT (from the segment start) and
 *      HOLD (operator presses n to start part 2; the watchdog is paused).
 *
 *   4  Watchdog = plan + 10 % of active time.  Session header with both
 *      hashes, all registers, time since energizing, isolation-table state
 *      and the signal-quality note.
 *
 * Operator keys (single keys, no Enter needed; Ctrl+C or ! aborts a run):
 *   h home, centre, align phase      r run (real; gated)      d dry run
 *   g home + align + real run        f real run, warm-up gate overridden
 *   1/2/3 go to 15/60/105 mm (signal quality check)
 *   w warm-up shuttle 15 <-> 105 mm at 3 mm/s until w is pressed again; the
 *     leg in progress is finished, then the stage returns to P2 at 1/256
 *   c check the MSCNT values TMCStepper misreads (see Ms1Driver)
 *   x register readback   t plan   s status   0 release motor   ? menu
 *   n continue at the HOLD
 * Line commands (end with Enter):
 *   :E <min>   motor was energized <min> minutes before this boot
 *   :I active|passive   isolation table state
 *   :Q <text>  signal quality note (e.g. 15mm=78% 60mm=80% 105mm=74%)
 */

#include <Arduino.h>
#include <TMCStepper.h>
#include "driver/rmt_tx.h"
#include "ms1_config.h"

constexpr uint8_t STEP_PIN = 7;
constexpr uint8_t DIR_PIN = 8;
constexpr uint8_t EN_PIN = 9;
constexpr uint8_t UART_RX_PIN = 18;
constexpr uint8_t UART_TX_PIN = 17;
constexpr uint8_t SW_NEG_PIN = 10;
constexpr uint8_t SW_POS_PIN = 11;
constexpr int SWITCH_ACTIVE_LEVEL = LOW;
constexpr uint8_t DRIVER_ADDRESS = 0;
constexpr float R_SENSE_OHM = CFG_R_SENSE_MOHM / 1000.0F;
constexpr uint32_t DRIVER_BAUD = 115200;
constexpr uint16_t STEP_HIGH_US = 3;

constexpr double USTEP_PER_MM = 256.0 * CFG_STEPS_PER_REV / CFG_LEAD_MM;
constexpr double ACCEL_U_S2 = CFG_A_MM_S2 * USTEP_PER_MM;
constexpr double TRANSIT_RATE_U_S = CFG_V_MM_S * USTEP_PER_MM;
constexpr double RMT_MIN_RATE_HZ = 1000000.0 / (double)CFG_RMT_MAX_PERIOD_US;
constexpr int32_t PHASE_PROBE_U = 16;
constexpr uint8_t N_COUNTED_WRITES = 7;

// record flags
constexpr uint16_t FLAG_MSCNT_READ = 1u << 0;     // MSCNT reads disagreed
constexpr uint16_t FLAG_MSCNT_PHASE = 1u << 1;    // MSCNT != prediction at segment end
constexpr uint16_t FLAG_CS = 1u << 2;             // CS_ACTUAL != current in force
constexpr uint16_t FLAG_DRV_FAULT = 1u << 3;
constexpr uint16_t FLAG_MRES_STATE = 1u << 4;     // segment MRES != MRES in force

HardwareSerial TmcSerial(1);
// TMCStepper 0.7.3 discards a valid reply whose CRC byte happens to be 0 and
// returns 0 instead.  For MSCNT that is every read of 102, 503, 645 and 788; it
// aborted the run of 14 Dec 2026 at row 1271 (MSCNT 102).  The library uses
// crc == 0 to catch a timeout, for which _sendDatagram returns 0 as a whole, so
// this override tests for that and accepts a zero CRC.  Every getter uses it.
class Ms1Driver : public TMC2209Stepper {
 public:
  using TMC2209Stepper::TMC2209Stepper;

 protected:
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
Ms1Driver driver(&TmcSerial, R_SENSE_OHM, DRIVER_ADDRESS);
rmt_channel_handle_t rmtChannel = nullptr;
rmt_encoder_handle_t rmtEncoder = nullptr;
rmt_symbol_word_t rmtBuffers[CFG_RMT_RING][CFG_RMT_CHUNK];
size_t rmtBufferIndex = 0;

struct SegRecord {
  uint16_t row;
  uint16_t mscntStart;
  uint16_t mscntEnd;
  uint16_t flags;
  uint32_t startMs;
  uint32_t endMs;
  uint32_t lastEdgeUs;      // when the final pulse of this segment went out
  uint32_t pulses;          // pulses emitted in this segment
  uint32_t drvStatus;
  uint32_t aux;             // MOVE/STEP: commanded steps; SETMRES: CHOPCONF after;
                            // SETCUR: IFCNT delta<<16 | CS_ACTUAL<<8 | CS; HOLD: held ms
};

SegRecord records[CFG_SEG_COUNT];
uint16_t recordCount = 0;
int32_t positionU = CFG_PARK_U;
uint32_t uStepPerDriverStep = 1;     // 1/256 counts per driver step
uint8_t currentMresCode = 0;
uint8_t currentCs = CFG_CS_RUN;
uint32_t lastEdgeUs = 0;
uint16_t currentBlock = 0;
bool driverReady = false;
bool rmtReady = false;
bool positionArmed = false;
bool phaseAligned = false;
bool abortRequested = false;
bool unsafeFault = false;          // switch, soft limit, driver fault: release the motor
bool checkFault = false;           // MSCNT, MRES, current, table: keep the motor energized
bool running = false;
bool timeLimited = false;
bool dryRun = false;
bool warming = false;              // warm-up shuttle running
bool warmStop = false;             // w pressed again: finish the leg and stop
bool warmOverride = false;
bool lastDirPositive = true;
bool directionKnown = false;
int8_t sigma = 0;                  // +1: MSCNT rises with positive DIR; 0 unknown
int32_t phaseShiftU = 0;
uint16_t alignMscntCentre = 0;
uint32_t sequenceStartedMs = 0;
uint32_t holdMsTotal = 0;
uint16_t homeNegMscnt = 0;
uint16_t homePosMscnt = 0;
uint16_t centreMscnt = 0;
bool homePhaseValid = false;
bool energized = false;
uint32_t energizedSinceMs = 0;
uint32_t energizedPriorMin = 0;
uint8_t isolationState = 0;        // 0 unset, 1 active, 2 passive
char qualityNote[100] = "";
char lineBuf[120];
uint8_t lineLen = 0;
bool lineMode = false;

struct RegSnapshot {
  uint32_t gconf, chopconf, pwmconf, ioin, drvStatus, mscuract;
  uint8_t gstat, ifcnt, writesOk;
  uint16_t mscnt;
  bool gconfOk, chopOk, versionOk, csOk, spreadOk, faultOk, pass;
};
RegSnapshot regs = {};

inline double mmOf(int32_t u) { return (double)u / USTEP_PER_MM; }
inline int32_t ustepsOf(double mm) { return (int32_t)llround(mm * USTEP_PER_MM); }
inline uint16_t mresOf(uint8_t code) { return (uint16_t)(256u >> code); }
inline uint32_t ihr(uint8_t cs) {
  return ((uint32_t)CFG_IHOLDDELAY << 16) | ((uint32_t)cs << 8) | (uint32_t)cs;
}
inline double csToMa(uint8_t cs) {
  return (cs + 1) / 32.0 * 0.180 / (R_SENSE_OHM + 0.02) / 1.41421356 * 1000.0;
}

bool switchPressed(uint8_t pin) {
  if (digitalRead(pin) != SWITCH_ACTIVE_LEVEL) return false;
  delayMicroseconds(300);
  return digitalRead(pin) == SWITCH_ACTIVE_LEVEL;
}

bool switchAhead(bool positive) {
  return switchPressed(positive ? SW_POS_PIN : SW_NEG_PIN);
}

void setEnergized(bool on) {
  digitalWrite(EN_PIN, on ? LOW : HIGH);
  if (on && !energized) {
    energizedSinceMs = millis();
    energizedPriorMin = 0;
  }
  if (!on && energized) energizedPriorMin = 0;
  energized = on;
}

double energizedMin() {
  if (!energized) return 0.0;
  return (double)energizedPriorMin + (double)(millis() - energizedSinceMs) / 60000.0;
}

bool pollAbort() {
  if (Serial.available()) {
    const int k = Serial.read();
    if (k == 3 || k == '!') {                  // Ctrl+C, or ! from a line-mode monitor
      abortRequested = true;
      return true;
    }
    if (warming && k == 'w') warmStop = true;
  }
  return abortRequested || unsafeFault || checkFault;
}

bool waitUntilUs(uint32_t deadlineUs) {
  while ((int32_t)(deadlineUs - micros()) > 0) {
    if (pollAbort()) return false;
    const int32_t remaining = (int32_t)(deadlineUs - micros());
    if (remaining > 4000) delay(1);
  }
  return true;
}

bool waitMs(uint32_t durationMs) {
  return waitUntilUs(micros() + durationMs * 1000UL);
}

// MSCNT read twice; accepted only when two consecutive reads agree.
bool readMscnt(uint16_t *out) {
  uint16_t a = driver.MSCNT();
  for (uint8_t i = 0; i < 3; ++i) {
    const uint16_t b = driver.MSCNT();
    if (a == b && a < 1024) {
      *out = a;
      return true;
    }
    a = b;
  }
  *out = a;
  return false;
}

// MSCNT the phase-locked frame predicts at the commanded position.  On the
// grids the table uses, the coarse-MRES MSCNT equals the 1/256 count.
uint16_t expectedMscnt() {
  const int32_t rel = (positionU - CFG_P2_U) % 1024;
  int32_t m = ((int32_t)CFG_MSCNT_P2 + (int32_t)sigma * rel) % 1024;
  if (m < 0) m += 1024;
  return (uint16_t)m;
}

uint32_t readDrvStatus() {
  uint32_t s = driver.DRV_STATUS();
  // one re-read on anything suspicious: a single bad UART frame is not a fault
  if ((s & 0x3EUL) || ((s >> 16) & 0x1FUL) != currentCs) s = driver.DRV_STATUS();
  return s;
}

bool driverStatusFault(uint32_t status) {
  return status & ((1UL << 1) | (1UL << 2) | (1UL << 3) | (1UL << 4) | (1UL << 5));
}

bool beginRmt() {
  rmt_tx_channel_config_t channel = {};
  channel.gpio_num = (gpio_num_t)STEP_PIN;
  channel.clk_src = RMT_CLK_SRC_DEFAULT;
  channel.resolution_hz = CFG_RMT_HZ;
  channel.mem_block_symbols = 64;
  channel.trans_queue_depth = 4;
  if (rmt_new_tx_channel(&channel, &rmtChannel) != ESP_OK) return false;
  rmt_copy_encoder_config_t encoder = {};
  if (rmt_new_copy_encoder(&encoder, &rmtEncoder) != ESP_OK) return false;
  return rmt_enable(rmtChannel) == ESP_OK;
}

inline void makeRmtSymbol(rmt_symbol_word_t &symbol, uint32_t periodUs) {
  if (periodUs < STEP_HIGH_US + 1) periodUs = STEP_HIGH_US + 1;
  if (periodUs > CFG_RMT_MAX_PERIOD_US) periodUs = CFG_RMT_MAX_PERIOD_US;
  symbol.level0 = 1;
  symbol.duration0 = STEP_HIGH_US;
  symbol.level1 = 0;
  symbol.duration1 = (uint16_t)(periodUs - STEP_HIGH_US);
}

void setDirection(bool positive) {
  if (directionKnown && positive == lastDirPositive) return;
  digitalWrite(DIR_PIN, positive ? HIGH : LOW);
  delayMicroseconds(20);
  lastDirPositive = positive;
  directionKnown = true;
}

// One safety gate for every pulse-emitting path.  count is in driver steps.
bool stepAllowed(bool positive, uint32_t count, bool seeking) {
  if (switchAhead(positive)) {
    if (!seeking) unsafeFault = true;
    return false;
  }
  const int32_t travel = (int32_t)(count * uStepPerDriverStep);
  const int32_t next = positionU + (positive ? travel : -travel);
  if (!seeking && ((positive && next > CFG_SOFT_MAX_U) ||
                   (!positive && next < CFG_SOFT_MIN_U))) {
    unsafeFault = true;
    return false;
  }
  return true;
}

bool emitSinglePulse(bool positive, bool seeking) {
  if (!stepAllowed(positive, 1, seeking)) return false;
  setDirection(positive);
  rmt_symbol_word_t symbol;
  makeRmtSymbol(symbol, STEP_HIGH_US + 1);
  rmt_transmit_config_t tx = {};
  tx.loop_count = 0;
  if (rmt_transmit(rmtChannel, rmtEncoder, &symbol, sizeof(symbol), &tx) != ESP_OK ||
      rmt_tx_wait_all_done(rmtChannel, -1) != ESP_OK) {
    unsafeFault = true;
    return false;
  }
  lastEdgeUs = micros();
  positionU += positive ? (int32_t)uStepPerDriverStep : -(int32_t)uStepPerDriverStep;
  return true;
}

// Buffered RMT path: trapezoidal profile peaking at rateHz, in driver steps.
uint32_t emitProfile(uint32_t pulses, bool positive, double rateHz,
                     uint32_t chunk = CFG_RMT_CHUNK, bool seeking = false) {
  if (!pulses) return 0;
  setDirection(positive);
  const double accelSteps = ACCEL_U_S2 / (double)uStepPerDriverStep;
  uint32_t nAccel = (uint32_t)(rateHz * rateHz / (2.0 * accelSteps));
  if (2 * nAccel > pulses) nAccel = pulses / 2;
  uint32_t queued = 0;
  while (queued < pulses) {
    if (pollAbort()) break;
    const uint32_t count = min(chunk, pulses - queued);
    if (!stepAllowed(positive, count, seeking)) break;
    rmt_symbol_word_t *buffer = rmtBuffers[rmtBufferIndex];
    rmtBufferIndex = (rmtBufferIndex + 1) % CFG_RMT_RING;
    for (uint32_t k = 0; k < count; ++k) {
      const uint32_t i = queued + k;
      double rate;
      if (i < nAccel) rate = sqrt(2.0 * accelSteps * (double)(i + 1));
      else if (i >= pulses - nAccel) rate = sqrt(2.0 * accelSteps * (double)(pulses - i));
      else rate = rateHz;
      if (rate < 1.0) rate = 1.0;
      makeRmtSymbol(buffer[k], (uint32_t)llround(1000000.0 / rate));
    }
    rmt_transmit_config_t tx = {};
    tx.loop_count = 0;
    if (rmt_transmit(rmtChannel, rmtEncoder, buffer, count * sizeof(rmt_symbol_word_t), &tx) !=
        ESP_OK) {
      unsafeFault = true;
      break;
    }
    queued += count;
    positionU += positive ? (int32_t)(count * uStepPerDriverStep)
                          : -(int32_t)(count * uStepPerDriverStep);
  }
  if (rmt_tx_wait_all_done(rmtChannel, -1) != ESP_OK) unsafeFault = true;
  lastEdgeUs = micros();
  return queued;
}

// Slow path, one pulse per micros() deadline (homing creep only in MS1).
uint32_t emitSlowRate(uint32_t pulses, bool positive, double rateHz) {
  const uint32_t periodUs = (uint32_t)llround(1000000.0 / rateHz);
  uint32_t deadline = micros();
  uint32_t done = 0;
  while (done < pulses) {
    if (pollAbort()) break;
    if (!emitSinglePulse(positive, false)) break;
    ++done;
    deadline += periodUs;
    if (done < pulses && !waitUntilUs(deadline)) break;
  }
  return done;
}

uint32_t emitAtRate(uint32_t pulses, bool positive, double rateHz) {
  if (!pulses) return 0;
  if (rateHz >= RMT_MIN_RATE_HZ) return emitProfile(pulses, positive, rateHz);
  return emitSlowRate(pulses, positive, rateHz);
}

// rateUperS in 1/256 counts per second: the same number at every MRES.
bool travelTo(int32_t targetU, double rateUperS, uint32_t *cmdSteps = nullptr,
              uint32_t *emittedOut = nullptr) {
  if (!positionArmed || targetU < CFG_SOFT_MIN_U || targetU > CFG_SOFT_MAX_U) {
    unsafeFault = true;
    return false;
  }
  const int32_t delta = targetU - positionU;
  if (!delta) return true;
  if (delta % (int32_t)uStepPerDriverStep) {
    Serial.printf("# ERR,reason=not_divisible,delta_u=%ld,mres=1/%u\n", (long)delta,
                  mresOf(currentMresCode));
    checkFault = true;
    return false;
  }
  const bool positive = delta > 0;
  const uint32_t wanted = (uint32_t)((positive ? delta : -delta) / (int32_t)uStepPerDriverStep);
  const uint32_t emitted = emitAtRate(wanted, positive, rateUperS / (double)uStepPerDriverStep);
  if (cmdSteps) *cmdSteps = wanted;
  if (emittedOut) *emittedOut = emitted;
  return emitted == wanted && !unsafeFault && !abortRequested;
}

// Strict MRES switch: MSCNT must not move, must sit on the new grid and must
// equal the frame's prediction.  The table puts every switch where that holds.
bool applyMres(uint8_t code, uint32_t *chopAfterOut) {
  uint16_t before = 0, after = 0;
  const bool r0 = readMscnt(&before);
  const uint32_t chop = driver.CHOPCONF();
  driver.CHOPCONF((chop & ~0x0F000000UL) | ((uint32_t)code << 24));
  delay(5);
  const uint32_t chopAfter = driver.CHOPCONF();
  const bool r1 = readMscnt(&after);
  *chopAfterOut = chopAfter;
  const bool took = ((chopAfter >> 24) & 0x0FUL) == code;
  const bool rest = (chopAfter & ~0x0F000000UL) == (CFG_CHOPCONF_256 & ~0x0F000000UL);
  const uint16_t step = (uint16_t)(1u << code);
  const bool onGrid = code == 0 || (after % step) == step / 2;
  const bool still = after == before;
  const uint16_t expect = expectedMscnt();
  const bool phase = sigma == 0 || after == expect;
  if (r0 && r1 && took && rest && onGrid && still && phase) {
    currentMresCode = code;
    uStepPerDriverStep = 1UL << code;
    return true;
  }
  Serial.printf("# ERR,reason=mres_switch,to=1/%u,mscnt_before=%u,mscnt_after=%u,"
                "mscnt_expected=%u,chopconf=0x%08lX,took=%u,other_bits_ok=%u,on_grid=%u,"
                "unchanged=%u\n",
                mresOf(code), before, after, expect, (unsigned long)chopAfter, took, rest,
                onGrid, still);
  checkFault = true;
  return false;
}

// IHOLD_IRUN is write-only: the write is read back as IFCNT + 1 and as
// DRV_STATUS.CS_ACTUAL, which equals IHOLD = IRUN at rest.
bool applyCurrent(uint8_t cs, uint32_t *aux) {
  if (cs > CFG_CS_MAX) {
    Serial.printf("# ERR,reason=current_above_max,cs=%u,cs_max=%u\n", cs, CFG_CS_MAX);
    checkFault = true;
    return false;
  }
  const uint8_t ifc0 = driver.IFCNT();
  driver.IHOLD_IRUN(ihr(cs));
  delay(5);
  const uint8_t ifc1 = driver.IFCNT();
  uint8_t csAct = 0xFF;
  for (uint8_t i = 0; i < 10; ++i) {
    csAct = (uint8_t)((driver.DRV_STATUS() >> 16) & 0x1FUL);
    if (csAct == cs) break;
    delay(5);
  }
  const uint8_t writes = (uint8_t)(ifc1 - ifc0);
  *aux = ((uint32_t)writes << 16) | ((uint32_t)csAct << 8) | cs;
  if (writes == 1 && csAct == cs) {
    currentCs = cs;
    return true;
  }
  Serial.printf("# ERR,reason=current_readback,cs=%u,cs_actual=%u,ifcnt_delta=%u\n", cs, csAct,
                writes);
  checkFault = true;
  return false;
}

template <typename F>
bool countedWrite(F write) {
  const uint8_t before = driver.IFCNT();
  write();
  delay(2);
  return (uint8_t)(driver.IFCNT() - before) == 1;
}

// Write every register MS1 depends on, read back what can be read, count the
// rest.  Only at 1/256: rewriting CHOPCONF must not change the resolution.
bool applyAndVerifyRegisters(bool print) {
  RegSnapshot &r = regs;
  driver.GSTAT(0x07);                                   // clear reset/drv_err/uv_cp
  uint8_t ok = 0;
  ok += countedWrite([] { driver.GCONF(CFG_GCONF); });
  ok += countedWrite([] { driver.CHOPCONF(CFG_CHOPCONF_256); });
  ok += countedWrite([] { driver.IHOLD_IRUN(ihr(CFG_CS_RUN)); });
  ok += countedWrite([] { driver.TPOWERDOWN(CFG_TPOWERDOWN); });
  ok += countedWrite([] { driver.TPWMTHRS(CFG_TPWMTHRS); });
  ok += countedWrite([] { driver.TCOOLTHRS(CFG_TCOOLTHRS); });
  ok += countedWrite([] { driver.COOLCONF(CFG_COOLCONF); });
  currentMresCode = 0;
  uStepPerDriverStep = 1;
  currentCs = CFG_CS_RUN;
  delay(10);
  r.writesOk = ok;
  r.gconf = driver.GCONF();
  r.chopconf = driver.CHOPCONF();
  r.pwmconf = driver.PWMCONF();
  r.ioin = driver.IOIN();
  r.gstat = driver.GSTAT();
  r.ifcnt = driver.IFCNT();
  r.mscuract = driver.MSCURACT();
  readMscnt(&r.mscnt);
  r.drvStatus = driver.DRV_STATUS();
  for (uint8_t i = 0; i < 10 && ((r.drvStatus >> 16) & 0x1FUL) != CFG_CS_RUN; ++i) {
    delay(5);
    r.drvStatus = driver.DRV_STATUS();
  }
  r.gconfOk = (r.gconf & 0x3FFUL) == (CFG_GCONF & 0x3FFUL);
  r.chopOk = r.chopconf == CFG_CHOPCONF_256;
  r.versionOk = (uint8_t)(r.ioin >> 24) == CFG_IOIN_VERSION;
  r.csOk = ((r.drvStatus >> 16) & 0x1FUL) == CFG_CS_RUN;
  r.spreadOk = (r.gconf & (1UL << 2)) && !(r.drvStatus & (1UL << 30));
  r.faultOk = !driverStatusFault(r.drvStatus) && !(r.gstat & 0x02);
  r.pass = r.writesOk == N_COUNTED_WRITES && r.gconfOk && r.chopOk && r.versionOk && r.csOk &&
           r.spreadOk && r.faultOk;
  if (print) {
    Serial.printf("# REGISTERS,gconf=0x%08lX,chopconf=0x%08lX,ihold_irun=0x%08lX,"
                  "tpowerdown=%u,tpwmthrs=%lu,tcoolthrs=%lu,coolconf=0x%04X,pwmconf=0x%08lX,"
                  "ioin=0x%08lX,drv_status=0x%08lX,gstat=0x%02X,ifcnt=%u,mscnt=%u,"
                  "mscuract=0x%08lX\n",
                  (unsigned long)r.gconf, (unsigned long)r.chopconf,
                  (unsigned long)ihr(CFG_CS_RUN), CFG_TPOWERDOWN, (unsigned long)CFG_TPWMTHRS,
                  (unsigned long)CFG_TCOOLTHRS, CFG_COOLCONF, (unsigned long)r.pwmconf,
                  (unsigned long)r.ioin, (unsigned long)r.drvStatus, r.gstat, r.ifcnt, r.mscnt,
                  (unsigned long)r.mscuract);
    Serial.printf("# REGFIELDS,cs_run=%u,cs_actual=%lu,ihold=%u,irun=%u,iholddelay=%u,"
                  "tpowerdown=%u,en_spreadCycle=%lu,stealth=%lu,tpwmthrs=%lu,intpol=%lu,"
                  "I_scale_analog=%lu,internal_rsense=%lu,vsense=%lu,mres=%u,toff=%lu,"
                  "r_sense_ohm=%.3f,i_rms_ma=%.0f,version=0x%02lX\n",
                  CFG_CS_RUN, (unsigned long)((r.drvStatus >> 16) & 0x1FUL), CFG_CS_RUN,
                  CFG_CS_RUN, CFG_IHOLDDELAY, CFG_TPOWERDOWN,
                  (unsigned long)((r.gconf >> 2) & 1UL), (unsigned long)((r.drvStatus >> 30) & 1UL),
                  (unsigned long)CFG_TPWMTHRS, (unsigned long)((r.chopconf >> 28) & 1UL),
                  (unsigned long)(r.gconf & 1UL), (unsigned long)((r.gconf >> 1) & 1UL),
                  (unsigned long)((r.chopconf >> 17) & 1UL),
                  mresOf((uint8_t)((r.chopconf >> 24) & 0x0FUL)),
                  (unsigned long)(r.chopconf & 0x0FUL), (double)R_SENSE_OHM, csToMa(CFG_CS_RUN),
                  (unsigned long)(r.ioin >> 24));
    Serial.printf("# REGCHECK,writes_counted=%u/%u,gconf=%u,chopconf=%u,version=%u,"
                  "cs_actual=%u,spreadcycle=%u,no_fault=%u,pass=%u\n",
                  r.writesOk, N_COUNTED_WRITES, r.gconfOk, r.chopOk, r.versionOk, r.csOk,
                  r.spreadOk, r.faultOk, r.pass);
  }
  return r.pass;
}

// Homing is the proven E0/E1-E4 implementation, run at 1/256 throughout.
constexpr double HOME_SEEK_MM_S = 2.0;
constexpr double HOME_SLOW_MM_S = 0.15;
constexpr double HOME_BACKOFF_MM = 2.0;
constexpr uint8_t HOME_TOUCHES = 3;
constexpr double HOME_MAX_TRAVEL_MM = 200.0;
constexpr uint32_t HOME_CHUNK = 16;

void jog(double mm, double vMmS) {
  const int32_t delta = ustepsOf(fabs(mm));
  if (!delta) return;
  emitProfile((uint32_t)(delta / (int32_t)uStepPerDriverStep), mm > 0,
              vMmS * USTEP_PER_MM / (double)uStepPerDriverStep, HOME_CHUNK, true);
}

bool homeEnd(bool positive, int32_t *trigger) {
  if (!switchPressed(positive ? SW_POS_PIN : SW_NEG_PIN))
    jog(positive ? HOME_MAX_TRAVEL_MM : -HOME_MAX_TRAVEL_MM, HOME_SEEK_MM_S);
  if (abortRequested || !switchPressed(positive ? SW_POS_PIN : SW_NEG_PIN)) return false;
  int32_t sum = 0;
  for (uint8_t touch = 0; touch < HOME_TOUCHES; ++touch) {
    jog(positive ? -HOME_BACKOFF_MM : HOME_BACKOFF_MM, HOME_SEEK_MM_S);
    int32_t crept = 0;
    while (!switchPressed(positive ? SW_POS_PIN : SW_NEG_PIN)) {
      if (pollAbort()) return false;
      emitProfile(1, positive, HOME_SLOW_MM_S * USTEP_PER_MM / (double)uStepPerDriverStep, 1,
                  true);
      crept += (int32_t)uStepPerDriverStep;
      if (crept > ustepsOf(2 * HOME_BACKOFF_MM)) return false;
    }
    sum += crept;
  }
  *trigger = sum / HOME_TOUCHES;
  return true;
}

// Shift the frame once so that MSCNT = CFG_MSCNT_P2 at P2 (module comment 2).
bool alignPhase() {
  uint16_t m0 = 0, m1 = 0, m2 = 0;
  if (currentMresCode != 0 || !readMscnt(&m0)) {
    Serial.println("# ERR,reason=phase_align_precondition");
    return false;
  }
  const int32_t start = positionU;
  if (!travelTo(positionU + PHASE_PROBE_U, TRANSIT_RATE_U_S) || !readMscnt(&m1)) {
    Serial.println("# ERR,reason=phase_probe_move");
    return false;
  }
  const int32_t d = ((int32_t)m1 - (int32_t)m0 + 1024) % 1024;
  if (d == PHASE_PROBE_U) sigma = 1;
  else if (d == 1024 - PHASE_PROBE_U) sigma = -1;
  else {
    sigma = 0;
    Serial.printf("# ERR,reason=phase_probe,mscnt_before=%u,mscnt_after=%u\n", m0, m1);
    return false;
  }
  int32_t diff = ((int32_t)CFG_MSCNT_P2 - (int32_t)m1 + 1024) % 1024;
  if (diff >= 512) diff -= 1024;
  if (!travelTo(positionU + sigma * diff, TRANSIT_RATE_U_S) || !readMscnt(&m2) ||
      m2 != CFG_MSCNT_P2) {
    Serial.printf("# ERR,reason=phase_align,mscnt=%u,target=%u\n", m2, CFG_MSCNT_P2);
    sigma = 0;
    return false;
  }
  phaseShiftU = positionU - start;
  alignMscntCentre = m0;
  positionU = CFG_PARK_U;
  phaseAligned = true;
  Serial.printf("# PHASE_ALIGN,mscnt_at_centre=%u,sigma=%d,frame_shift_u=%ld,"
                "frame_shift_um=%.3f,mscnt_p2=%u,mscnt_p1=%u,mscnt_p3=%u\n",
                m0, sigma, (long)phaseShiftU, mmOf(phaseShiftU) * 1000.0, m2,
                (uint16_t)((CFG_MSCNT_P2 + sigma * ((CFG_P1_U - CFG_P2_U) % 1024) + 2048) % 1024),
                (uint16_t)((CFG_MSCNT_P2 + sigma * ((CFG_P3_U - CFG_P2_U) % 1024) + 2048) % 1024));
  return true;
}

bool homeAndCentre() {
  int32_t negTrigger = 0, posTrigger = 0;
  positionArmed = false;
  phaseAligned = false;
  sigma = 0;
  abortRequested = unsafeFault = checkFault = false;
  if (!applyAndVerifyRegisters(true)) {
    Serial.println("# ERR,reason=register_check_failed");
    return false;
  }
  setEnergized(true);
  if (!homeEnd(false, &negTrigger)) return false;
  homeNegMscnt = driver.MSCNT();
  const int32_t crossStart = positionU;
  if (!switchPressed(SW_POS_PIN)) jog(HOME_MAX_TRAVEL_MM, HOME_SEEK_MM_S);
  if (abortRequested || !switchPressed(SW_POS_PIN)) return false;
  const int32_t span = positionU - crossStart;
  if (!homeEnd(true, &posTrigger)) return false;
  homePosMscnt = driver.MSCNT();
  Serial.printf("# HOMED,travel_mm=%.4f,soft_mm=%.3f..%.3f\n", mmOf(span), mmOf(CFG_SOFT_MIN_U),
                mmOf(CFG_SOFT_MAX_U));
  positionU = span;
  positionArmed = true;
  if (!travelTo(CFG_PARK_U, HOME_SEEK_MM_S * USTEP_PER_MM)) {
    Serial.println("# ERR,reason=centre_failed");
    positionArmed = false;
    return false;
  }
  centreMscnt = driver.MSCNT();
  homePhaseValid = true;
  Serial.printf("# CENTRED,x_usteps=%ld,x_mm=%.6f,MSCNT=%u,home_neg_MSCNT=%u,home_pos_MSCNT=%u\n",
                (long)positionU, mmOf(positionU), centreMscnt, homeNegMscnt, homePosMscnt);
  if (!alignPhase()) {
    positionArmed = false;
    return false;
  }
  return true;
}

bool configureDriver() {
  setEnergized(false);
  TmcSerial.begin(DRIVER_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  delay(100);
  driver.begin();
  const bool ok = applyAndVerifyRegisters(true);
  // Energize only on a passing check: with the UART wrong the driver would run
  // on its VREF current, which nothing here bounds.
  if (ok) setEnergized(true);
  return ok;
}

bool holdForOperator(uint32_t *heldMs) {
  const uint32_t t0 = millis();
  Serial.printf("# HOLD,part_done=1,x_mm=%.6f,active_ms=%lu,action=%s\n", mmOf(positionU),
                (unsigned long)(t0 - sequenceStartedMs - holdMsTotal),
                dryRun ? "auto_continue" : "stop_capture_1_start_capture_2_then_press_n");
  uint32_t lastNote = t0;
  bool go = false;
  while (!go) {
    if (dryRun && millis() - t0 >= CFG_DRY_HOLD_MS) break;
    if (Serial.available()) {
      const int k = Serial.read();
      if (k == 3 || k == '!') {
        abortRequested = true;
        return false;
      }
      go = k == 'n' || k == 'N';
    }
    if (millis() - lastNote >= 60000UL) {
      lastNote = millis();
      Serial.printf("# HOLDING,held_s=%lu,press=n\n", (unsigned long)((lastNote - t0) / 1000UL));
    }
    delay(2);
  }
  *heldMs = millis() - t0;
  holdMsTotal += *heldMs;
  Serial.printf("# CONTINUE,held_ms=%lu\n", (unsigned long)*heldMs);
  return true;
}

bool executeSegment(const MsSeg &seg) {
  if (recordCount >= CFG_SEG_COUNT) {
    checkFault = true;
    return false;
  }
  SegRecord &rec = records[recordCount];
  rec.row = seg.row;
  rec.flags = 0;
  rec.aux = 0;
  rec.pulses = 0;
  uint16_t m = 0;
  if (!readMscnt(&m)) rec.flags |= FLAG_MSCNT_READ;
  rec.mscntStart = m;
  rec.startMs = millis();
  bool ok = true;
  if (seg.type != MS_SETMRES && seg.mres_code != currentMresCode) {
    rec.flags |= FLAG_MRES_STATE;
    checkFault = true;
    ok = false;
  }
  if (ok) {
    switch (seg.type) {
      case MS_MOVE:
        ok = travelTo(seg.u_target, (double)seg.rate_mcps / 1000.0, &rec.aux, &rec.pulses);
        break;
      case MS_STEP: {
        const int32_t delta = seg.u_target - positionU;
        if (delta != (int32_t)uStepPerDriverStep && delta != -(int32_t)uStepPerDriverStep) {
          Serial.printf("# ERR,reason=not_one_step,row=%u,delta_u=%ld\n", seg.row, (long)delta);
          checkFault = true;
          ok = false;
          break;
        }
        rec.aux = 1;
        ok = emitSinglePulse(delta > 0, false);
        if (ok) {
          rec.pulses = 1;
          ok = waitUntilUs(lastEdgeUs + seg.end_offset_ms * 1000UL);
        }
        break;
      }
      case MS_DWELL:
        ok = waitUntilUs(lastEdgeUs + seg.end_offset_ms * 1000UL);
        break;
      case MS_SETMRES:
        ok = applyMres(seg.mres_code, &rec.aux);
        break;
      case MS_SETCUR:
        ok = applyCurrent(seg.arg, &rec.aux);
        break;
      case MS_WAIT:
        ok = waitMs(seg.end_offset_ms);
        break;
      case MS_HOLD:
        ok = holdForOperator(&rec.aux);
        break;
      default:
        checkFault = true;
        ok = false;
        break;
    }
  }
  rec.endMs = millis();
  rec.lastEdgeUs = lastEdgeUs;
  if (!readMscnt(&m)) rec.flags |= FLAG_MSCNT_READ;
  rec.mscntEnd = m;
  if (sigma != 0 && m != expectedMscnt()) {
    rec.flags |= FLAG_MSCNT_PHASE;
    checkFault = true;
    ok = false;
  }
  rec.drvStatus = readDrvStatus();
  if (((rec.drvStatus >> 16) & 0x1FUL) != currentCs) {
    rec.flags |= FLAG_CS;
    checkFault = true;
    ok = false;
  }
  if (driverStatusFault(rec.drvStatus)) {
    rec.flags |= FLAG_DRV_FAULT;
    unsafeFault = true;
    ok = false;
  }
  ++recordCount;
  return ok;
}

const char *typeName(uint8_t type) {
  switch (type) {
    case MS_MOVE: return "move";
    case MS_STEP: return "step";
    case MS_DWELL: return "dwell";
    case MS_SETMRES: return "setmres";
    case MS_SETCUR: return "setcur";
    case MS_WAIT: return "wait";
    case MS_HOLD: return "hold";
    default: return "?";
  }
}

const char *isolationName() {
  return isolationState == 1 ? "active" : isolationState == 2 ? "passive" : "unset";
}

void printEnergized() {
  const double total = energizedMin();
  Serial.printf("# ENERGIZED,on=%u,since_enable_min=%.1f,before_boot_min=%lu,total_min=%.1f,"
                "required_min=%lu,warm=%u,override=%u\n",
                energized, energized ? (double)(millis() - energizedSinceMs) / 60000.0 : 0.0,
                (unsigned long)energizedPriorMin, total, (unsigned long)CFG_WARMUP_MIN,
                total >= (double)CFG_WARMUP_MIN, warmOverride);
}

void printHeader() {
  Serial.printf("# SESSION,experiment=%s,mode=%s,config_sha256=%s,table_sha256=%s,segments=%u,"
                "reads=%u,planned_ms=%lu,part1_ms=%lu,part2_ms=%lu,watchdog_ms=%lu,dropped=%s,"
                "unit=1/256_counts,windows_from=t_last_edge\n",
                CFG_EXPERIMENT, dryRun ? "dry" : "real", CFG_HASH, CFG_TABLE_HASH, CFG_SEG_COUNT,
                CFG_READ_COUNT, (unsigned long)CFG_PLAN_DURATION_MS,
                (unsigned long)CFG_PLAN_PART1_MS, (unsigned long)CFG_PLAN_PART2_MS,
                (unsigned long)CFG_WATCHDOG_MS, CFG_DROPPED);
  printEnergized();
  Serial.printf("# TABLE_STATE,isolation=%s\n", isolationName());
  Serial.printf("# SIGNAL_QUALITY,note=\"%s\"\n", qualityNote);
  Serial.printf("# SETTINGS,lead_mm=%.3f,steps_rev=%u,ustep_per_mm=%.1f,v_mm_s=%.3f,"
                "a_mm_s2=%.3f,cs_run=%u,cs_max=%u,i_run_ma=%.0f,chopper=SpreadCycle,"
                "rmt_min_rate_hz=%.2f\n",
                CFG_LEAD_MM, CFG_STEPS_PER_REV, USTEP_PER_MM, CFG_V_MM_S, CFG_A_MM_S2, CFG_CS_RUN,
                CFG_CS_MAX, csToMa(CFG_CS_RUN), RMT_MIN_RATE_HZ);
  Serial.printf("# HOME_PHASE,valid=%u,home_neg_MSCNT=%u,home_pos_MSCNT=%u,centre_MSCNT=%u,"
                "sigma=%d,frame_shift_u=%ld,mscnt_p2=%u\n",
                homePhaseValid, homeNegMscnt, homePosMscnt, centreMscnt, sigma,
                (long)phaseShiftU, CFG_MSCNT_P2);
  Serial.printf("# POSITIONS,p1_u=%ld,p2_u=%ld,p3_u=%ld,p1_mm=%.6f,p2_mm=%.6f,p3_mm=%.6f\n",
                (long)CFG_P1_U, (long)CFG_P2_U, (long)CFG_P3_U, mmOf(CFG_P1_U), mmOf(CFG_P2_U),
                mmOf(CFG_P3_U));
}

void dumpTiming() {
  Serial.println("# SEG_FORMAT,row,block,type,mres,side,part,arg,u_target,cmd_steps,pulses,"
                 "mscnt_start,mscnt_end,start_ms,end_ms,last_edge_us,drv_status,aux,flags");
  for (uint16_t i = 0; i < recordCount; ++i) {
    const SegRecord &rec = records[i];
    const MsSeg &seg = CFG_SEGS[rec.row];
    const bool motion = seg.type == MS_MOVE || seg.type == MS_STEP;
    Serial.printf("# SEG,%u,%s,%s,%u,%s,%u,%u,%ld,%lu,%lu,%u,%u,%lu,%lu,%lu,0x%08lX,0x%08lX,%u\n",
                  seg.row, CFG_BLOCK_NAMES[seg.block], typeName(seg.type), mresOf(seg.mres_code),
                  CFG_SIDE_NAMES[seg.side], seg.part, seg.arg, (long)seg.u_target,
                  (unsigned long)(motion ? rec.aux : 0UL), (unsigned long)rec.pulses,
                  rec.mscntStart, rec.mscntEnd, (unsigned long)rec.startMs,
                  (unsigned long)rec.endMs, (unsigned long)rec.lastEdgeUs,
                  (unsigned long)rec.drvStatus, (unsigned long)(motion ? 0UL : rec.aux),
                  rec.flags);
    if ((i & 0x1F) == 0x1F) delay(2);
  }
}

// Gates for a real run; a dry run skips them (it moves the stage all the same).
bool gatesOpen(bool real) {
  bool ok = driverReady && rmtReady && positionArmed && phaseAligned && sigma != 0 && !running;
  if (!ok) {
    Serial.printf("# ERR,reason=not_ready,driver=%u,rmt=%u,armed=%u,phase_aligned=%u,"
                  "running=%u (press h first)\n",
                  driverReady, rmtReady, positionArmed, phaseAligned, running);
    return false;
  }
  if (!real) return true;
  const bool warm = energizedMin() >= (double)CFG_WARMUP_MIN || warmOverride;
  if (!warm || isolationState == 0 || qualityNote[0] == 0) {
    Serial.printf("# ERR,reason=gate,warm=%u,energized_min=%.1f,required_min=%lu,"
                  "isolation_set=%u,quality_note_set=%u (use :E, :I, :Q; f overrides warm-up)\n",
                  warm, energizedMin(), (unsigned long)CFG_WARMUP_MIN, isolationState != 0,
                  qualityNote[0] != 0);
    return false;
  }
  return true;
}

void runSession(bool dry) {
  if (!gatesOpen(!dry)) return;
  dryRun = dry;
  running = true;
  abortRequested = unsafeFault = checkFault = timeLimited = false;
  // the run starts at P2 in the phase-locked frame, at 1/256
  if (positionU != CFG_PARK_U && !travelTo(CFG_PARK_U, TRANSIT_RATE_U_S)) {
    Serial.println("# ERR,reason=could_not_reach_p2");
    running = false;
    return;
  }
  if (!applyAndVerifyRegisters(true)) {
    Serial.println("# ERR,reason=register_check_failed_at_start");
    running = false;
    return;
  }
  uint16_t m = 0;
  if (!readMscnt(&m) || m != expectedMscnt()) {
    Serial.printf("# ERR,reason=phase_lost_before_start,mscnt=%u,expected=%u\n", m,
                  expectedMscnt());
    running = false;
    return;
  }
  recordCount = 0;
  holdMsTotal = 0;
  printHeader();
  sequenceStartedMs = millis();
  lastEdgeUs = micros();
  Serial.printf("# SEQ_START,ms=%lu,uart_quiet=1,timing_buffer=RAM\n",
                (unsigned long)sequenceStartedMs);
  bool ok = true;
  for (uint16_t i = 0; ok && i < CFG_SEG_COUNT; ++i) {
    if (millis() - sequenceStartedMs - holdMsTotal >= CFG_WATCHDOG_MS) {
      timeLimited = true;
      ok = false;
      break;
    }
    currentBlock = CFG_SEGS[i].block;
    ok = executeSegment(CFG_SEGS[i]);
    if (abortRequested || unsafeFault || checkFault) ok = false;
  }
  const uint32_t elapsed = millis() - sequenceStartedMs;
  const bool complete = ok && recordCount == CFG_SEG_COUNT;
  const bool hadCheckFault = checkFault;
  bool restored = true;
  if (currentCs != CFG_CS_RUN && !unsafeFault) {   // never leave the motor at a swap current
    uint32_t aux = 0;
    checkFault = false;
    restored = applyCurrent(CFG_CS_RUN, &aux);
  }
  if (unsafeFault || !restored) setEnergized(false);   // switch, soft limit, driver fault
  if (!complete) positionArmed = phaseAligned = false;
  Serial.printf("# SEQ_DONE,elapsed_ms=%lu,active_ms=%lu,hold_ms=%lu,planned_ms=%lu,segments=%u,"
                "complete=%u,aborted=%u,unsafe=%u,check_fault=%u,time_limited=%u,block=%s,"
                "mode=%s,motor_energized=%u,cs_now=%u\n",
                (unsigned long)elapsed, (unsigned long)(elapsed - holdMsTotal),
                (unsigned long)holdMsTotal, (unsigned long)CFG_PLAN_DURATION_MS, recordCount,
                complete, abortRequested, unsafeFault, hadCheckFault, timeLimited,
                CFG_BLOCK_NAMES[currentBlock], dryRun ? "dry" : "real", energized, currentCs);
  checkFault = false;
  dumpTiming();
  uint16_t flagged = 0;
  for (uint16_t i = 0; i < recordCount; ++i) flagged += records[i].flags ? 1 : 0;
  Serial.printf("# SUMMARY,config_sha256=%s,table_sha256=%s,final_mres=%u,final_x_usteps=%ld,"
                "final_x_mm=%.6f,records_dumped=%u,records_flagged=%u,sigma=%d,"
                "frame_shift_u=%ld\n",
                CFG_HASH, CFG_TABLE_HASH, mresOf(currentMresCode), (long)positionU,
                mmOf(positionU), recordCount, flagged, sigma, (long)phaseShiftU);
  Serial.println("# DUMP_DONE");
  running = false;
}

void gotoMm(double mm) {
  if (!positionArmed || !phaseAligned || currentMresCode != 0) {
    Serial.println("# ERR,reason=not_homed (press h)");
    return;
  }
  abortRequested = unsafeFault = checkFault = false;
  const bool ok = travelTo(ustepsOf(mm), TRANSIT_RATE_U_S);
  Serial.printf("# AT,x_mm=%.6f,ok=%u\n", mmOf(positionU), ok);
  if (unsafeFault) {
    setEnergized(false);
    positionArmed = phaseAligned = false;
  }
}

// Proof on the hardware that the four MSCNT values the library misreads are read
// correctly: visits each one from P2 (at most 31 um away) and returns to P2.
void checkMscntReads() {
  if (!gatesOpen(false) || currentMresCode != 0) return;
  abortRequested = unsafeFault = checkFault = false;
  const uint16_t values[] = {102, 503, 645, 788};
  bool ok = travelTo(CFG_PARK_U, TRANSIT_RATE_U_S);
  for (const uint16_t v : values) {
    uint16_t m = 0;
    const bool moved =
        ok && travelTo(CFG_PARK_U + sigma * ((int32_t)v - (int32_t)CFG_MSCNT_P2), TRANSIT_RATE_U_S);
    const bool read = readMscnt(&m);
    ok = moved && read && m == v && expectedMscnt() == v;
    Serial.printf("# MSCNT_READ,expected=%u,read=%u,ok=%u\n", v, m, ok);
  }
  const bool back = travelTo(CFG_PARK_U, TRANSIT_RATE_U_S);
  Serial.printf("# MSCNT_CHECK,pass=%u,x_mm=%.6f\n", ok && back, mmOf(positionU));
}

// Warm-up shuttle, not part of the measurement.  It runs at 1/16 (3 mm/s is
// 76.8 kHz at 1/256, above the bench limit) between whole millimetres, which lie
// on the 1/16 grid of the phase-locked frame, so the strict MRES switch applies.
// MSCNT and DRV_STATUS are checked at rest after every leg.
constexpr double WARM_V_MM_S = 3.0;
constexpr double WARM_LO_MM = 15.0;
constexpr double WARM_HI_MM = 105.0;
constexpr uint8_t WARM_MRES_CODE = 4;
constexpr uint32_t WARM_REST_MS = 100;

bool warmLeg(int32_t targetU, uint32_t leg) {
  const bool arrived = travelTo(targetU, WARM_V_MM_S * USTEP_PER_MM) && waitMs(WARM_REST_MS);
  uint16_t m = 0;
  const bool read = readMscnt(&m);
  const uint32_t drv = readDrvStatus();
  if (driverStatusFault(drv)) unsafeFault = true;
  const bool ok = arrived && read && m == expectedMscnt() &&
                  ((drv >> 16) & 0x1FUL) == currentCs && !unsafeFault;
  Serial.printf("# WARM,leg=%lu,x_mm=%.6f,mscnt=%u,mscnt_expected=%u,drv=0x%08lX,"
                "energized_min=%.1f,ok=%u\n",
                (unsigned long)leg, mmOf(positionU), m, expectedMscnt(), (unsigned long)drv,
                energizedMin(), ok);
  return ok;
}

void runWarmup() {
  if (!gatesOpen(false)) return;
  abortRequested = unsafeFault = checkFault = false;
  warmStop = false;
  uint32_t chop = 0;
  uint32_t leg = 0;
  bool ok = currentMresCode == 0 && travelTo(CFG_PARK_U, TRANSIT_RATE_U_S) &&
            applyMres(WARM_MRES_CODE, &chop);
  Serial.printf("# WARM_START,v_mm_s=%.1f,lo_mm=%.1f,hi_mm=%.1f,mres=1/%u,ok=%u\n", WARM_V_MM_S,
                WARM_LO_MM, WARM_HI_MM, mresOf(currentMresCode), ok);
  warming = true;
  bool up = true;
  while (ok && !warmStop) {
    ok = warmLeg(ustepsOf(up ? WARM_HI_MM : WARM_LO_MM), ++leg);
    up = !up;
  }
  ok = ok && warmLeg(CFG_PARK_U, ++leg);
  warming = false;
  ok = ok && applyMres(0, &chop);
  // a leg cut short stops without a ramp: the frame is no longer trusted
  if (!ok) positionArmed = phaseAligned = false;
  if (unsafeFault) setEnergized(false);
  Serial.printf("# WARM_DONE,legs=%lu,ok=%u,aborted=%u,unsafe=%u,check_fault=%u,x_mm=%.6f,"
                "mres=1/%u,motor_energized=%u%s\n",
                (unsigned long)leg, ok, abortRequested, unsafeFault, checkFault, mmOf(positionU),
                mresOf(currentMresCode), energized, ok ? "" : ",press=h");
}

void printMenu() {
  Serial.println();
  Serial.println("--- MS1 motor layer in the stage ---");
  Serial.printf("driver=%u rmt=%u armed=%u aligned=%u x_mm=%.6f mres=1/%u cs=%u energized_min=%.1f"
                " isolation=%s quality=%s\n",
                driverReady, rmtReady, positionArmed, phaseAligned, mmOf(positionU),
                mresOf(currentMresCode), currentCs, energizedMin(), isolationName(),
                qualityNote[0] ? "set" : "unset");
  Serial.println("h  home, centre, align phase    r  run (real, gated)");
  Serial.println("d  home + align + dry run       g  home + align + real run");
  Serial.println("f  real run, warm-up overridden 1/2/3  go to 15/60/105 mm");
  Serial.println("w  warm-up shuttle 3 mm/s, w again stops    c  MSCNT read check");
  Serial.println("x  register readback  t  plan  s  status  0  release motor");
  Serial.println(":E <min>  :I active|passive  :Q <signal quality note>   (Enter)");
  Serial.print("> ");
}

void handleLine(const char *line) {
  if (line[0] == 'E') {
    const long v = strtol(line + 1, nullptr, 10);
    if (energized && v >= 0 && v < 100000) energizedPriorMin = (uint32_t)v;
    printEnergized();
  } else if (line[0] == 'I') {
    const char *p = line + 1;
    while (*p == ' ') ++p;
    isolationState = strncmp(p, "active", 6) == 0 ? 1 : strncmp(p, "passive", 7) == 0 ? 2 : 0;
    Serial.printf("# TABLE_STATE,isolation=%s\n", isolationName());
  } else if (line[0] == 'Q') {
    const char *p = line + 1;
    while (*p == ' ') ++p;
    size_t n = 0;
    for (; p[n] && n < sizeof(qualityNote) - 1; ++n) qualityNote[n] = (p[n] == '"') ? '\'' : p[n];
    qualityNote[n] = 0;
    Serial.printf("# SIGNAL_QUALITY,note=\"%s\"\n", qualityNote);
  } else {
    Serial.println("# ERR,reason=unknown_line_command");
  }
}

void setup() {
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, HIGH);
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(DIR_PIN, HIGH);
  pinMode(SW_NEG_PIN, INPUT_PULLUP);
  pinMode(SW_POS_PIN, INPUT_PULLUP);
  Serial.begin(921600);
  delay(300);
  Serial.printf("# BOOT,fw=ms1,config_sha256=%s,table_sha256=%s\n", CFG_HASH, CFG_TABLE_HASH);
  rmtReady = beginRmt();
  driverReady = configureDriver();
  Serial.printf("# READY,driver=%u,rmt=%u,energized=%u,segments=%u,planned_min=%.2f\n",
                driverReady, rmtReady, energized, CFG_SEG_COUNT, CFG_PLAN_DURATION_MS / 60000.0);
  printMenu();
}

void loop() {
  if (!Serial.available()) return;
  const int key = Serial.read();
  if (lineMode) {
    if (key == '\n' || key == '\r') {
      lineBuf[lineLen] = 0;
      lineMode = false;
      handleLine(lineBuf);
      printMenu();
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = (char)key;
    }
    return;
  }
  switch (key) {
    case ':':
      lineMode = true;
      lineLen = 0;
      return;
    case 'h':
      homeAndCentre();
      break;
    case 'g':
      warmOverride = false;
      if (homeAndCentre()) runSession(false);
      break;
    case 'd':
      if (homeAndCentre()) runSession(true);
      break;
    case 'r':
      warmOverride = false;
      runSession(false);
      break;
    case 'f':
      warmOverride = true;
      runSession(false);
      warmOverride = false;
      break;
    case '1':
      gotoMm(15.0);
      break;
    case '2':
      gotoMm(60.0);
      break;
    case '3':
      gotoMm(105.0);
      break;
    case 'c':
      checkMscntReads();
      break;
    case 'w':
      runWarmup();
      break;
    case 'x':
      if (running || currentMresCode != 0) Serial.println("# ERR,reason=only_at_rest_at_1/256");
      else driverReady = applyAndVerifyRegisters(true);
      break;
    case 't':
      Serial.printf("# PLAN,segments=%u,reads=%u,planned_ms=%lu,part1_ms=%lu,part2_ms=%lu,"
                    "watchdog_ms=%lu,dropped=%s,config_sha256=%s,table_sha256=%s\n",
                    CFG_SEG_COUNT, CFG_READ_COUNT, (unsigned long)CFG_PLAN_DURATION_MS,
                    (unsigned long)CFG_PLAN_PART1_MS, (unsigned long)CFG_PLAN_PART2_MS,
                    (unsigned long)CFG_WATCHDOG_MS, CFG_DROPPED, CFG_HASH, CFG_TABLE_HASH);
      break;
    case 's': {
      uint16_t m = 0;
      readMscnt(&m);
      Serial.printf("# STATUS,x_usteps=%ld,x_mm=%.6f,mres=1/%u,cs=%u,mscnt=%u,mscnt_expected=%u,"
                    "sigma=%d,drv=0x%08lX\n",
                    (long)positionU, mmOf(positionU), mresOf(currentMresCode), currentCs, m,
                    expectedMscnt(), sigma, (unsigned long)driver.DRV_STATUS());
      printEnergized();
      break;
    }
    case '0':
      setEnergized(false);
      positionArmed = phaseAligned = false;
      Serial.println("# MOTOR_RELEASED,coordinate_invalid=1,warmup_restarts=1");
      break;
    case '?':
      break;
    default:
      return;
  }
  printMenu();
}
