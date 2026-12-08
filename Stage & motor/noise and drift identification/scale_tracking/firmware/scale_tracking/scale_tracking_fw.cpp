/*
 * Scale-tracking campaign - ESP32-S3 + TMC2209 stage firmware.
 *
 * Runs a stored schedule of daily runs on its own: energize at the datum,
 * warm up (hold or run-in), measure the 15/105 mm slope in blocks on a fixed
 * time grid, park, de-energize. Outside a run the driver is always disabled.
 *
 * Base: E5 compensated validation v2 (the geometric sessions). Same pins, the
 * same 1/16, 2 mm/s, 40 mm/s^2, 400 mA run = hold, SpreadCycle, CoolStep off,
 * the same register writes and readback, the same RMT trapezoid, and the same
 * homing (motor-side switch first, fast approach + three slow touches,
 * opposite switch, soft limits 2 mm inside, park at 61.35 mm from below).
 *
 * Logging: every line goes into one fixed-size RAM ring (no heap growth after
 * boot) and is drained to the USB serial port without blocking. Each line is
 *     <wall_ms>,<boot>,<seq>,<TYPE>,<fields...>
 * When the ring is full the oldest lines are dropped, so memory never
 * overflows. The PC logger sends HELLO <boot> <last_seq> whenever it
 * (re)connects and the ESP32 re-sends everything it missed, as far back as
 * the ring reaches (2 MB in PSRAM ~ 3 weeks; 128 KB internal ~ 1 day).
 *
 * Motion never prints and never polls the driver UART: commands that arrive
 * during a move are queued (with their arrival time) and handled at rest.
 *
 * See ../../README.md for commands, line formats and the operator checklist.
 */

#include <Arduino.h>
#include <TMCStepper.h>
#include <Preferences.h>
#include <stdarg.h>
#include <strings.h>
#include "driver/rmt_tx.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_random.h"

// ------------------------------------------------------------- hardware (E5)
constexpr uint8_t STEP_PIN = 7;
constexpr uint8_t DIR_PIN = 8;
constexpr uint8_t EN_PIN = 9;                 // TMC ENN, active low
constexpr uint8_t UART_RX_PIN = 18;
constexpr uint8_t UART_TX_PIN = 17;
constexpr uint8_t SW_NEG_PIN = 10;            // motor side, homed first
constexpr uint8_t SW_POS_PIN = 11;
constexpr int SWITCH_ACTIVE_LEVEL = LOW;
constexpr uint8_t DRIVER_ADDRESS = 0;
constexpr float R_SENSE_OHM = 0.10F;
constexpr uint32_t DRIVER_BAUD = 115200;
constexpr uint16_t STEP_HIGH_US = 3;
constexpr uint32_t MAX_RMT_PERIOD_US = 30000;
constexpr uint32_t RMT_HZ = 1000000UL;
constexpr uint16_t RMT_CHUNK = 128;
constexpr uint8_t RMT_QUEUE_DEPTH = 4;
constexpr uint8_t RMT_RING = 6;
constexpr uint32_t RMT_DONE_TIMEOUT_MS = 30000;

// ------------------------------------------------- motion (geometric sessions)
constexpr double LEAD_MM = 2.0;
constexpr uint16_t STEPS_PER_REV = 200;
constexpr uint16_t MRES = 16;
constexpr uint8_t MRES_CODE = 4;               // CHOPCONF.MRES value for 1/16
constexpr double USTEP_PER_MM = (double)STEPS_PER_REV * MRES / LEAD_MM;  // 1600
constexpr uint16_t RUN_CURRENT_MA = 400;       // run = hold
constexpr double V_MM_S = 2.0;
constexpr double A_MM_S2 = 40.0;
constexpr uint32_t SETTLE_MS = 2000;
constexpr uint32_t RECORD_MS = 3000;
constexpr int32_t ELEC_CYCLE_U = 64;           // 4 full steps at 1/16
constexpr int32_t DATUM_U = 98160;             // 61.350 mm
constexpr int32_t APPROACH_U = 4800;           // 3.000 mm
constexpr int32_t RUNIN_LO_U = 32000;          // 20.000 mm
constexpr int32_t RUNIN_HI_U = 160000;         // 100.000 mm
constexpr int32_t END_MARGIN_U = 3200;         // soft limits 2 mm inside the switches
constexpr uint32_t MOTOR_ON_WAIT_MS = 60000;   // after energizing, before anything moves
constexpr uint32_t MOTOR_OFF_WAIT_MS = 60000;  // parked, before de-energizing

// One block. Every target is approached over 3 mm in its own direction, from
// target - dir * 3 mm. Targets and via points are multiples of 64 microsteps
// from the origin (the motor-side switch), as on the global maps.
struct StopDef {
  const char *id;
  int32_t target;
  int8_t dir;
  bool extra;                                  // only with EXTRA ON
};
constexpr StopDef STOPS[] = {
  {"S1", 24000, +1, false},     // 15 mm up,   via 12
  {"X40U", 64000, +1, true},    // 40 mm up,   via 37
  {"X80U", 128000, +1, true},   // 80 mm up,   via 77
  {"S2", 168000, +1, false},    // 105 mm up,  via 102
  {"S3", 168000, -1, false},    // 105 mm down, via 108
  {"X80D", 128000, -1, true},   // 80 mm down, via 83
  {"X40D", 64000, -1, true},    // 40 mm down, via 43
  {"S4", 24000, -1, false},     // 15 mm down, via 18
  {"S5", 24000, +1, false},     // 15 mm up,   via 12 (repeat of S1: linear drift)
};
constexpr size_t STOP_COUNT = sizeof(STOPS) / sizeof(STOPS[0]);

constexpr bool stopsOnGrid() {
  for (size_t i = 0; i < STOP_COUNT; ++i) {
    if (STOPS[i].target % ELEC_CYCLE_U != 0) return false;
    if ((STOPS[i].target - STOPS[i].dir * APPROACH_U) % ELEC_CYCLE_U != 0) return false;
  }
  return true;
}
static_assert(stopsOnGrid(), "targets and via points must be multiples of 64 microsteps");
static_assert(RUNIN_LO_U % ELEC_CYCLE_U == 0 && RUNIN_HI_U % ELEC_CYCLE_U == 0,
              "run-in ends must be on the electrical grid");
static_assert(DATUM_U % MRES == 0, "datum must be on a full step");

// ------------------------------------------------------------- homing (E5)
constexpr double HOME_SEEK_MM_S = 2.0;
constexpr double HOME_SLOW_MM_S = 0.15;
constexpr double HOME_BACKOFF_MM = 2.0;
constexpr uint8_t HOME_TOUCHES = 3;
constexpr double HOME_TOL_MM = 0.02;
constexpr double HOME_MAX_TRAVEL_MM = 200.0;
constexpr uint32_t HOME_CHUNK = 16;

// ------------------------------------------------------ schedule, time, log
constexpr uint8_t MAX_RUNS = 8;
constexpr uint16_t MIN_BLOCK_EVERY_MIN = 4;    // a block takes about 3 min
constexpr uint16_t MAX_RUN_MIN = 1380;         // warm-up + measure, 23 h
constexpr int64_t START_GRACE_MS = 60000;      // a run may start up to 60 s late
constexpr int64_t STAT_ON_MS = 60000;
constexpr int64_t STAT_OFF_MS = 600000;
constexpr int64_t TIME_STALE_MS = 3LL * 3600 * 1000;
constexpr uint32_t LOG_RING_PSRAM = 2UL * 1024 * 1024;   // powers of two only
constexpr uint32_t LOG_RING_INTERNAL = 128UL * 1024;
constexpr uint32_t LOG_RING_MIN = 32UL * 1024;
constexpr size_t LOG_LINE_MAX = 320;
constexpr uint32_t NVS_SCHEMA = 1;
constexpr const char *FW_NAME = "scale_tracking_v1";

// The run sequence nests service() calls inside motion and dwell loops.
SET_LOOP_TASK_STACK_SIZE(16 * 1024);

// ------------------------------------------------------------------- globals
HardwareSerial TmcSerial(1);
TMC2209Stepper driver(&TmcSerial, R_SENSE_OHM, DRIVER_ADDRESS);
Preferences prefs;
rmt_channel_handle_t rmtChannel = nullptr;
rmt_encoder_handle_t rmtEncoder = nullptr;
rmt_symbol_word_t rmtBuffers[RMT_RING][RMT_CHUNK];
size_t rmtBufferIndex = 0;

enum State : uint8_t { ST_IDLE_OFF, ST_HOMING, ST_WARMUP, ST_MEASURE, ST_PARKED_ON, ST_FAULT };
const char *const STATE_NAMES[] = {"IDLE_OFF", "HOMING", "WARMUP", "MEASURE", "PARKED_ON", "FAULT"};
State state = ST_IDLE_OFF;

enum WarmMode : uint8_t { WM_HOLD = 0, WM_RUNIN = 1 };
struct RunCfg {
  uint8_t used;
  uint8_t id;
  uint8_t mode;               // WarmMode
  uint8_t reserved;
  uint16_t startMin;          // local minutes after midnight
  uint16_t warmupMin;
  uint16_t warmupEvery;       // 0 = no blocks during warm-up
  uint16_t measureMin;
  uint16_t blockEvery;
  uint16_t reserved2;
};
struct Campaign {
  int32_t firstDay;           // local days since 1970-01-01
  uint16_t nDays;
  uint8_t set;
  uint8_t reserved;
};
RunCfg runs[MAX_RUNS];
Campaign camp = {0, 0, 0, 0};
bool armed = false;
bool extraPoints = false;
int64_t handledStart[MAX_RUNS];   // last occurrence (epoch ms) acted on, per slot
bool campaignEndLogged = false;

// time
bool timeValid = false;
int64_t anchorEpochMs = 0, anchorMonoMs = 0, lastSyncMono = 0;
int64_t firstValidEpochMs = 0, armedAtEpochMs = 0;
int16_t utcOffsetMin = 60;
bool tzDirty = false;
int64_t nextStaleLogMono = 0;

// position and driver
int32_t positionU = DATUM_U;    // microsteps from the motor-side switch
int32_t softMinU = END_MARGIN_U, softMaxU = 0;
bool coordsValid = false;       // homed in this boot (moves allowed)
bool positionValid = false;     // coordinate trusted for a run (spec section 3)
bool parkedFromBelow = false;
bool motorEnabled = false;
bool driverReady = false, rmtReady = false;
uint8_t irunValue = 0;
bool mscntRefValid = false;
int8_t mscntSign = 0;           // MSCNT change per microstep: +16 or -16
uint16_t mscntRef = 0;          // MSCNT expected at DATUM_U
uint16_t lastMscnt = 0;
int mscntAtOff = -1;
bool otpwFlag = false, csWarnFlag = false;
uint8_t lastCsWarned = 0;
bool switchOffWarned = false;

// motion and faults
bool motionActive = false;
bool unsafeFlag = false;
char unsafeReason[40] = "";
bool faultActive = false;
char faultReason[40] = "";
volatile bool abortRequested = false;

// runs
bool runActive = false;
uint8_t curRunId = 0;
int curBlockNo = -1;
bool quietWindow = false;
int64_t nextStatMono = 0;
uint32_t runCounter = 0;
int64_t busyFromEpoch = INT64_MAX, busyToEpoch = INT64_MIN;   // last run or HOME, for RUN_SKIPPED

// log ring (positions are byte counters; index = pos & ringMask)
char *ringBuf = nullptr;
uint32_t ringSize = 0, ringMask = 0;
uint64_t ringHead = 0, ringTail = 0, ringDrain = 0;
uint32_t ringLines = 0, droppedLines = 0, lostUnsent = 0, lostReported = 0;
bool drainMidLine = false, needNewline = false;
bool rewindPending = false, controlPending = false;
char controlLine[200];
uint32_t seqNo = 0;
uint32_t bootNo = 0;
uint32_t bootTag = 0;           // random per boot: a reflashed board cannot pass for the old one
bool psramUsed = false;

// serial input
constexpr uint8_t CMDQ = 8;
struct PendingCmd {
  char text[200];
  int64_t mono;
};
PendingCmd cmdQueue[CMDQ];
uint8_t cmdHead = 0, cmdCount = 0;
uint32_t cmdDropped = 0, cmdDroppedReported = 0;
char rxLine[200];
uint16_t rxLen = 0;
bool rxOverflow = false;

enum SvcMode : uint8_t { SVC_IDLE, SVC_BUSY, SVC_QUIET };

// forward declarations
void logLine(const char *type, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
void logEv(const char *name);
void logEv(const char *name, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
void service(SvcMode mode);
void enterFault(const char *reason, const char *detail);
void setState(State s);

// ======================================================================= time
static inline int64_t monoMs() { return esp_timer_get_time() / 1000; }
int64_t wallAtMono(int64_t m) { return timeValid ? anchorEpochMs + (m - anchorMonoMs) : -m; }
int64_t wallMs() { return wallAtMono(monoMs()); }

static inline int64_t floorDiv(int64_t a, int64_t b) {
  int64_t q = a / b;
  if ((a % b != 0) && ((a < 0) != (b < 0))) --q;
  return q;
}

int32_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= m <= 2 ? 1 : 0;
  const int era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned mp = m > 2 ? m - 3 : m + 9;
  const unsigned doy = (153 * mp + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + (int32_t)doe - 719468;
}

void civilFromDays(int32_t z, int *y, unsigned *m, unsigned *d) {
  z += 719468;
  const int32_t era = (z >= 0 ? z : z - 146096) / 146097;
  const unsigned doe = (unsigned)(z - era * 146097);
  const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  const unsigned mp = (5 * doy + 2) / 153;
  *d = doy - (153 * mp + 2) / 5 + 1;
  *m = mp < 10 ? mp + 3 : mp - 9;
  *y = (int)yoe + era * 400 + (*m <= 2 ? 1 : 0);
}

int64_t localMsOf(int64_t epochMs) { return epochMs + (int64_t)utcOffsetMin * 60000; }
int32_t localDayOf(int64_t epochMs) { return (int32_t)floorDiv(localMsOf(epochMs), 86400000LL); }
int64_t occurrenceStart(int32_t day, uint16_t startMin) {
  return (int64_t)day * 86400000LL + (int64_t)startMin * 60000 - (int64_t)utcOffsetMin * 60000;
}

void fmtDate(char *out, size_t n, int32_t day) {
  int y;
  unsigned m, d;
  civilFromDays(day, &y, &m, &d);
  snprintf(out, n, "%04d-%02u-%02u", y, m, d);
}

void fmtLocal(char *out, size_t n, int64_t epochMs) {
  if (epochMs < 0) {
    snprintf(out, n, "boot+%llds", (long long)(-epochMs / 1000));
    return;
  }
  const int64_t lm = localMsOf(epochMs);
  const int32_t day = (int32_t)floorDiv(lm, 86400000LL);
  const int64_t ms = lm - (int64_t)day * 86400000LL;
  int y;
  unsigned mo, d;
  civilFromDays(day, &y, &mo, &d);
  const int off = utcOffsetMin < 0 ? -utcOffsetMin : utcOffsetMin;
  snprintf(out, n, "%04d-%02u-%02uT%02d:%02d:%02d%c%02d:%02d", y, mo, d,
           (int)(ms / 3600000), (int)((ms / 60000) % 60), (int)((ms / 1000) % 60),
           utcOffsetMin < 0 ? '-' : '+', off / 60, off % 60);
}

void fmtHHMM(char *out, size_t n, uint32_t minutes) {
  minutes %= 1440;
  snprintf(out, n, "%02lu:%02lu", (unsigned long)(minutes / 60), (unsigned long)(minutes % 60));
}

// =================================================================== log ring
bool ringInit() {
  uint32_t size = 0;
  if (psramFound()) {
    ringBuf = (char *)ps_malloc(LOG_RING_PSRAM);
    if (ringBuf) {
      size = LOG_RING_PSRAM;
      psramUsed = true;
    }
  }
  for (uint32_t s = LOG_RING_INTERNAL; !ringBuf && s >= LOG_RING_MIN; s >>= 1) {
    if (heap_caps_get_largest_free_block(MALLOC_CAP_8BIT) < s + 48 * 1024) continue;
    ringBuf = (char *)malloc(s);
    if (ringBuf) size = s;
  }
  if (!ringBuf) return false;
  ringSize = size;
  ringMask = size - 1;
  return true;
}

void ringAppend(const char *s, uint32_t len) {
  if (!ringBuf || !len || len > ringSize / 4) return;
  while (ringHead + len - ringTail > ringSize) {
    const uint64_t lineStart = ringTail;
    while (ringTail < ringHead) {
      const char c = ringBuf[ringTail & ringMask];
      ++ringTail;
      if (c == '\n') break;
    }
    if (ringLines) --ringLines;
    ++droppedLines;
    if (ringDrain < ringTail) {
      if (ringDrain > lineStart) needNewline = true;   // that line was half sent
      else ++lostUnsent;                               // never sent at all
      ringDrain = ringTail;
      drainMidLine = false;
    }
  }
  for (uint32_t i = 0; i < len; ++i) ringBuf[(ringHead + i) & ringMask] = s[i];
  ringHead += len;
  ++ringLines;
}

// seq of the line that starts at pos ("<wall>,<boot>,<seq>,...")
bool lineSeqAt(uint64_t pos, uint32_t *seq) {
  uint8_t commas = 0;
  uint32_t v = 0;
  bool digits = false;
  for (uint64_t p = pos; p < ringHead && p < pos + 48; ++p) {
    const char c = ringBuf[p & ringMask];
    if (c == '\n') return false;
    if (commas == 2) {
      if (c >= '0' && c <= '9') {
        v = v * 10 + (uint32_t)(c - '0');
        digits = true;
      } else {
        if (c == ',' && digits) {
          *seq = v;
          return true;
        }
        return false;
      }
    } else if (c == ',') {
      ++commas;
    }
  }
  return false;
}

uint64_t nextLineStart(uint64_t pos) {
  while (pos < ringHead && ringBuf[pos & ringMask] != '\n') ++pos;
  return pos < ringHead ? pos + 1 : ringHead;
}

// HELLO <boot> <last_seq> [tag]: re-send from last_seq + 1 (same boot) or
// from the oldest line kept (any other boot, or no arguments).
uint32_t rewindWant = 1;

uint64_t findLineFrom(uint32_t want, uint32_t *fromSeq, uint32_t *oldestSeq) {
  uint32_t s = 0;
  bool first = true;
  *fromSeq = seqNo + 1;
  *oldestSeq = 0;
  for (uint64_t p = ringTail; p < ringHead; p = nextLineStart(p)) {
    if (!lineSeqAt(p, &s)) continue;
    if (first) {
      *oldestSeq = s;
      first = false;
    }
    if (s >= want) {
      *fromSeq = s;
      return p;
    }
  }
  return ringHead;
}

void handleHello(bool hasArgs, uint32_t peerBoot, uint32_t peerSeq, bool hasTag, uint32_t peerTag) {
  if (!ringBuf) return;
  const bool sameBoot = hasArgs && peerBoot == bootNo && peerSeq <= seqNo && (!hasTag || peerTag == bootTag);
  rewindWant = sameBoot ? peerSeq + 1 : 1;
  rewindPending = true;                            // applied at the next line boundary
}

// Non-blocking: writes only what the serial driver can take right now.
void drainLog(uint32_t budget) {
  if (!ringBuf) return;
  if (needNewline) {
    if (Serial.availableForWrite() < 1) return;
    Serial.write('\n');
    needNewline = false;
    drainMidLine = false;
  }
  if (!drainMidLine && rewindPending) {
    uint32_t from = 0, oldest = 0;
    ringDrain = findLineFrom(rewindWant, &from, &oldest);
    rewindPending = false;
    snprintf(controlLine, sizeof(controlLine),
             "#REPLAY,boot=%lu,tag=%08lX,from=%lu,requested=%lu,oldest=%lu,newest=%lu,ring_bytes=%lu,"
             "ring_lines=%lu\n",
             (unsigned long)bootNo, (unsigned long)bootTag, (unsigned long)from,
             (unsigned long)rewindWant, (unsigned long)oldest, (unsigned long)seqNo,
             (unsigned long)ringSize, (unsigned long)ringLines);
    controlPending = true;
  }
  if (!drainMidLine && controlPending) {
    const size_t len = strlen(controlLine);
    if (Serial.availableForWrite() < (int)len) return;
    Serial.write((const uint8_t *)controlLine, len);
    controlPending = false;
  }
  while (ringDrain < ringHead && budget > 0) {
    const int room = Serial.availableForWrite();
    if (room <= 0) break;
    uint64_t end = ringDrain;
    while (end < ringHead && ringBuf[end & ringMask] != '\n') ++end;
    if (end >= ringHead) break;
    const uint32_t rest = (uint32_t)(end - ringDrain + 1);
    uint32_t chunk = rest < (uint32_t)room ? rest : (uint32_t)room;
    if (chunk > budget) chunk = budget;
    const uint32_t start = (uint32_t)(ringDrain & ringMask);
    const uint32_t first = chunk < ringSize - start ? chunk : ringSize - start;
    size_t written = Serial.write((const uint8_t *)ringBuf + start, first);
    if (written == first && chunk > first)
      written += Serial.write((const uint8_t *)ringBuf, chunk - first);
    if (!written) break;
    ringDrain += written;
    drainMidLine = written < rest;
    budget = budget > written ? budget - (uint32_t)written : 0;
    if (drainMidLine) break;
  }
}

void logLine(const char *type, const char *fmt, ...) {
  char line[LOG_LINE_MAX + 2];
  int n = snprintf(line, sizeof(line), "%lld,%lu,%lu,%s,", (long long)wallMs(),
                   (unsigned long)bootNo, (unsigned long)(++seqNo), type);
  if (n < 0) return;
  if (n >= (int)LOG_LINE_MAX) n = (int)LOG_LINE_MAX - 1;
  va_list ap;
  va_start(ap, fmt);
  const int m = vsnprintf(line + n, LOG_LINE_MAX - (size_t)n, fmt, ap);
  va_end(ap);
  if (m > 0) n += m < (int)LOG_LINE_MAX - n - 1 ? m : (int)LOG_LINE_MAX - n - 1;
  for (int i = 0; i < n; ++i)
    if (line[i] == '\n' || line[i] == '\r') line[i] = ' ';
  line[n++] = '\n';
  if (ringBuf) ringAppend(line, (uint32_t)n);
  else if (Serial.availableForWrite() >= n) Serial.write((const uint8_t *)line, (size_t)n);
}

void logEv(const char *name) { logLine("EV", "%s", name); }

void logEv(const char *name, const char *fmt, ...) {
  char payload[LOG_LINE_MAX];
  int n = snprintf(payload, sizeof(payload), "%s", name);
  if (fmt && *fmt && n > 0 && n < (int)sizeof(payload) - 2) {
    payload[n++] = ',';
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(payload + n, sizeof(payload) - (size_t)n, fmt, ap);
    va_end(ap);
  }
  logLine("EV", "%s", payload);
}

// ============================================================== serial input
void enqueueCmd(const char *line) {
  char head[12];
  size_t i = 0;
  while (line[i] && line[i] != ' ' && line[i] != '\t' && i < sizeof(head) - 1) {
    head[i] = (char)toupper((unsigned char)line[i]);
    ++i;
  }
  head[i] = 0;
  if (!strcmp(head, "ABORT")) abortRequested = true;   // acted on even during motion
  if (cmdCount >= CMDQ) {
    ++cmdDropped;
    return;
  }
  PendingCmd &c = cmdQueue[(cmdHead + cmdCount) % CMDQ];
  strncpy(c.text, line, sizeof(c.text) - 1);
  c.text[sizeof(c.text) - 1] = 0;
  c.mono = monoMs();
  ++cmdCount;
}

void readSerial() {
  int budget = 512;
  while (budget-- > 0 && Serial.available() > 0) {
    const int c = Serial.read();
    if (c < 0) break;
    if (c == 3) {                                  // Ctrl+C
      abortRequested = true;
      enqueueCmd("ABORT (ctrl-c)");
      continue;
    }
    if (c == '\r' || c == '\n') {
      if (rxLen && !rxOverflow) {
        rxLine[rxLen] = 0;
        enqueueCmd(rxLine);
      }
      rxLen = 0;
      rxOverflow = false;
      continue;
    }
    if (rxLen < sizeof(rxLine) - 1) rxLine[rxLen++] = (char)c;
    else rxOverflow = true;
  }
}

// =================================================================== NVS
void defaultSchedule() {
  memset(runs, 0, sizeof(runs));
  runs[0] = {1, 1, WM_HOLD, 0, 3 * 60, 120, 15, 390, 15, 0};   // RUN 1 03:00 120 HOLD 15 390 15
  camp = {0, 0, 0, 0};                                          // default fixed at ARM
}

void saveSchedule() {
  prefs.putBytes("runs", runs, sizeof(runs));
  prefs.putBytes("camp", &camp, sizeof(camp));
}

void saveArmed() { prefs.putBool("armed", armed); }

bool runCfgValid(const RunCfg &r) {
  if (!r.used) return true;
  if (r.id < 1 || r.id > MAX_RUNS || r.startMin >= 1440 || r.mode > WM_RUNIN) return false;
  if ((uint32_t)r.warmupMin + r.measureMin == 0 || (uint32_t)r.warmupMin + r.measureMin > MAX_RUN_MIN)
    return false;
  if (r.warmupEvery && r.warmupEvery < MIN_BLOCK_EVERY_MIN) return false;
  if (r.blockEvery && r.blockEvery < MIN_BLOCK_EVERY_MIN) return false;
  return true;
}

void loadNvs() {
  prefs.begin("scaletrk", false);
  bool ok = prefs.getUInt("schema", 0) == NVS_SCHEMA &&
            prefs.getBytes("runs", runs, sizeof(runs)) == sizeof(runs) &&
            prefs.getBytes("camp", &camp, sizeof(camp)) == sizeof(camp);
  for (uint8_t i = 0; ok && i < MAX_RUNS; ++i) ok = runCfgValid(runs[i]);
  if (!ok) {
    defaultSchedule();
    saveSchedule();
    prefs.putUInt("schema", NVS_SCHEMA);
    prefs.putBool("armed", false);
    prefs.putBool("extra", false);
  }
  armed = prefs.getBool("armed", false);
  extraPoints = prefs.getBool("extra", false);
  utcOffsetMin = prefs.getShort("tz", 60);
  bootNo = prefs.getUInt("boot", 0) + 1;
  prefs.putUInt("boot", bootNo);
  runCounter = prefs.getUInt("runs_done", 0);
  for (uint8_t i = 0; i < MAX_RUNS; ++i) handledStart[i] = INT64_MIN;
}

// ================================================================ driver UART
uint32_t readDrvStatus() {
  const uint32_t a = driver.DRV_STATUS(), b = driver.DRV_STATUS();
  if (a == b) return a;
  const uint32_t c = driver.DRV_STATUS();
  return c == a ? a : b;
}

uint16_t readMscnt() {
  const uint16_t a = (uint16_t)driver.MSCNT(), b = (uint16_t)driver.MSCNT();
  uint16_t v = b;
  if (a != b) {
    const uint16_t c = (uint16_t)driver.MSCNT();
    v = c == a ? a : b;
  }
  lastMscnt = v;
  return v;
}

uint8_t readGstat() {
  const uint8_t a = driver.GSTAT() & 0x07, b = driver.GSTAT() & 0x07;
  if (a == b) return a;
  const uint8_t c = driver.GSTAT() & 0x07;
  return c == a ? a : b;
}

void clearGstat() { driver.GSTAT(0x07); }

// The E5 register set, without touching EN (the caller decides on/off).
bool writeDriverConfig(const char *why) {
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
  driver.semin(0);
  driver.TCOOLTHRS(0);
  driver.pwm_autoscale(false);
  constexpr uint32_t mask = 0x0F000000UL;
  driver.CHOPCONF((driver.CHOPCONF() & ~mask) | ((uint32_t)MRES_CODE << 24));
  const uint32_t gconf = driver.GCONF();
  const uint32_t chop = driver.CHOPCONF();
  const uint32_t status = readDrvStatus();
  irunValue = driver.irun();
  const bool readback = (gconf & (1UL << 2)) && !(status & (1UL << 30)) &&
                        !(chop & (1UL << 28)) && (((chop & mask) >> 24) == MRES_CODE) &&
                        driver.ihold() == driver.irun();
  logEv("DRIVER_CONFIG",
        "why=%s,gconf=0x%08lX,chopconf=0x%08lX,drv_status=0x%08lX,mres=%u,irun=%u,ihold=%u,"
        "spreadcycle=%u,intpol=%u,readback_ok=%u",
        why, (unsigned long)gconf, (unsigned long)chop, (unsigned long)status, MRES,
        (unsigned)driver.irun(), (unsigned)driver.ihold(), (unsigned)((gconf >> 2) & 1),
        (unsigned)((chop >> 28) & 1), (unsigned)readback);
  return readback;
}

bool driverInit() {
  TmcSerial.begin(DRIVER_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  delay(100);
  driver.begin();
  uint8_t connection = 2;
  for (uint8_t attempt = 0; attempt < 5 && connection; ++attempt) {
    connection = driver.test_connection();
    if (connection) delay(50);
  }
  if (connection) {
    logEv("DRIVER_CONFIG", "why=boot,uart_ok=0,test_connection=%u", (unsigned)connection);
    return false;
  }
  const bool ok = writeDriverConfig("boot");
  clearGstat();                                  // the power-on reset flag
  return ok;
}

// ============================================================ MSCNT bookkeeping
int expectedMscnt(int32_t pos) {
  int64_t v = (int64_t)mscntRef + (int64_t)mscntSign * 16 * (int64_t)(pos - DATUM_U);
  v %= 1024;
  if (v < 0) v += 1024;
  return (int)v;
}

bool mscntMatches(uint16_t m, int32_t pos) {
  return !mscntRefValid || (int)m == expectedMscnt(pos);
}

int mscntError(uint16_t m, int32_t pos) {
  int d = (int)m - expectedMscnt(pos);
  d = ((d + 512) % 1024 + 1024) % 1024 - 512;
  return d;
}

void rereferenceMscnt(uint16_t m) {
  if (!mscntSign) return;
  int64_t v = (int64_t)m - (int64_t)mscntSign * 16 * (int64_t)(positionU - DATUM_U);
  v %= 1024;
  if (v < 0) v += 1024;
  mscntRef = (uint16_t)v;
  mscntRefValid = true;
}

// GSTAT reset / uv_cp: rewrite the config. During motion -> FAULT.
void handleGstat(uint8_t g, bool afterMotion) {
  if (!(g & 0x07)) return;
  if (g & 0x02) {                                 // drv_err: driver shut down
    clearGstat();
    enterFault("drv_err", afterMotion ? "after_move" : "at_rest");
    return;
  }
  const uint16_t before = lastMscnt;
  const bool cfgOk = writeDriverConfig("driver_reset");
  clearGstat();
  const uint16_t after = readMscnt();
  const char *during = afterMotion ? "motion" : (motorEnabled ? "standstill" : "off");
  logEv("DRIVER_RESET", "gstat=%u,reset=%u,uv_cp=%u,during=%s,mscnt_before=%u,mscnt_after=%u,config_ok=%u",
        (unsigned)g, (unsigned)(g & 1), (unsigned)((g >> 2) & 1), during, (unsigned)before,
        (unsigned)after, (unsigned)cfgOk);
  if (afterMotion) {
    enterFault("driver_reset_during_motion", "");
    return;
  }
  if (!cfgOk) {
    enterFault("config_readback", "after_driver_reset");
    return;
  }
  if (motorEnabled) {
    rereferenceMscnt(after);                       // spec: log and continue
  } else if (positionValid && mscntRefValid && !mscntMatches(after, positionU)) {
    positionValid = false;                         // field moved while off: rehome
    logEv("POSITION_INVALID", "reason=mscnt_changed_while_off,mscnt=%u,expected=%d",
          (unsigned)after, expectedMscnt(positionU));
  }
}

bool driverRestCheck(bool afterMotion) {
  if (faultActive) return false;
  const uint8_t g = readGstat();
  if (g) handleGstat(g, afterMotion);
  return !faultActive;
}

void checkDrvStatus(uint32_t drv) {
  if (drv & 0x02UL) {
    enterFault("overtemperature", "ot");
    return;
  }
  if (drv & 0x3CUL) {
    char d[16];
    snprintf(d, sizeof(d), "0x%08lX", (unsigned long)drv);
    enterFault("short_circuit", d);
    return;
  }
  const bool otpw = drv & 0x01UL;
  if (otpw != otpwFlag) {
    otpwFlag = otpw;
    logEv(otpw ? "WARN_TEMP" : "WARN_TEMP_CLEARED", "drv_status=0x%08lX", (unsigned long)drv);
  }
  if (motorEnabled) {
    const uint8_t cs = (uint8_t)((drv >> 16) & 0x1F);
    const bool bad = cs != irunValue;
    if (bad != csWarnFlag || (bad && cs != lastCsWarned)) {
      csWarnFlag = bad;
      lastCsWarned = cs;
      if (bad) logEv("WARN_CURRENT", "cs_actual=%u,expected=%u", (unsigned)cs, (unsigned)irunValue);
      else logEv("CURRENT_OK", "cs_actual=%u", (unsigned)cs);
    }
  }
}

// =========================================================== state and faults
void setState(State s) {
  if (s == state) return;
  logEv("STATE", "from=%s,to=%s", STATE_NAMES[state], STATE_NAMES[s]);
  state = s;
}

void enterFault(const char *reason, const char *detail) {
  const bool wasEnabled = motorEnabled;
  digitalWrite(EN_PIN, HIGH);
  motorEnabled = false;
  if (faultActive) return;
  faultActive = true;
  positionValid = false;
  strncpy(faultReason, reason, sizeof(faultReason) - 1);
  faultReason[sizeof(faultReason) - 1] = 0;
  logEv("FAULT", "reason=%s,detail=%s,state=%s,step=%ld,run=%u,block=%d", reason,
        detail ? detail : "", STATE_NAMES[state], (long)positionU, (unsigned)curRunId, curBlockNo);
  if (wasEnabled) logEv("MOTOR_OFF", "reason=fault,step=%ld", (long)positionU);
  setState(ST_FAULT);
}

void raiseUnsafe(const char *reason) {
  if (!unsafeFlag) {
    unsafeFlag = true;
    strncpy(unsafeReason, reason, sizeof(unsafeReason) - 1);
    unsafeReason[sizeof(unsafeReason) - 1] = 0;
  }
  digitalWrite(EN_PIN, HIGH);                      // stop at once; the run is lost anyway
}

// ===================================================================== RMT
bool beginRmt() {
  rmt_tx_channel_config_t channel = {};
  channel.gpio_num = (gpio_num_t)STEP_PIN;
  channel.clk_src = RMT_CLK_SRC_DEFAULT;
  channel.resolution_hz = RMT_HZ;
  channel.mem_block_symbols = 64;
  channel.trans_queue_depth = RMT_QUEUE_DEPTH;
  channel.flags.invert_out = false;
  channel.flags.with_dma = false;
  if (rmt_new_tx_channel(&channel, &rmtChannel) != ESP_OK) return false;
  rmt_copy_encoder_config_t encoder = {};
  if (rmt_new_copy_encoder(&encoder, &rmtEncoder) != ESP_OK) return false;
  return rmt_enable(rmtChannel) == ESP_OK;
}

inline void makeRmtSymbol(rmt_symbol_word_t &symbol, uint32_t periodUs) {
  if (periodUs <= STEP_HIGH_US) periodUs = STEP_HIGH_US + 1;
  if (periodUs > MAX_RMT_PERIOD_US) periodUs = MAX_RMT_PERIOD_US;
  symbol.level0 = 1;
  symbol.duration0 = STEP_HIGH_US;
  symbol.level1 = 0;
  symbol.duration1 = (uint16_t)(periodUs - STEP_HIGH_US);   // <= 29997, fits 15 bits
}

bool lastDirPositive = true, directionKnown = false;
void setDirection(bool positive) {
  if (directionKnown && positive == lastDirPositive) return;
  digitalWrite(DIR_PIN, positive ? HIGH : LOW);
  delayMicroseconds(20);
  lastDirPositive = positive;
  directionKnown = true;
}

bool switchPressed(uint8_t pin) {
  if (digitalRead(pin) != SWITCH_ACTIVE_LEVEL) return false;
  delayMicroseconds(300);
  return digitalRead(pin) == SWITCH_ACTIVE_LEVEL;
}

bool switchAhead(bool positive) { return switchPressed(positive ? SW_POS_PIN : SW_NEG_PIN); }

// During motion: buffer serial input only (ABORT sets its flag), no prints,
// no driver UART.
inline void motionPoll() { readSerial(); }

enum MoveMode : uint8_t {
  MV_NORMAL,      // runs to the end; ABORT waits for it (spec: finish the motion)
  MV_STOPPABLE,   // run-in traverse: stopFn or ABORT starts a normal deceleration
  MV_SEEK         // homing: a switch ends it; ABORT ends it at once
};
typedef bool (*StopFn)();

// The E5 trapezoid (rate profile computed per 128-pulse chunk), plus a
// controlled stop for the run-in traverse.
uint32_t emitPulses(uint32_t pulses, bool positive, double vMmS, uint32_t chunk, MoveMode mode,
                    StopFn stopFn, bool *stoppedEarly) {
  if (stoppedEarly) *stoppedEarly = false;
  if (!pulses) return 0;
  setDirection(positive);
  const double vMax = vMmS * USTEP_PER_MM;
  const double accel = A_MM_S2 * USTEP_PER_MM;
  uint32_t nAccel = (uint32_t)(vMax * vMax / (2.0 * accel));
  if (2 * nAccel > pulses) nAccel = pulses / 2;
  uint32_t total = pulses;
  uint32_t decelStart = total - nAccel;
  uint32_t queued = 0;
  motionActive = true;
  while (queued < total) {
    motionPoll();
    if (mode == MV_SEEK && abortRequested) break;
    if (mode == MV_STOPPABLE && queued < decelStart && (abortRequested || (stopFn && stopFn()))) {
      const uint32_t need = queued < nAccel ? queued : nAccel;
      total = queued + need;
      decelStart = queued;
      if (stoppedEarly) *stoppedEarly = true;
      if (queued >= total) break;
    }
    if (switchAhead(positive)) {
      if (mode != MV_SEEK) raiseUnsafe("end_switch");
      break;
    }
    const uint32_t count = chunk < total - queued ? chunk : total - queued;
    const int32_t next = positionU + (positive ? (int32_t)count : -(int32_t)count);
    // As in E5: homing leaves the stage on the positive switch, outside the
    // soft window, so only a step that goes further out is a fault.
    if (mode != MV_SEEK && ((positive && next > softMaxU) || (!positive && next < softMinU))) {
      raiseUnsafe("soft_limit");
      break;
    }
    rmt_symbol_word_t *buffer = rmtBuffers[rmtBufferIndex];
    rmtBufferIndex = (rmtBufferIndex + 1) % RMT_RING;
    for (uint32_t k = 0; k < count; ++k) {
      const uint32_t i = queued + k;
      double rate;
      if (i >= decelStart) rate = sqrt(2.0 * accel * (double)(total - i));
      else if (i < nAccel) rate = sqrt(2.0 * accel * (double)(i + 1));
      else rate = vMax;
      if (rate < 1.0) rate = 1.0;
      makeRmtSymbol(buffer[k], (uint32_t)llround(1000000.0 / rate));
    }
    rmt_transmit_config_t tx = {};
    tx.loop_count = 0;
    if (rmt_transmit(rmtChannel, rmtEncoder, buffer, count * sizeof(rmt_symbol_word_t), &tx) != ESP_OK) {
      raiseUnsafe("rmt_transmit");
      break;
    }
    queued += count;
    positionU += positive ? (int32_t)count : -(int32_t)count;
  }
  if (rmt_tx_wait_all_done(rmtChannel, RMT_DONE_TIMEOUT_MS) != ESP_OK) raiseUnsafe("rmt_timeout");
  motionActive = false;
  return queued;
}

bool moveTo(int32_t targetU, MoveMode mode, StopFn stopFn, bool *stopped) {
  if (stopped) *stopped = false;
  if (!coordsValid || targetU < softMinU || targetU > softMaxU) {
    raiseUnsafe("target_out_of_range");
    return false;
  }
  const int32_t delta = targetU - positionU;
  if (!delta) return true;
  const bool positive = delta > 0;
  const uint32_t wanted = (uint32_t)(positive ? delta : -delta);
  bool early = false;
  const uint32_t emitted = emitPulses(wanted, positive, V_MM_S, RMT_CHUNK, mode, stopFn, &early);
  if (stopped) *stopped = early;
  parkedFromBelow = false;
  return !unsafeFlag && (early || emitted == wanted);
}

// A move with the GSTAT check before (at rest) and after (reset during the
// move -> FAULT, position invalid).
bool moveChecked(int32_t targetU, MoveMode mode = MV_NORMAL, StopFn stopFn = nullptr,
                 bool *stopped = nullptr) {
  if (faultActive) return false;
  if (!driverRestCheck(false)) return false;
  const bool ok = moveTo(targetU, mode, stopFn, stopped);
  if (unsafeFlag) {
    unsafeFlag = false;
    enterFault(unsafeReason, "during_move");
    return false;
  }
  driverRestCheck(true);
  return ok && !faultActive;
}

bool parkFromBelow() {
  if (!moveChecked(DATUM_U - APPROACH_U) || !moveChecked(DATUM_U)) return false;
  parkedFromBelow = true;
  return true;
}

bool parkIfNeeded() {
  if (positionU == DATUM_U && parkedFromBelow) return true;
  return parkFromBelow();
}

// ================================================================= energize
void energize(const char *reason) {
  if (motorEnabled) {
    logEv("MOTOR_ON", "reason=%s,already_on=1,mscnt=%u,step=%ld,mm=%.4f", reason,
          (unsigned)readMscnt(), (long)positionU, positionU / USTEP_PER_MM);
    return;
  }
  const uint8_t g = readGstat();
  if (g) handleGstat(g, false);
  if (faultActive) return;
  const uint16_t before = readMscnt();
  digitalWrite(EN_PIN, LOW);
  motorEnabled = true;
  delay(20);
  const uint16_t after = readMscnt();
  logEv("MOTOR_ON",
        "reason=%s,mscnt_before=%u,mscnt_after=%u,mscnt_at_off=%d,mscnt_expected=%d,step=%ld,mm=%.4f,"
        "pos_valid=%u",
        reason, (unsigned)before, (unsigned)after, mscntAtOff,
        mscntRefValid ? expectedMscnt(positionU) : -1, (long)positionU, positionU / USTEP_PER_MM,
        (unsigned)positionValid);
  csWarnFlag = false;
  nextStatMono = monoMs() + 1000;
}

void deenergize(const char *reason) {
  const uint16_t m = motorEnabled ? readMscnt() : lastMscnt;
  const bool was = motorEnabled;
  digitalWrite(EN_PIN, HIGH);
  motorEnabled = false;
  mscntAtOff = m;
  if (was)
    logEv("MOTOR_OFF", "reason=%s,mscnt=%u,step=%ld,mm=%.4f,pos_valid=%u", reason, (unsigned)m,
          (long)positionU, positionU / USTEP_PER_MM, (unsigned)positionValid);
  nextStatMono = monoMs() + 1000;
}

// =================================================================== homing
void jog(double mm, double vMmS) {
  const int32_t delta = (int32_t)llround(mm * USTEP_PER_MM);
  emitPulses((uint32_t)(delta >= 0 ? delta : -delta), delta >= 0, vMmS, HOME_CHUNK, MV_SEEK,
             nullptr, nullptr);
}

bool homeEnd(bool positive, int32_t *trigger) {
  const double sign = positive ? 1.0 : -1.0;
  if (switchAhead(positive)) jog(-sign * HOME_BACKOFF_MM, HOME_SLOW_MM_S);
  jog(sign * HOME_MAX_TRAVEL_MM, HOME_SEEK_MM_S);
  if (abortRequested || !switchAhead(positive)) return false;
  int32_t lo = 0, hi = 0;
  for (uint8_t touch = 0; touch < HOME_TOUCHES; ++touch) {
    jog(-sign * HOME_BACKOFF_MM, HOME_SLOW_MM_S);
    jog(sign * 3.0 * HOME_BACKOFF_MM, HOME_SLOW_MM_S);
    if (abortRequested || !switchAhead(positive)) return false;
    if (touch == 0 || positionU < lo) lo = positionU;
    if (touch == 0 || positionU > hi) hi = positionU;
  }
  const double spread = (hi - lo) / USTEP_PER_MM;
  logEv("HOME_END", "side=%s,spread_mm=%.4f", positive ? "pos" : "neg", spread);
  if (spread > HOME_TOL_MM) return false;
  *trigger = positive ? lo : hi;
  return true;
}

int32_t extremeTargetU(bool wantMax) {
  int32_t v = DATUM_U - APPROACH_U;
  auto take = [&](int32_t x) { v = wantMax ? (x > v ? x : v) : (x < v ? x : v); };
  take(DATUM_U);
  take(RUNIN_LO_U);
  take(RUNIN_HI_U);
  for (size_t i = 0; i < STOP_COUNT; ++i) {
    take(STOPS[i].target);
    take(STOPS[i].target - STOPS[i].dir * APPROACH_U);
  }
  return v;
}

// Home (both switches), set the coordinate, park at the datum from below.
// Leaves the driver energized; the caller de-energizes if it wants.
bool homeAndPark(const char *why) {
  setState(ST_HOMING);
  coordsValid = false;
  positionValid = false;
  mscntRefValid = false;
  if (!motorEnabled) energize(why);
  if (faultActive) return false;
  if (!driverRestCheck(false)) return false;
  int32_t negTrigger = 0, posTrigger = 0;
  if (!homeEnd(false, &negTrigger)) {
    logEv("HOME_FAIL", "side=neg,aborted=%u", (unsigned)abortRequested);
    return false;
  }
  if (!driverRestCheck(true)) return false;
  const int32_t rawNeg = positionU;
  const uint16_t mNeg = readMscnt();
  jog(HOME_BACKOFF_MM, HOME_SLOW_MM_S);
  if (!homeEnd(true, &posTrigger)) {
    logEv("HOME_FAIL", "side=pos,aborted=%u", (unsigned)abortRequested);
    return false;
  }
  if (!driverRestCheck(true)) return false;
  const int32_t rawPos = positionU;
  const uint16_t mPos = readMscnt();
  positionU -= negTrigger;
  const int32_t travel = posTrigger - negTrigger;
  softMinU = END_MARGIN_U;
  softMaxU = travel - END_MARGIN_U;
  logEv("HOMED", "travel_mm=%.4f,soft_mm=%.3f..%.3f,neg_MSCNT=%u,pos_MSCNT=%u",
        travel / USTEP_PER_MM, softMinU / USTEP_PER_MM, softMaxU / USTEP_PER_MM, (unsigned)mNeg,
        (unsigned)mPos);
  if (extremeTargetU(true) > softMaxU || extremeTargetU(false) < softMinU) {
    logEv("HOME_FAIL", "reason=travel_short_for_targets,travel_mm=%.4f", travel / USTEP_PER_MM);
    return false;
  }
  coordsValid = true;
  if (!parkFromBelow()) return false;
  const uint16_t mDatum = readMscnt();
  // MSCNT moves by 16 per 1/16 pulse; find its sign from the three readings.
  const int32_t posNeg = rawNeg - negTrigger, posPos = rawPos - negTrigger;
  int matches = 0;
  for (int s = -1; s <= 1; s += 2) {
    int64_t a = ((int64_t)mNeg + (int64_t)s * 16 * (DATUM_U - posNeg)) % 1024;
    int64_t b = ((int64_t)mPos + (int64_t)s * 16 * (DATUM_U - posPos)) % 1024;
    if (a < 0) a += 1024;
    if (b < 0) b += 1024;
    if (a == mDatum && b == mDatum) {
      mscntSign = (int8_t)s;
      ++matches;
    }
  }
  mscntRef = mDatum;
  mscntRefValid = matches == 1;
  if (!mscntRefValid) {
    mscntSign = 0;
    logEv("WARN_MSCNT", "reason=homing_inconsistent,neg=%u,pos=%u,datum=%u", (unsigned)mNeg,
          (unsigned)mPos, (unsigned)mDatum);
  }
  positionValid = true;
  logEv("PARKED", "x_usteps=%ld,x_mm=%.4f,MSCNT=%u,mscnt_sign=%d,why=%s", (long)positionU,
        positionU / USTEP_PER_MM, (unsigned)mDatum, (int)mscntSign, why);
  return true;
}

// ================================================================== dwelling
bool dwellUntil(int64_t untilMono, SvcMode mode) {
  while (monoMs() < untilMono) {
    service(mode);
    if (faultActive || abortRequested) return false;
    delay(1);
  }
  return true;
}

// ===================================================================== blocks
struct RunCtx {
  RunCfg cfg;
  int64_t tStart, tWarmEnd, tEnd;      // monotonic ms
  int32_t day;                         // local day of the scheduled start
  bool scheduled;
  int64_t lastSlot;
  uint16_t blocksDone, blocksSkipped;
};

void logStop(const RunCtx &r, const StopDef &st, uint16_t m, int64_t settleStart, int64_t recStart,
             int64_t recEnd, char phase, uint32_t drv) {
  char date[12];
  fmtDate(date, sizeof(date), r.day);
  char err[8] = "";
  if (mscntRefValid) snprintf(err, sizeof(err), "%d", mscntError(m, positionU));
  logLine("STOP", "%d,%u,%s,%.3f,%s,%ld,%u,%lld,%lld,%lld,%s,%c,%s,0x%08lX", curBlockNo,
          (unsigned)r.cfg.id, st.id, st.target / USTEP_PER_MM, st.dir > 0 ? "up" : "down",
          (long)positionU, (unsigned)m, (long long)wallAtMono(settleStart),
          (long long)wallAtMono(recStart), (long long)wallAtMono(recEnd), date, phase, err,
          (unsigned long)drv);
}

bool runBlock(RunCtx &r, char phase, int64_t nominal) {
  const int64_t t0 = monoMs();
  curBlockNo = r.blocksDone;
  setState(phase == 'W' ? ST_WARMUP : ST_MEASURE);
  logEv("BLOCK_START", "run=%u,block=%d,phase=%c,nominal_ms=%lld,late_ms=%lld,step=%ld,extra=%u",
        (unsigned)r.cfg.id, curBlockNo, phase, (long long)wallAtMono(nominal),
        (long long)(t0 - nominal), (long)positionU, (unsigned)extraPoints);
  uint8_t done = 0;
  bool ok = true;
  for (size_t i = 0; i < STOP_COUNT; ++i) {
    const StopDef &st = STOPS[i];
    if (st.extra && !extraPoints) continue;
    if (abortRequested || faultActive) {
      ok = false;
      break;
    }
    const int32_t via = st.target - st.dir * APPROACH_U;
    if (!moveChecked(via) || !moveChecked(st.target)) {
      ok = false;
      break;
    }
    const int64_t arrive = monoMs();
    const uint16_t m = readMscnt();
    const uint32_t drv = readDrvStatus();
    checkDrvStatus(drv);
    if (faultActive) {
      ok = false;
      break;
    }
    quietWindow = false;
    if (!dwellUntil(arrive + SETTLE_MS, SVC_BUSY)) {
      ok = false;
      break;
    }
    const int64_t recStart = monoMs();
    quietWindow = true;
    const bool held = dwellUntil(arrive + SETTLE_MS + RECORD_MS, SVC_QUIET);
    quietWindow = false;
    const int64_t recEnd = monoMs();
    if (!held) {
      ok = false;
      break;
    }
    logStop(r, st, m, arrive, recStart, recEnd, phase, drv);
    if (mscntRefValid && mscntError(m, positionU) != 0)
      logEv("WARN_MSCNT", "stop=%s,mscnt=%u,expected=%d,error=%d", st.id, (unsigned)m,
            expectedMscnt(positionU), mscntError(m, positionU));
    ++done;
  }
  if (!faultActive) parkFromBelow();               // also after ABORT: finish, then park
  logEv("BLOCK_END", "run=%u,block=%d,ok=%u,stops=%u,dur_ms=%lld", (unsigned)r.cfg.id, curBlockNo,
        (unsigned)(ok && !faultActive), (unsigned)done, (long long)(monoMs() - t0));
  ++r.blocksDone;
  curBlockNo = -1;
  if (!faultActive) setState(phase == 'W' ? ST_WARMUP : ST_PARKED_ON);
  return ok && !faultActive;
}

// Next block slot after r.lastSlot. Warm-up slots: tStart + k * warmupEvery
// before the warm-up end. Measure slots: tStart + k * blockEvery from the
// warm-up end to the run end. All anchored to tStart.
bool nextSlot(const RunCtx &r, int64_t *slot, char *phase) {
  bool found = false;
  int64_t best = 0;
  char ph = 'M';
  const int64_t after = r.lastSlot;
  if (r.cfg.warmupEvery > 0 && r.tWarmEnd > r.tStart) {
    const int64_t iv = (int64_t)r.cfg.warmupEvery * 60000;
    const int64_t k = after < r.tStart ? 0 : (after - r.tStart) / iv + 1;
    const int64_t t = r.tStart + k * iv;
    if (t < r.tWarmEnd) {
      best = t;
      ph = 'W';
      found = true;
    }
  }
  if (r.cfg.blockEvery > 0 && r.tEnd > r.tWarmEnd) {
    const int64_t iv = (int64_t)r.cfg.blockEvery * 60000;
    const int64_t kMin = (r.tWarmEnd - r.tStart + iv - 1) / iv;
    int64_t k = after < r.tStart ? 0 : (after - r.tStart) / iv + 1;
    if (k < kMin) k = kMin;
    const int64_t t = r.tStart + k * iv;
    if (t < r.tEnd && (!found || t < best)) {
      best = t;
      ph = 'M';
      found = true;
    }
  }
  if (found) {
    *slot = best;
    *phase = ph;
  }
  return found;
}

uint16_t countSlots(const RunCfg &c) {
  RunCtx r = {};
  r.cfg = c;
  r.tStart = 0;
  r.tWarmEnd = (int64_t)c.warmupMin * 60000;
  r.tEnd = r.tWarmEnd + (int64_t)c.measureMin * 60000;
  r.lastSlot = INT64_MIN;
  uint16_t n = 0;
  int64_t s;
  char p;
  while (n < 2000 && nextSlot(r, &s, &p)) {
    r.lastSlot = s;
    ++n;
  }
  return n;
}

// =================================================================== run-in
int64_t traverseStopAt = 0;
bool traverseStopFn() { return monoMs() >= traverseStopAt; }

void traverseUntil(int64_t untilMono, bool *goingUp) {
  traverseStopAt = untilMono;
  while (!faultActive && !abortRequested && monoMs() < untilMono) {
    const int32_t target = *goingUp ? RUNIN_HI_U : RUNIN_LO_U;
    bool stopped = false;
    if (!moveChecked(target, MV_STOPPABLE, traverseStopFn, &stopped)) return;
    if (!stopped) *goingUp = !*goingUp;
    service(SVC_BUSY);                             // brief rest at the turn: STAT, commands, log
  }
}

// ====================================================================== runs
void disarm(const char *why) {
  if (!armed) return;
  armed = false;
  saveArmed();
  logEv("DISARM", "reason=%s", why);
}

void doRun(const RunCfg &cfg, int64_t tStartMono, int32_t day, bool scheduled) {
  RunCtx r = {};
  r.cfg = cfg;
  r.tStart = tStartMono;
  r.tWarmEnd = tStartMono + (int64_t)cfg.warmupMin * 60000;
  r.tEnd = r.tWarmEnd + (int64_t)cfg.measureMin * 60000;
  r.day = day;
  r.scheduled = scheduled;
  r.lastSlot = INT64_MIN;
  runActive = true;
  curRunId = cfg.id;
  busyFromEpoch = wallMs();
  ++runCounter;
  prefs.putUInt("runs_done", runCounter);          // at rest, before anything moves
  char date[12], hhmm[8];
  fmtDate(date, sizeof(date), day);
  fmtHHMM(hhmm, sizeof(hhmm), cfg.startMin);
  logEv("RUN_START",
        "id=%u,run_no=%lu,date=%s,start=%s,t_start=%lld,scheduled=%u,warmup_min=%u,mode=%s,wb_every=%u,"
        "measure_min=%u,b_every=%u,extra=%u,pos_valid=%u,slots=%u",
        (unsigned)cfg.id, (unsigned long)runCounter, date, hhmm, (long long)wallAtMono(tStartMono),
        (unsigned)scheduled, (unsigned)cfg.warmupMin, cfg.mode == WM_RUNIN ? "RUNIN" : "HOLD",
        (unsigned)cfg.warmupEvery, (unsigned)cfg.measureMin, (unsigned)cfg.blockEvery,
        (unsigned)extraPoints, (unsigned)positionValid, (unsigned)countSlots(cfg));

  // The field must be where it was left; a driver reset while off moves it.
  if (positionValid && mscntRefValid) {
    const uint8_t g = readGstat();
    if (g) handleGstat(g, false);
    const uint16_t m = readMscnt();
    if (positionValid && !mscntMatches(m, positionU)) {
      positionValid = false;
      logEv("POSITION_INVALID", "reason=mscnt_mismatch_at_start,mscnt=%u,expected=%d",
            (unsigned)m, expectedMscnt(positionU));
    }
  }
  if (!faultActive && !positionValid) {
    if (homeAndPark("rehome")) {
      char t[32];
      fmtLocal(t, sizeof(t), wallMs());
      logEv("REHOMED", "time=%s,run=%u,run_no=%lu", t, (unsigned)cfg.id, (unsigned long)runCounter);
    } else if (!faultActive && !abortRequested) {
      enterFault("rehome_failed", "");
    }
  }
  const bool go = !faultActive && !abortRequested;
  if (go) energize(scheduled ? "run" : "runnow");
  if (go && !faultActive) setState(cfg.warmupMin > 0 ? ST_WARMUP : ST_PARKED_ON);
  if (go && !faultActive) dwellUntil(monoMs() + MOTOR_ON_WAIT_MS, SVC_BUSY);

  bool inWarm = cfg.warmupMin > 0;
  bool goingUp = true;
  while (!faultActive && !abortRequested) {
    const int64_t now = monoMs();
    if (now >= r.tEnd) break;
    if (inWarm && now >= r.tWarmEnd) {
      inWarm = false;
      logEv("WARMUP_END", "run=%u,blocks=%u", (unsigned)cfg.id, (unsigned)r.blocksDone);
      if (cfg.mode == WM_RUNIN && !parkIfNeeded()) break;
      setState(ST_PARKED_ON);
      continue;
    }
    int64_t slot = 0;
    char phase = 'M';
    const bool have = nextSlot(r, &slot, &phase);
    if (have && now >= slot) {
      RunCtx probe = r;
      probe.lastSlot = slot;
      int64_t slot2 = 0;
      char phase2 = 'M';
      if (nextSlot(probe, &slot2, &phase2) && now >= slot2) {
        logEv("BLOCK_SKIPPED", "run=%u,phase=%c,nominal_ms=%lld,late_ms=%lld", (unsigned)cfg.id,
              phase, (long long)wallAtMono(slot), (long long)(now - slot));
        ++r.blocksSkipped;
      } else {
        runBlock(r, phase, slot);
      }
      r.lastSlot = slot;
      continue;
    }
    int64_t until = r.tEnd;
    if (inWarm && r.tWarmEnd < until) until = r.tWarmEnd;
    if (have && slot < until) until = slot;
    if (inWarm && cfg.mode == WM_RUNIN) traverseUntil(until, &goingUp);
    else dwellUntil(until, SVC_BUSY);
  }

  const bool aborted = abortRequested;
  if (!faultActive && coordsValid && positionValid) parkIfNeeded();
  if (!faultActive && !aborted) {
    setState(ST_PARKED_ON);
    dwellUntil(monoMs() + MOTOR_OFF_WAIT_MS, SVC_BUSY);
  }
  if (!faultActive) deenergize(abortRequested ? "abort" : "run_end");
  logEv("RUN_END", "id=%u,run_no=%lu,date=%s,blocks=%u,skipped=%u,aborted=%u,fault=%u,dur_s=%lld",
        (unsigned)cfg.id, (unsigned long)runCounter, date, (unsigned)r.blocksDone,
        (unsigned)r.blocksSkipped, (unsigned)abortRequested, (unsigned)faultActive,
        (long long)((monoMs() - tStartMono) / 1000));
  if (abortRequested) {
    logEv("ABORT", "during=run,id=%u", (unsigned)cfg.id);
    disarm("abort");
    abortRequested = false;
  }
  if (!faultActive) setState(ST_IDLE_OFF);
  runActive = false;
  curRunId = 0;
  busyToEpoch = wallMs();
}

// ================================================================= schedule
int64_t runDurationMs(const RunCfg &c) {
  return (int64_t)MOTOR_ON_WAIT_MS + ((int64_t)c.warmupMin + c.measureMin) * 60000 +
         (int64_t)MOTOR_OFF_WAIT_MS + 4LL * 60000;   // last block overrun, park
}

int8_t slotOfId(uint8_t id) {
  for (uint8_t i = 0; i < MAX_RUNS; ++i)
    if (runs[i].used && runs[i].id == id) return (int8_t)i;
  return -1;
}

bool overlaps(const RunCfg &a, const RunCfg &b) {
  const int64_t sa = (int64_t)a.startMin * 60000, da = runDurationMs(a);
  const int64_t sb = (int64_t)b.startMin * 60000, db = runDurationMs(b);
  for (int k = -1; k <= 1; ++k) {
    const int64_t s2 = sb + (int64_t)k * 86400000LL;
    if (sa < s2 + db && s2 < sa + da) return true;
  }
  return false;
}

// Next scheduled start (epoch ms) at or after `from`, INT64_MAX if none.
int64_t nextScheduledStart(int64_t from, uint8_t *idOut) {
  int64_t best = INT64_MAX;
  if (!timeValid || !camp.set) return best;
  for (uint8_t i = 0; i < MAX_RUNS; ++i) {
    if (!runs[i].used) continue;
    for (int32_t d = camp.firstDay; d < camp.firstDay + (int32_t)camp.nDays; ++d) {
      const int64_t s = occurrenceStart(d, runs[i].startMin);
      if (s >= from && s < best) {
        best = s;
        if (idOut) *idOut = runs[i].id;
      }
    }
  }
  return best;
}

void checkSchedule() {
  static int64_t lastCheck = 0;
  if (!timeValid || !camp.set || runActive) return;
  if (monoMs() - lastCheck < 500) return;
  lastCheck = monoMs();
  const int64_t now = wallMs();
  const int32_t today = localDayOf(now);
  int64_t campaignEnd = INT64_MIN;
  for (uint8_t i = 0; i < MAX_RUNS; ++i) {
    if (!runs[i].used) continue;
    const RunCfg cfg = runs[i];
    const int64_t dur = runDurationMs(cfg);
    const int64_t lastOcc = occurrenceStart(camp.firstDay + (int32_t)camp.nDays - 1, cfg.startMin);
    if (lastOcc + dur > campaignEnd) campaignEnd = lastOcc + dur;
    for (int32_t day = today - 1; day <= today; ++day) {
      if (day < camp.firstDay || day >= camp.firstDay + (int32_t)camp.nDays) continue;
      const int64_t s = occurrenceStart(day, cfg.startMin);
      if (now < s || now >= s + dur - (int64_t)MOTOR_OFF_WAIT_MS - 4LL * 60000) continue;
      if (handledStart[i] == s || !armed) continue;
      handledStart[i] = s;
      char date[12];
      fmtDate(date, sizeof(date), day);
      const int64_t late = now - s;
      if (late <= START_GRACE_MS && state != ST_FAULT) {
        doRun(cfg, monoMs() - late, day, true);
        return;
      }
      const char *why = state == ST_FAULT ? "fault"
                        : firstValidEpochMs > s ? "time_invalid_at_start"
                        : armedAtEpochMs > s ? "armed_after_start"
                        : (s >= busyFromEpoch && s <= busyToEpoch) ? "busy"
                        : "late";
      logEv("RUN_SKIPPED", "id=%u,date=%s,reason=%s,late_s=%lld", (unsigned)cfg.id, date, why,
            (long long)(late / 1000));
    }
  }
  if (armed && campaignEnd != INT64_MIN && now >= campaignEnd && !campaignEndLogged) {
    campaignEndLogged = true;
    logEv("CAMPAIGN_END", "runs_done=%lu", (unsigned long)runCounter);
  }
}

// ================================================================= commands
void printSched() {
  for (uint8_t i = 0; i < MAX_RUNS; ++i) {
    if (!runs[i].used) continue;
    const RunCfg &c = runs[i];
    char s[8], w[8], e[8];
    fmtHHMM(s, sizeof(s), c.startMin);
    fmtHHMM(w, sizeof(w), c.startMin + c.warmupMin);
    fmtHHMM(e, sizeof(e), c.startMin + c.warmupMin + c.measureMin);
    logLine("SCHED", "run=%u,start=%s,warmup_min=%u,mode=%s,wb_every=%u,measure_min=%u,b_every=%u,"
                     "warmup_end=%s,end=%s,blocks=%u",
            (unsigned)c.id, s, (unsigned)c.warmupMin, c.mode == WM_RUNIN ? "RUNIN" : "HOLD",
            (unsigned)c.warmupEvery, (unsigned)c.measureMin, (unsigned)c.blockEvery, w, e,
            (unsigned)countSlots(c));
  }
  char first[12] = "default", last[12] = "";
  if (camp.set) {
    fmtDate(first, sizeof(first), camp.firstDay);
    fmtDate(last, sizeof(last), camp.firstDay + camp.nDays - 1);
  }
  char next[32] = "none";
  uint8_t id = 0;
  const int64_t n = nextScheduledStart(wallMs(), &id);
  if (n != INT64_MAX) fmtLocal(next, sizeof(next), n);
  logLine("SCHED", "campaign_first=%s,campaign_last=%s,n_days=%u,armed=%u,extra=%u,time_valid=%u,"
                   "utc_offset_min=%d,next_run=%s,next_id=%u",
          first, last, (unsigned)(camp.set ? camp.nDays : 3), (unsigned)armed, (unsigned)extraPoints,
          (unsigned)timeValid, (int)utcOffsetMin, next, (unsigned)id);
}

void printStatus(bool readDriver) {
  char now[32];
  fmtLocal(now, sizeof(now), wallMs());
  int ms = -1;
  unsigned long drv = 0;
  if (readDriver && !motionActive && driverReady) {
    ms = readMscnt();
    drv = readDrvStatus();
  }
  logLine("STATUS",
          "state=%s,time_valid=%u,local=%s,pos_valid=%u,homed=%u,step=%ld,mm=%.4f,mscnt=%d,drv=0x%08lX,"
          "enabled=%u,armed=%u,run=%u,block=%d,fault=%s,neg=%u,pos=%u",
          STATE_NAMES[state], (unsigned)timeValid, now, (unsigned)positionValid, (unsigned)coordsValid,
          (long)positionU, positionU / USTEP_PER_MM, ms, drv, (unsigned)motorEnabled, (unsigned)armed,
          (unsigned)curRunId, curBlockNo, faultActive ? faultReason : "",
          (unsigned)switchPressed(SW_NEG_PIN), (unsigned)switchPressed(SW_POS_PIN));
  logLine("STATUS", "log_ring_bytes=%lu,used=%lu,lines=%lu,dropped=%lu,unsent_lost=%lu,seq=%lu,boot=%lu,"
                    "tag=%08lX,psram=%u,driver=%u,rmt=%u,mscnt_check=%u",
          (unsigned long)ringSize, (unsigned long)(ringHead - ringTail), (unsigned long)ringLines,
          (unsigned long)droppedLines, (unsigned long)lostUnsent, (unsigned long)seqNo,
          (unsigned long)bootNo, (unsigned long)bootTag, (unsigned)psramUsed, (unsigned)driverReady,
          (unsigned)rmtReady, (unsigned)mscntRefValid);
}

void printHelp() {
  logLine("HELP", "SETTIME <unix_s[.mmm]> [utc_offset_min] | HELLO [boot last_seq tag] | STATUS | SCHED");
  logLine("HELP", "RUN <id> <HH:MM> <warmup_min> <HOLD|RUNIN> <warmup_block_every_min> <measure_min> "
                  "<block_every_min> | DELRUN <id> | SCHEDRESET");
  logLine("HELP", "CAMPAIGN <YYYY-MM-DD> <n_days> | EXTRA ON|OFF | HOME | ARM | DISARM");
  logLine("HELP", "RUNNOW <id> [warmup_min wb_every measure_min b_every] | ABORT (or Ctrl+C) | CLEARFAULT");
}

bool parseHHMM(const char *s, uint16_t *minutes) {
  int h = -1, m = -1;
  if (sscanf(s, "%d:%d", &h, &m) != 2 || h < 0 || h > 23 || m < 0 || m > 59) return false;
  *minutes = (uint16_t)(h * 60 + m);
  return true;
}

bool parseUint(const char *s, uint32_t lo, uint32_t hi, uint32_t *out) {
  char *end = nullptr;
  const unsigned long v = strtoul(s, &end, 10);
  if (!end || *end || v < lo || v > hi) return false;
  *out = (uint32_t)v;
  return true;
}

void cmdSettime(int n, char **tok, int64_t rxMono) {
  if (n < 2) {
    logLine("ERR", "SETTIME,usage=SETTIME <unix_s[.mmm]> [utc_offset_min]");
    return;
  }
  char *frac = strchr(tok[1], '.');
  if (frac) *frac++ = 0;
  char *end = nullptr;
  const long long secs = strtoll(tok[1], &end, 10);
  if (!end || *end || secs < 1600000000LL || secs > 4000000000LL) {
    logLine("ERR", "SETTIME,reason=bad_time");
    return;
  }
  int64_t ms = (int64_t)secs * 1000;
  if (frac) {
    int digits = 0, fms = 0;
    for (const char *p = frac; *p && digits < 3; ++p, ++digits) {
      if (*p < '0' || *p > '9') break;
      fms = fms * 10 + (*p - '0');
    }
    while (digits++ < 3) fms *= 10;
    ms += fms;
  }
  int16_t tz = utcOffsetMin;
  if (n >= 3) {
    const long v = strtol(tok[2], &end, 10);
    if (!end || *end || v < -720 || v > 840) {
      logLine("ERR", "SETTIME,reason=bad_utc_offset");
      return;
    }
    tz = (int16_t)v;
  }
  const bool first = !timeValid;
  const int64_t predicted = wallAtMono(rxMono);
  const int64_t offset = first ? 0 : ms - predicted;
  const double since = first ? 0.0 : (double)(rxMono - lastSyncMono) / 1000.0;
  const double ppm = (!first && since > 60.0) ? (double)offset / (since * 1000.0) * 1e6 : 0.0;
  anchorEpochMs = ms;
  anchorMonoMs = rxMono;
  lastSyncMono = rxMono;
  timeValid = true;
  if (first) firstValidEpochMs = wallMs();
  if (tz != utcOffsetMin) {
    utcOffsetMin = tz;
    tzDirty = true;
  }
  nextStaleLogMono = 0;
  char local[32];
  fmtLocal(local, sizeof(local), ms);
  logEv("SETTIME", "epoch_ms=%lld,utc_offset_min=%d,local=%s,offset_ms=%lld,first=%u,since_last_s=%.0f,"
                   "drift_ppm=%.1f,mono_ms=%lld",
        (long long)ms, (int)tz, local, (long long)offset, (unsigned)first, since, ppm,
        (long long)rxMono);
}

void cmdRun(int n, char **tok) {
  uint32_t id, wmin, wb, mmin, be;
  uint16_t start;
  if (n != 8 || !parseUint(tok[1], 1, MAX_RUNS, &id) || !parseHHMM(tok[2], &start) ||
      !parseUint(tok[3], 0, MAX_RUN_MIN, &wmin) || !parseUint(tok[5], 0, MAX_RUN_MIN, &wb) ||
      !parseUint(tok[6], 0, MAX_RUN_MIN, &mmin) || !parseUint(tok[7], 0, MAX_RUN_MIN, &be)) {
    logLine("ERR", "RUN,usage=RUN <id 1-%u> <HH:MM> <warmup_min> <HOLD|RUNIN> <warmup_block_every_min> "
                   "<measure_min> <block_every_min>", (unsigned)MAX_RUNS);
    return;
  }
  for (char *p = tok[4]; *p; ++p) *p = (char)toupper((unsigned char)*p);
  uint8_t mode;
  if (!strcmp(tok[4], "HOLD")) mode = WM_HOLD;
  else if (!strcmp(tok[4], "RUNIN")) mode = WM_RUNIN;
  else {
    logLine("ERR", "RUN,reason=mode_must_be_HOLD_or_RUNIN");
    return;
  }
  RunCfg c = {1, (uint8_t)id, mode, 0, start, (uint16_t)wmin, (uint16_t)wb, (uint16_t)mmin, (uint16_t)be, 0};
  if (!runCfgValid(c)) {
    logLine("ERR", "RUN,reason=invalid,need=warmup+measure 1..%u min and block intervals 0 or >= %u min",
            (unsigned)MAX_RUN_MIN, (unsigned)MIN_BLOCK_EVERY_MIN);
    return;
  }
  int8_t slot = slotOfId((uint8_t)id);
  for (uint8_t i = 0; i < MAX_RUNS; ++i) {
    if (!runs[i].used || (int8_t)i == slot) continue;
    if (overlaps(c, runs[i])) {
      logLine("ERR", "RUN,reason=overlaps_run_%u", (unsigned)runs[i].id);
      return;
    }
  }
  if (slot < 0) {
    for (uint8_t i = 0; i < MAX_RUNS && slot < 0; ++i)
      if (!runs[i].used) slot = (int8_t)i;
  }
  if (slot < 0) {
    logLine("ERR", "RUN,reason=no_free_slot");
    return;
  }
  runs[slot] = c;
  handledStart[slot] = INT64_MIN;
  saveSchedule();
  logLine("OK", "RUN,id=%u", (unsigned)id);
  printSched();
}

void cmdCampaign(int n, char **tok) {
  int y = 0;
  unsigned m = 0, d = 0;
  uint32_t nd = 0;
  if (n != 3 || sscanf(tok[1], "%d-%u-%u", &y, &m, &d) != 3 || y < 2024 || y > 2100 || m < 1 ||
      m > 12 || d < 1 || d > 31 || !parseUint(tok[2], 1, 366, &nd)) {
    logLine("ERR", "CAMPAIGN,usage=CAMPAIGN <YYYY-MM-DD> <n_days 1-366>");
    return;
  }
  camp.firstDay = daysFromCivil(y, m, d);
  camp.nDays = (uint16_t)nd;
  camp.set = 1;
  campaignEndLogged = false;
  for (uint8_t i = 0; i < MAX_RUNS; ++i) handledStart[i] = INT64_MIN;
  saveSchedule();
  logLine("OK", "CAMPAIGN");
  printSched();
}

void cmdArm() {
  if (!timeValid || !positionValid || faultActive) {
    logLine("ERR", "ARM,reason=%s", !timeValid ? "time_not_set" : faultActive ? "fault" : "position_not_valid_HOME_first");
    return;
  }
  if (!camp.set) {                                 // default: tomorrow, 3 days, fixed now
    camp.firstDay = localDayOf(wallMs()) + 1;
    camp.nDays = 3;
    camp.set = 1;
    saveSchedule();
  }
  armed = true;
  armedAtEpochMs = wallMs();
  campaignEndLogged = false;
  saveArmed();
  char first[12], last[12];
  fmtDate(first, sizeof(first), camp.firstDay);
  fmtDate(last, sizeof(last), camp.firstDay + camp.nDays - 1);
  logEv("ARM", "campaign_first=%s,campaign_last=%s,n_days=%u", first, last, (unsigned)camp.nDays);
  printSched();
}

void cmdHome() {
  abortRequested = false;
  busyFromEpoch = wallMs();
  const bool ok = homeAndPark("home");
  busyToEpoch = wallMs();
  if (faultActive) return;
  if (!ok) {
    const bool aborted = abortRequested;
    deenergize(aborted ? "home_aborted" : "home_failed");
    if (aborted) {
      logEv("ABORT", "during=home");
      disarm("abort");
      abortRequested = false;
      setState(ST_IDLE_OFF);
    } else {
      enterFault("home_failed", "");
    }
    return;
  }
  dwellUntil(monoMs() + 2000, SVC_BUSY);
  deenergize("home_done");
  setState(ST_IDLE_OFF);
}

void cmdRunNow(int n, char **tok) {
  uint32_t id;
  if (n < 2 || !parseUint(tok[1], 1, MAX_RUNS, &id)) {
    logLine("ERR", "RUNNOW,usage=RUNNOW <id> [warmup_min wb_every measure_min b_every]");
    return;
  }
  const int8_t slot = slotOfId((uint8_t)id);
  if (slot < 0) {
    logLine("ERR", "RUNNOW,reason=no_run_%u", (unsigned)id);
    return;
  }
  RunCfg c = runs[slot];
  if (n == 6) {
    uint32_t w, wb, m, b;
    if (!parseUint(tok[2], 0, MAX_RUN_MIN, &w) || !parseUint(tok[3], 0, MAX_RUN_MIN, &wb) ||
        !parseUint(tok[4], 0, MAX_RUN_MIN, &m) || !parseUint(tok[5], 0, MAX_RUN_MIN, &b)) {
      logLine("ERR", "RUNNOW,reason=bad_override");
      return;
    }
    c.warmupMin = (uint16_t)w;
    c.warmupEvery = (uint16_t)wb;
    c.measureMin = (uint16_t)m;
    c.blockEvery = (uint16_t)b;
    if (!runCfgValid(c)) {
      logLine("ERR", "RUNNOW,reason=invalid_override");
      return;
    }
  } else if (n != 2) {
    logLine("ERR", "RUNNOW,usage=RUNNOW <id> [warmup_min wb_every measure_min b_every]");
    return;
  }
  abortRequested = false;
  doRun(c, monoMs(), timeValid ? localDayOf(wallMs()) : 0, false);
}

void executeCommand(const char *text, int64_t rxMono, SvcMode mode) {
  logLine("CMD", "%s", text);
  char buf[200];
  strncpy(buf, text, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = 0;
  char *tok[10];
  int n = 0;
  char *save = nullptr;
  for (char *t = strtok_r(buf, " \t,", &save); t && n < 10; t = strtok_r(nullptr, " \t,", &save))
    tok[n++] = t;
  if (!n) return;
  for (char *p = tok[0]; *p; ++p) *p = (char)toupper((unsigned char)*p);
  const char *c = tok[0];
  const bool busy = mode != SVC_IDLE;

  if (!strcmp(c, "HELLO")) {
    uint32_t b = 0, s = 0, tag = 0;
    const bool args = n >= 3 && parseUint(tok[1], 0, 0xFFFFFFFFUL, &b) && parseUint(tok[2], 0, 0xFFFFFFFFUL, &s);
    bool hasTag = false;
    if (n >= 4) {
      char *end = nullptr;
      tag = (uint32_t)strtoul(tok[3], &end, 16);
      hasTag = end && !*end;
    }
    handleHello(args, b, s, hasTag, tag);
  } else if (!strcmp(c, "SETTIME")) {
    cmdSettime(n, tok, rxMono);
  } else if (!strcmp(c, "STATUS")) {
    printStatus(true);
  } else if (!strcmp(c, "SCHED")) {
    printSched();
  } else if (!strcmp(c, "HELP") || !strcmp(c, "?")) {
    printHelp();
  } else if (!strcmp(c, "RUN")) {
    cmdRun(n, tok);
  } else if (!strcmp(c, "DELRUN")) {
    uint32_t id;
    const int8_t slot = (n == 2 && parseUint(tok[1], 1, MAX_RUNS, &id)) ? slotOfId((uint8_t)id) : -1;
    if (slot < 0) {
      logLine("ERR", "DELRUN,usage=DELRUN <existing id>");
    } else {
      runs[slot].used = 0;
      saveSchedule();
      logLine("OK", "DELRUN,id=%u", (unsigned)id);
      printSched();
    }
  } else if (!strcmp(c, "SCHEDRESET")) {
    defaultSchedule();
    for (uint8_t i = 0; i < MAX_RUNS; ++i) handledStart[i] = INT64_MIN;
    saveSchedule();
    logLine("OK", "SCHEDRESET");
    printSched();
  } else if (!strcmp(c, "CAMPAIGN")) {
    cmdCampaign(n, tok);
  } else if (!strcmp(c, "EXTRA")) {
    if (n == 2) for (char *p = tok[1]; *p; ++p) *p = (char)toupper((unsigned char)*p);
    if (n == 2 && (!strcmp(tok[1], "ON") || !strcmp(tok[1], "OFF"))) {
      extraPoints = !strcmp(tok[1], "ON");
      prefs.putBool("extra", extraPoints);
      logLine("OK", "EXTRA,%s", extraPoints ? "ON" : "OFF");
    } else {
      logLine("ERR", "EXTRA,usage=EXTRA ON|OFF");
    }
  } else if (!strcmp(c, "ARM")) {
    cmdArm();
  } else if (!strcmp(c, "DISARM")) {
    if (armed) disarm("command");
    else logLine("OK", "DISARM,already_disarmed=1");
    if (runActive) logLine("INFO", "DISARM,current_run_continues=1,use=ABORT_to_stop_it");
  } else if (!strcmp(c, "ABORT")) {
    // the flag was set on arrival; runs and homing act on it and clear it
    if (!busy && !runActive && abortRequested) {
      logEv("ABORT", "during=idle,state=%s", STATE_NAMES[state]);
      disarm("abort");
      abortRequested = false;
    }
  } else if (!strcmp(c, "CLEARFAULT")) {
    if (state != ST_FAULT) {
      logLine("OK", "CLEARFAULT,no_fault=1");
    } else {
      faultActive = false;
      logEv("FAULT_CLEARED", "reason_was=%s,pos_valid=%u", faultReason, (unsigned)positionValid);
      faultReason[0] = 0;
      setState(ST_IDLE_OFF);
    }
  } else if (!strcmp(c, "HOME")) {
    if (busy || runActive || state != ST_IDLE_OFF) logLine("ERR", "HOME,reason=busy_or_fault,state=%s", STATE_NAMES[state]);
    else if (!driverReady || !rmtReady) logLine("ERR", "HOME,reason=driver_or_rmt_not_ready");
    else cmdHome();
  } else if (!strcmp(c, "RUNNOW")) {
    if (busy || runActive || state != ST_IDLE_OFF) logLine("ERR", "RUNNOW,reason=busy_or_fault,state=%s", STATE_NAMES[state]);
    else if (!driverReady || !rmtReady) logLine("ERR", "RUNNOW,reason=driver_or_rmt_not_ready");
    else cmdRunNow(n, tok);
  } else {
    logLine("ERR", "unknown_command,%s,try=HELP", c);
  }
}

void processCommands(SvcMode mode) {
  uint8_t budget = CMDQ;
  while (cmdCount && budget--) {
    const PendingCmd &head = cmdQueue[cmdHead];
    if (mode == SVC_QUIET && strncasecmp(head.text, "HELLO", 5) != 0) return;   // after the record window
    PendingCmd c = head;
    cmdHead = (cmdHead + 1) % CMDQ;
    --cmdCount;
    executeCommand(c.text, c.mono, mode);
  }
}

// ==================================================================== service
void statTick(bool allowDriver) {
  const int64_t now = monoMs();
  if (now < nextStatMono || !allowDriver || motionActive || quietWindow) return;
  nextStatMono = now + (motorEnabled ? STAT_ON_MS : STAT_OFF_MS);
  if (!driverReady) return;
  const uint32_t drv = readDrvStatus();
  const uint8_t g = readGstat();
  const uint16_t m = readMscnt();
  logLine("STAT", "%u,%ld,%u,%u,%u,%u,%u,%u,%u,%s,%u,%u,0x%08lX", (unsigned)motorEnabled,
          (long)positionU, (unsigned)m, (unsigned)((drv >> 16) & 0x1F), (unsigned)((drv >> 31) & 1),
          (unsigned)(drv & 1), (unsigned)((drv >> 1) & 1), (unsigned)g, (unsigned)((g >> 2) & 1),
          STATE_NAMES[state], (unsigned)positionValid, (unsigned)armed, (unsigned long)drv);
  if (g) handleGstat(g, false);
  if (!faultActive) checkDrvStatus(drv);
}

void restChecks() {
  if (motionActive) return;
  const bool neg = switchPressed(SW_NEG_PIN), pos = switchPressed(SW_POS_PIN);
  if (motorEnabled && coordsValid && state != ST_HOMING && (neg || pos)) {
    enterFault("end_switch_at_rest", neg ? "neg" : "pos");
    return;
  }
  if (!motorEnabled && (neg || pos)) {
    if (!switchOffWarned) {
      switchOffWarned = true;
      logEv("SWITCH_WHILE_OFF", "neg=%u,pos=%u,pos_valid_was=%u", (unsigned)neg, (unsigned)pos,
            (unsigned)positionValid);
    }
    positionValid = false;                         // the stage was moved by hand
  } else if (!neg && !pos) {
    switchOffWarned = false;
  }
}

void housekeeping(SvcMode mode) {
  const int64_t now = monoMs();
  if (timeValid && now - lastSyncMono > TIME_STALE_MS && now >= nextStaleLogMono) {
    nextStaleLogMono = now + 3600000;
    logEv("TIME_STALE", "since_last_settime_s=%lld", (long long)((now - lastSyncMono) / 1000));
  }
  if (tzDirty && mode != SVC_QUIET && !motionActive) {
    prefs.putShort("tz", utcOffsetMin);
    tzDirty = false;
  }
  if (lostUnsent != lostReported) {
    logEv("LOG_OVERRUN", "unsent_lines_lost=%lu", (unsigned long)(lostUnsent - lostReported));
    lostReported = lostUnsent;
  }
  if (cmdDropped != cmdDroppedReported) {
    logEv("CMD_DROPPED", "count=%lu", (unsigned long)(cmdDropped - cmdDroppedReported));
    cmdDroppedReported = cmdDropped;
  }
}

void service(SvcMode mode) {
  readSerial();
  processCommands(mode);
  restChecks();
  statTick(mode != SVC_QUIET);
  housekeeping(mode);
  drainLog(4096);
}

// ====================================================================== setup
const char *resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_EXT: return "EXT";
    case ESP_RST_SW: return "SW";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_SDIO: return "SDIO";
    default: return "OTHER";
  }
}

void setup() {
  digitalWrite(EN_PIN, HIGH);                      // latch HIGH before the pin drives
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, HIGH);                      // never move on boot
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(DIR_PIN, HIGH);
  pinMode(SW_NEG_PIN, INPUT_PULLUP);
  pinMode(SW_POS_PIN, INPUT_PULLUP);
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  Serial.setTxBufferSize(4096);                    // HWCDC (USB Serial/JTAG)
#elif !ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxBufferSize(4096);                    // UART0
#endif
  Serial.setRxBufferSize(1024);
  Serial.begin(115200);                            // no waiting for a host
  const bool ringOk = ringInit();
  loadNvs();
  bootTag = esp_random() ^ (uint32_t)esp_timer_get_time() ^ (bootNo * 2654435761UL);
  logEv("BOOT", "fw=%s,boot_no=%lu,tag=%08lX,reset=%s,ring_bytes=%lu,psram=%u,ring_ok=%u,armed=%u,"
                "extra=%u,utc_offset_min=%d",
        FW_NAME, (unsigned long)bootNo, (unsigned long)bootTag, resetReasonName(esp_reset_reason()),
        (unsigned long)ringSize,
        (unsigned)psramUsed, (unsigned)ringOk, (unsigned)armed, (unsigned)extraPoints, (int)utcOffsetMin);
  logLine("COLS", "STOP,block_no,run_id,stop_id,target_mm,dir,step_count,MSCNT,settle_start_ms,"
                  "record_start_ms,record_end_ms,run_date,phase,mscnt_err,drv_status");
  logLine("COLS", "STAT,enabled,step_count,MSCNT,CS_ACTUAL,stst,otpw,ot,GSTAT,uv_cp,state,pos_valid,"
                  "armed,drv_status");
  logEv("SETTINGS", "lead_mm=%.3f,mres=%u,v_mm_s=%.3f,a_mm_s2=%.3f,run_ma=%u,hold_ma=%u,settle_ms=%lu,"
                    "record_ms=%lu,datum_mm=%.3f,approach_mm=%.3f",
        LEAD_MM, MRES, V_MM_S, A_MM_S2, RUN_CURRENT_MA, RUN_CURRENT_MA, (unsigned long)SETTLE_MS,
        (unsigned long)RECORD_MS, DATUM_U / USTEP_PER_MM, APPROACH_U / USTEP_PER_MM);
  rmtReady = beginRmt();
  driverReady = driverInit();
  logEv("READY", "driver=%u,rmt=%u,pos_valid=0,time_valid=0,wait_for=SETTIME", (unsigned)driverReady,
        (unsigned)rmtReady);
  printSched();
  nextStatMono = monoMs() + 5000;
}

void loop() {
  service(SVC_IDLE);
  if (abortRequested && !runActive) {              // ABORT while idle: DISARM
    logEv("ABORT", "during=idle,state=%s", STATE_NAMES[state]);
    disarm("abort");
    abortRequested = false;
  }
  checkSchedule();
  delay(2);
}
