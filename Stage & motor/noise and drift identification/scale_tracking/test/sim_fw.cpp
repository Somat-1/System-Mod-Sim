// Closed-loop host simulation of scale_tracking_fw.cpp: virtual stage (pulses move a
// carriage between two end switches, MSCNT follows the pulses), fake clock (delays and
// step periods advance it). Built to WebAssembly and run by run_tests.py.
#include <string>
#include <vector>
#include <map>
#include <cstdio>
#include <cstdlib>
#include "Arduino.h"
#include "TMCStepper.h"
#include "driver/rmt_tx.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_random.h"

static int64_t g_us = 5000000;          // fake monotonic clock
static int g_en = 1, g_dir = 1;          // EN (active low) and DIR pin levels
static double g_pos = 100000;            // virtual carriage, 1/16 microsteps from the motor-side switch
static const double TRAVEL = 196312;     // 122.695 mm between the switch trigger points
static int g_mscnt = 520;
static long g_pulses = 0;
static std::string g_out, g_in;
static uint8_t g_gstat = 0;
static uint32_t g_drv_extra = 0;

int64_t esp_timer_get_time(void) { return g_us; }
void delay(uint32_t ms) { g_us += (int64_t)ms * 1000; }
void delayMicroseconds(uint32_t us) { g_us += us; }
unsigned long millis() { return (unsigned long)(g_us / 1000); }
unsigned long micros() { return (unsigned long)g_us; }
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t pin, uint8_t v) {
  if (pin == 9) g_en = v;
  if (pin == 8) g_dir = v;
}
int digitalRead(uint8_t pin) {
  if (pin == 10) return g_pos <= 0 ? LOW : HIGH;
  if (pin == 11) return g_pos >= TRAVEL ? LOW : HIGH;
  return HIGH;
}
bool psramFound() { return false; }
void *ps_malloc(size_t n) { return malloc(n); }
size_t heap_caps_get_largest_free_block(uint32_t) { return 1u << 20; }
uint32_t esp_random(void) { return 0x12345678u; }
esp_reset_reason_t esp_reset_reason(void) { return ESP_RST_POWERON; }

HardwareSerial Serial(0);
static std::vector<std::pair<int64_t, std::string>> g_timed;   // input that arrives at a set time
static void releaseTimed() {
  for (size_t i = 0; i < g_timed.size();) {
    if (g_us >= g_timed[i].first) {
      g_in += g_timed[i].second + "\n";
      g_timed.erase(g_timed.begin() + (long)i);
    } else {
      ++i;
    }
  }
}
int HardwareSerial::available() {
  if (this != &Serial) return 0;
  releaseTimed();
  return (int)g_in.size();
}
int HardwareSerial::availableForWrite() { return 4096; }
int HardwareSerial::read() {
  if (this != &Serial || g_in.empty()) return -1;
  const int c = (unsigned char)g_in[0];
  g_in.erase(0, 1);
  return c;
}
size_t HardwareSerial::write(uint8_t c) { g_out += (char)c; return 1; }
size_t HardwareSerial::write(const uint8_t *b, size_t n) { g_out.append((const char *)b, n); return n; }

static uint32_t g_chop = 0;
static uint8_t g_irun = 0, g_ihold = 0;
TMC2209Stepper::TMC2209Stepper(Stream *, float, uint8_t) {}
void TMC2209Stepper::begin() {}
uint8_t TMC2209Stepper::test_connection() { return 0; }
void TMC2209Stepper::toff(uint8_t) {}
void TMC2209Stepper::blank_time(uint8_t) {}
void TMC2209Stepper::pdn_disable(bool) {}
void TMC2209Stepper::mstep_reg_select(bool) {}
void TMC2209Stepper::I_scale_analog(bool) {}
void TMC2209Stepper::rms_current(uint16_t) { g_irun = 11; }
void TMC2209Stepper::ihold(uint8_t v) { g_ihold = v; }
uint8_t TMC2209Stepper::ihold() { return g_ihold; }
void TMC2209Stepper::irun(uint8_t v) { g_irun = v; }
uint8_t TMC2209Stepper::irun() { return g_irun; }
void TMC2209Stepper::iholddelay(uint8_t) {}
void TMC2209Stepper::TPOWERDOWN(uint8_t) {}
void TMC2209Stepper::en_spreadCycle(bool) {}
void TMC2209Stepper::TPWMTHRS(uint32_t) {}
void TMC2209Stepper::intpol(bool) {}
void TMC2209Stepper::semin(uint8_t) {}
void TMC2209Stepper::TCOOLTHRS(uint32_t) {}
void TMC2209Stepper::pwm_autoscale(bool) {}
uint32_t TMC2209Stepper::CHOPCONF() { return g_chop; }
void TMC2209Stepper::CHOPCONF(uint32_t v) { g_chop = v; }
uint32_t TMC2209Stepper::GCONF() { return 1u << 2; }
uint32_t TMC2209Stepper::DRV_STATUS() { return ((uint32_t)g_irun << 16) | (1u << 31) | g_drv_extra; }
uint16_t TMC2209Stepper::MSCNT() { return (uint16_t)g_mscnt; }
uint8_t TMC2209Stepper::GSTAT() { return g_gstat; }
void TMC2209Stepper::GSTAT(uint8_t v) { g_gstat &= (uint8_t)~v; }

esp_err_t rmt_new_tx_channel(const rmt_tx_channel_config_t *, rmt_channel_handle_t *) { return ESP_OK; }
esp_err_t rmt_new_copy_encoder(const rmt_copy_encoder_config_t *, rmt_encoder_handle_t *) { return ESP_OK; }
esp_err_t rmt_enable(rmt_channel_handle_t) { return ESP_OK; }
esp_err_t rmt_transmit(rmt_channel_handle_t, rmt_encoder_handle_t, const void *payload, size_t bytes,
                       const rmt_transmit_config_t *) {
  const rmt_symbol_word_t *s = (const rmt_symbol_word_t *)payload;
  const size_t n = bytes / sizeof(rmt_symbol_word_t);
  for (size_t i = 0; i < n; ++i) {
    g_us += s[i].duration0 + s[i].duration1;
    const int d = g_dir ? 1 : -1;
    g_mscnt = ((g_mscnt + 16 * d) % 1024 + 1024) % 1024;
    if (!g_en) g_pos += d;
    ++g_pulses;
  }
  return ESP_OK;
}
esp_err_t rmt_tx_wait_all_done(rmt_channel_handle_t, int) { return ESP_OK; }

#include "../firmware/scale_tracking/scale_tracking_fw.cpp"

// ------------------------------------------------------------------ harness
static void feed(const std::string &cmd) { g_in += cmd + "\n"; }
static void runFor(double seconds) {
  const int64_t end = g_us + (int64_t)(seconds * 1e6);
  while (g_us < end) loop();
  for (int i = 0; i < 50; ++i) loop();             // let the last lines drain to serial
}
static std::vector<std::string> lines() {
  std::vector<std::string> v;
  size_t a = 0;
  while (a < g_out.size()) {
    size_t b = g_out.find('\n', a);
    if (b == std::string::npos) break;
    v.push_back(g_out.substr(a, b - a));
    a = b + 1;
  }
  return v;
}
static std::string field(const std::string &l, int k) {   // k-th CSV field
  size_t a = 0;
  for (int i = 0; i < k; ++i) {
    a = l.find(',', a);
    if (a == std::string::npos) return "";
    ++a;
  }
  size_t b = l.find(',', a);
  return l.substr(a, b == std::string::npos ? std::string::npos : b - a);
}
static int count(const std::string &needle, size_t from = 0) {
  int n = 0;
  auto v = lines();
  for (size_t i = from; i < v.size(); ++i)
    if (v[i].find(needle) != std::string::npos) ++n;
  return n;
}
static void dumpEv(size_t from, const char *title) {
  if (!getenv("SIMDUMP")) return;
  printf("     --- %s\n", title);
  auto v = lines();
  for (size_t i = from; i < v.size(); ++i)
    if (v[i].find(",STAT,") == std::string::npos && v[i].find(",STOP,") == std::string::npos)
      printf("     | %.200s\n", v[i].c_str());
}
static int fails = 0;
static void expect(bool ok, const char *what) {
  printf("  %-66s %s\n", what, ok ? "ok" : "FAIL");
  if (!ok) ++fails;
}

int main() {
  setup();
  runFor(1.0);
  // 2026-12-08 22:00 local (UTC+1) = 21:00 UTC
  const long long epoch = (long long)daysFromCivil(2026, 12, 8) * 86400 + 21 * 3600;
  char cmd[96];
  snprintf(cmd, sizeof(cmd), "SETTIME %lld.250 60", epoch);
  feed(cmd);
  runFor(1.0);
  printf("A. boot and clock\n");
  expect(count(",EV,BOOT,") == 1 && count(",EV,SETTIME,") == 1 && timeValid, "BOOT then SETTIME, time valid");
  expect(!motorEnabled && state == ST_IDLE_OFF, "driver off and IDLE_OFF after boot");

  printf("B. HOME\n");
  feed("HOME");
  runFor(400);
  expect(positionValid && coordsValid && !motorEnabled && state == ST_IDLE_OFF, "homed, parked, de-energized, IDLE_OFF");
  expect(positionU == DATUM_U && fabs(g_pos - DATUM_U) < 20, "software position = datum = virtual carriage");
  expect(mscntRefValid && mscntSign == 1, "MSCNT reference and sign found (sim sign +1)");
  expect(count(",EV,HOMED,") == 1 && count(",EV,PARKED,") == 1 && count("FAULT") == 0, "HOMED and PARKED, no FAULT");
  printf("     soft limits %.3f..%.3f mm, carriage %.1f usteps\n", softMinU / 1600.0, softMaxU / 1600.0, g_pos);
  if (getenv("SIMDUMP")) {
    auto v = lines();
    for (auto &l : v)
      if (l.find(",STAT,") == std::string::npos) printf("     | %s\n", l.c_str());
  }

  printf("C. scheduled HOLD run: 23:00, warm-up 10 min (blocks every 5), measure 20 min (every 5)\n");
  feed("RUN 1 23:00 10 HOLD 5 20 5");
  feed("CAMPAIGN 2026-12-08 2");
  feed("ARM");
  size_t mark = lines().size();
  runFor(3600);                                    // to 23:00 + 30 min + end, from ~22:07
  dumpEv(mark, "C events");
  expect(count(",EV,RUN_START,", mark) == 1 && count(",EV,RUN_END,", mark) == 1, "one RUN_START and one RUN_END");
  expect(count(",EV,BLOCK_START,", mark) == 6 && count(",EV,BLOCK_END,", mark) == 6, "6 blocks (warm 0,5; measure 10,15,20,25)");
  expect(count(",STOP,", mark) == 30, "30 STOP lines (5 per block)");
  expect(count(",EV,WARMUP_END,", mark) == 1, "WARMUP_END once");
  expect(count(",EV,MOTOR_ON,", mark) == 1 && count(",EV,MOTOR_OFF,", mark) == 1, "MOTOR_ON once, MOTOR_OFF once");
  expect(count("FAULT", mark) == 0 && count("WARN_MSCNT", mark) == 0 && count("REHOMED", mark) == 0, "no FAULT, no WARN_MSCNT, no REHOMED");
  expect(!motorEnabled && state == ST_IDLE_OFF && positionU == DATUM_U, "after the run: off, IDLE_OFF, at the datum");
  {
    auto v = lines();
    int stat_on = 0, bad_err = 0, wrong_phase = 0;
    long long first_block = 0, motor_on = 0;
    for (size_t i = mark; i < v.size(); ++i) {
      const std::string &l = v[i];
      if (l.find(",STAT,1,") != std::string::npos) ++stat_on;
      if (l.find(",STOP,") != std::string::npos) {
        if (field(l, 16) != "0") ++bad_err;
        const std::string ph = field(l, 15), blk = field(l, 4);
        if ((blk == "0" || blk == "1") != (ph == "W")) ++wrong_phase;
      }
      if (l.find(",EV,MOTOR_ON,") != std::string::npos) motor_on = atoll(field(l, 0).c_str());
      if (!first_block && l.find(",EV,BLOCK_START,") != std::string::npos) first_block = atoll(field(l, 0).c_str());
    }
    expect(stat_on >= 28 && stat_on <= 34, "STAT every ~60 s while energized (about 31)");
    expect(bad_err == 0, "every STOP has mscnt_err = 0");
    expect(wrong_phase == 0, "phase W for blocks 0-1, M for blocks 2-5");
    expect(first_block - motor_on >= 60000 && first_block - motor_on < 62000, "block 0 starts 60 s after MOTOR_ON");
    char t0[40];
    fmtLocal(t0, sizeof(t0), motor_on);
    printf("     MOTOR_ON at %s, %d STAT lines while on\n", t0, stat_on);
  }
  {
    auto v = lines();
    for (size_t i = mark; i < v.size(); ++i)
      if (v[i].find(",STOP,") != std::string::npos) { printf("     first STOP: %s\n", v[i].c_str()); break; }
  }

  printf("D. next night as RUNIN (warm-up 10, every 5; measure 10, every 5) via RUN edit while armed\n");
  feed("RUN 1 23:00 10 RUNIN 5 10 5");
  mark = lines().size();
  runFor(25.0 * 3600);                             // through 2026-12-09 23:00-23:20 and beyond
  expect(count(",EV,RUN_START,", mark) == 1 && count(",EV,BLOCK_START,", mark) == 4, "one run, 4 blocks (0,5 warm; 10,15 measure)");
  expect(count("FAULT", mark) == 0 && count("WARN_MSCNT", mark) == 0, "no FAULT, no WARN_MSCNT with the traverse");
  expect(count(",EV,CAMPAIGN_END,", mark) == 1, "CAMPAIGN_END after the second (last) night");
  expect(count(",STAT,0,", mark) >= 130 && count(",STAT,0,", mark) <= 150, "STAT every 10 min while off (about 140 in ~24 h)");
  expect(g_pulses > 0 && state == ST_IDLE_OFF && !motorEnabled, "idle and off afterwards");

  printf("E. HELLO replay, ABORT, rehome\n");
  {
    const uint32_t cut = seqNo - 20;
    g_out.clear();
    snprintf(cmd, sizeof(cmd), "HELLO %lu %lu %08lX", (unsigned long)bootNo, (unsigned long)cut, (unsigned long)bootTag);
    feed(cmd);
    runFor(1.0);
    auto v = lines();
    bool marker = !v.empty() && v[0].rfind("#REPLAY", 0) == 0;
    uint32_t firstSeq = v.size() > 1 ? (uint32_t)atol(field(v[1], 2).c_str()) : 0;
    expect(marker && firstSeq == cut + 1, "HELLO <boot> <seq> <tag>: #REPLAY, then lines from seq+1");
    printf("     %s\n", v.empty() ? "-" : v[0].c_str());
    g_out.clear();
    feed("HELLO 99 5 DEADBEEF");
    runFor(1.0);
    v = lines();
    expect(!v.empty() && v[0].find("from=1,") != std::string::npos, "unknown boot: replay from the oldest line");
  }
  {
    g_out.clear();
    // a run 20 min from now, armed while the position is valid; then the
    // position is lost as after a reboot (the campaign stays armed)
    const int64_t now = wallMs();
    const int32_t day = localDayOf(now);
    const int64_t lm = localMsOf(now) - (int64_t)day * 86400000LL;
    const int startMin = (int)((lm / 60000 + 20) % 1440);
    char d[12];
    fmtDate(d, sizeof(d), localDayOf(now + 20LL * 60000));
    snprintf(cmd, sizeof(cmd), "CAMPAIGN %s 1", d);
    feed(cmd);
    snprintf(cmd, sizeof(cmd), "RUN 1 %02d:%02d 10 HOLD 5 10 5", startMin / 60, startMin % 60);
    feed(cmd);
    feed("ARM");
    runFor(2.0);
    expect(armed, "armed with a valid position");
    positionValid = false;                          // as after a reboot
    runFor(1.5 * 3600);
    dumpEv(0, "E rehome events");
    expect(count(",EV,REHOMED,") == 1 && count(",EV,RUN_END,") == 1 && count("FAULT") == 0, "position invalid at the start: REHOMED, then the run");
  }
  {
    g_out.clear();
    const int64_t t0 = g_us;
    feed("RUNNOW 1 0 0 10 5");
    g_timed.push_back({t0 + 150LL * 1000000, "ABORT"});   // arrives inside block 0
    runFor(600);
    dumpEv(0, "E abort events");
    expect(count(",EV,ABORT,") == 1 && count(",EV,DISARM,") == 1 && !armed, "ABORT mid-block: one ABORT, DISARM");
    expect(!motorEnabled && state == ST_IDLE_OFF && positionU == DATUM_U, "finished the move, parked, de-energized");
    expect(count(",EV,BLOCK_END,") == 1 && count("ok=0") >= 1 && count(",EV,RUN_END,") == 1, "the aborted block is closed with ok=0, RUN_END follows");
  }
  {
    g_out.clear();
    g_gstat = 1;                                    // driver reset while off
    feed("STATUS");
    runFor(700);
    expect(count(",EV,DRIVER_RESET,") == 1 && count("during=off") == 1, "GSTAT reset while off: DRIVER_RESET during=off, config rewritten");
  }
  printf("F. the default night (RUN 1 03:00 120 HOLD 15 390 15), one full day of logging\n");
  {
    feed("SCHEDRESET");
    const int64_t now = wallMs();
    char d[12];
    fmtDate(d, sizeof(d), localDayOf(now) + 1);
    snprintf(cmd, sizeof(cmd), "CAMPAIGN %s 1", d);
    feed(cmd);
    runFor(1.0);
    if (!positionValid) {
      feed("HOME");
      runFor(400);
    }
    feed("ARM");
    runFor(1.0);
    // start counting at local midnight before the run, for exactly 24 h
    const int64_t t = wallMs();
    const int64_t toMidnight = 86400000LL - (localMsOf(t) - (int64_t)localDayOf(t) * 86400000LL);
    runFor((double)toMidnight / 1000.0);
    g_out.clear();
    runFor(86400.0);
    auto v = lines();
    size_t bytes = 0;
    long maxLate = 0, lateBlocks = 0;
    for (auto &l : v) {
      bytes += l.size() + 1;
      if (l.find(",EV,BLOCK_START,") != std::string::npos) {
        const size_t p = l.find("late_ms=");
        const long late = atol(l.c_str() + p + 8);
        if (late > 1000) ++lateBlocks;
        if (late > maxLate) maxLate = late;
      }
    }
    expect(count(",EV,BLOCK_START,") == 34 && count(",STOP,") == 170, "34 blocks and 170 STOP lines in the night");
    expect(count(",EV,RUN_END,") == 1 && count("FAULT") == 0 && count("WARN_MSCNT") == 0, "one run, no FAULT, no WARN_MSCNT");
    expect(lateBlocks == 1, "only block 0 starts late (after the 60 s motor-on wait)");
    printf("     one day: %zu lines, %zu bytes (%.0f kB); STAT %d, STOP %d, EV %d; largest block delay %ld ms\n",
           v.size(), bytes, bytes / 1024.0, count(",STAT,"), count(",STOP,"), count(",EV,"), maxLate);
    printf("     the 128 kB internal ring holds %.1f days of this; a 2 MB PSRAM ring %.0f days\n",
           131072.0 / bytes, 2097152.0 / bytes);
  }
  printf("\n%s (%d failed checks)\n", fails ? "FAILED" : "ALL CHECKS PASSED", fails);
  return fails ? 1 : 0;
}
