// Closed-loop host simulation of ms1.ino.  A virtual stage (pulses move a
// carriage between two end switches) and a TMC2209 register model: write-only
// registers raise IFCNT, CS_ACTUAL follows IHOLD, and MSCNT behaves as the
// rerun log shows, an internal 1/256 count read out at step/2 + k*step at a
// coarse MRES (283 -> 280 at 1/16, 284 at 1/32, 282 at 1/64).  A fake clock
// advances with delays, step periods and UART transactions.  Built to
// WebAssembly by run_tests.py; argv[1] picks the scenario; the firmware's
// serial output goes to stdout for run_tests.py to check.
#include <string>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include "Arduino.h"
#include "TMCStepper.h"
#include "driver/rmt_tx.h"

static int64_t g_us = 3000000;
static int g_en = 1, g_dir = 1;
static long g_pos = 1280000;                 // carriage, 1/256 counts from the negative trigger
static const long TRAVEL_U = 3141120;        // 122.7 mm between the trigger points
static int g_int = 523;                      // TMC internal 1/256 microstep count
static int g_sense = 1;                      // MSCNT sense of DIR high
static std::string g_out, g_in;
static long g_seq_pulses = -1;               // pulses since SEQ_START (-1 before)
static long g_lose_at = -1;                  // drop this pulse (counted after SEQ_START)
static bool g_cs_freeze = false;             // CS_ACTUAL ignores writes of CS != 11
static uint8_t g_version = 0x21;
static bool g_hold_seen = false, g_auto_n = true;
static int64_t g_n_at = -1, g_ctrlc_after_start_us = -1, g_seq_start_us = -1;

static void uart(int64_t us) { g_us += us; }
void delay(uint32_t ms) { g_us += (int64_t)ms * 1000; }
void delayMicroseconds(uint32_t us) { g_us += us; }
unsigned long millis() { return (unsigned long)(g_us / 1000); }
// every clock read costs 1 us, so the firmware's final busy-wait before a deadline ends
unsigned long micros() { return (unsigned long)(++g_us); }
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t pin, uint8_t v) {
  if (pin == 9) g_en = v;
  if (pin == 8) g_dir = v;
}
int digitalRead(uint8_t pin) {
  if (pin == 10) return g_pos <= 0 ? LOW : HIGH;
  if (pin == 11) return g_pos >= TRAVEL_U ? LOW : HIGH;
  return HIGH;
}

HardwareSerial Serial(0);
int HardwareSerial::available() {
  if (nr_ != 0) return 0;
  if (g_hold_seen && g_auto_n && g_n_at < 0) g_n_at = g_us + 45000000;   // operator: 45 s
  if (g_n_at >= 0 && g_us >= g_n_at) {
    g_in += "n";
    g_n_at = -2;
    g_hold_seen = false;
  }
  if (g_ctrlc_after_start_us >= 0 && g_seq_start_us >= 0 &&
      g_us >= g_seq_start_us + g_ctrlc_after_start_us) {
    g_in += "\x03";
    g_ctrlc_after_start_us = -1;
  }
  return (int)g_in.size();
}
int HardwareSerial::read() {
  if (nr_ != 0 || g_in.empty()) return -1;
  const int c = (unsigned char)g_in[0];
  g_in.erase(0, 1);
  return c;
}
size_t HardwareSerial::write(uint8_t c) {
  g_out += (char)c;
  return 1;
}
size_t HardwareSerial::write(const uint8_t *b, size_t n) {
  if (n >= 7 && memcmp(b, "# HOLD,", 7) == 0) g_hold_seen = true;
  if (n >= 12 && memcmp(b, "# SEQ_START,", 12) == 0) {
    g_seq_pulses = 0;
    g_seq_start_us = g_us;
  }
  g_out.append((const char *)b, n);
  return n;
}
size_t HardwareSerial::printf(const char *format, ...) {
  char buf[1024];
  va_list ap;
  va_start(ap, format);
  const int n = vsnprintf(buf, sizeof(buf), format, ap);
  va_end(ap);
  return write((const uint8_t *)buf, n > 0 ? (size_t)n : 0);
}

// ---------------------------------------------------------------- TMC2209
static uint32_t g_gconf = 0x101, g_chop = 0x10000053, g_pwm = 0xC10D0024;
static uint8_t g_ifcnt = 0, g_gstat = 0x01, g_cs = 16;
static int mresStep() { return 1 << ((g_chop >> 24) & 0x0F); }
static void wr() { uart(800); ++g_ifcnt; }
static void rd() { uart(1200); }
TMC2209Stepper::TMC2209Stepper(Stream *, float, uint8_t) {}
void TMC2209Stepper::begin() { wr(); g_gconf |= 0xC0; }
uint32_t TMC2209Stepper::GCONF() { rd(); return g_gconf & 0x3FF; }
void TMC2209Stepper::GCONF(uint32_t v) { wr(); g_gconf = v & 0x3FF; }
uint32_t TMC2209Stepper::CHOPCONF() { rd(); return g_chop; }
void TMC2209Stepper::CHOPCONF(uint32_t v) { wr(); g_chop = v; }
void TMC2209Stepper::IHOLD_IRUN(uint32_t v) {
  wr();
  const uint8_t ihold = (uint8_t)(v & 0x1F);
  if (!(g_cs_freeze && ihold != 11)) g_cs = ihold;
}
void TMC2209Stepper::TPOWERDOWN(uint8_t) { wr(); }
void TMC2209Stepper::TPWMTHRS(uint32_t) { wr(); }
void TMC2209Stepper::TCOOLTHRS(uint32_t) { wr(); }
void TMC2209Stepper::COOLCONF(uint16_t) { wr(); }
uint8_t TMC2209Stepper::GSTAT() { rd(); return g_gstat; }
void TMC2209Stepper::GSTAT(uint8_t v) { wr(); g_gstat &= (uint8_t)~v; }
uint8_t TMC2209Stepper::IFCNT() { rd(); return g_ifcnt; }
uint32_t TMC2209Stepper::IOIN() { rd(); return (uint32_t)g_version << 24 | 0x40; }
uint32_t TMC2209Stepper::PWMCONF() { rd(); return g_pwm; }
uint32_t TMC2209Stepper::DRV_STATUS() { rd(); return (1UL << 31) | ((uint32_t)g_cs << 16); }
uint16_t TMC2209Stepper::MSCNT() {
  rd();
  const int s = mresStep();
  if (s == 1) return (uint16_t)g_int;
  return (uint16_t)(((g_int / s) * s + s / 2) % 1024);
}
uint32_t TMC2209Stepper::MSCURACT() { rd(); return 0x00F700F7; }

// ---------------------------------------------------------------- RMT
esp_err_t rmt_new_tx_channel(const rmt_tx_channel_config_t *, rmt_channel_handle_t *) { return ESP_OK; }
esp_err_t rmt_new_copy_encoder(const rmt_copy_encoder_config_t *, rmt_encoder_handle_t *) { return ESP_OK; }
esp_err_t rmt_enable(rmt_channel_handle_t) { return ESP_OK; }
esp_err_t rmt_transmit(rmt_channel_handle_t, rmt_encoder_handle_t, const void *payload, size_t bytes,
                       const rmt_transmit_config_t *) {
  const rmt_symbol_word_t *s = (const rmt_symbol_word_t *)payload;
  const size_t n = bytes / sizeof(rmt_symbol_word_t);
  for (size_t i = 0; i < n; ++i) {
    g_us += s[i].duration0 + s[i].duration1;
    if (g_seq_pulses >= 0 && g_seq_pulses++ == g_lose_at) continue;   // a lost pulse
    const int d = g_dir ? 1 : -1;
    const int step = mresStep();
    g_int = ((g_int + g_sense * d * step) % 1024 + 1024) % 1024;
    if (!g_en) g_pos += d * step;
  }
  return ESP_OK;
}
esp_err_t rmt_tx_wait_all_done(rmt_channel_handle_t, int) { return ESP_OK; }

#include "../firmware/ms1/ms1.ino"

// ---------------------------------------------------------------- harness
static void feed(const std::string &s) {
  g_in += s;
  while (!g_in.empty()) loop();
}
static void mark(const char *what) {
  char buf[256];
  snprintf(buf, sizeof(buf),
           "\n## SIM,%s,t_s=%.1f,g_pos=%ld,positionU=%ld,g_int=%d,mscnt=%u,en=%d,cs=%u\n", what,
           (double)g_us / 1e6, g_pos, (long)positionU, g_int,
           (unsigned)((g_int / mresStep()) * mresStep() + (mresStep() > 1 ? mresStep() / 2 : 0)) % 1024,
           g_en, g_cs);
  g_out += buf;
}

int main(int argc, char **argv) {
  const std::string sc = argc > 1 ? argv[1] : "real";
  if (sc == "dry") { g_sense = -1; g_int = 77; g_pos = 2100000; }
  if (sc == "lost_pulse") { g_lose_at = 4000000; }
  if (sc == "cs_stuck") { g_cs_freeze = true; }
  if (sc == "bad_version") { g_version = 0x20; }
  if (sc == "ctrl_c") { g_ctrlc_after_start_us = 300000000; }
  g_out += "## SCENARIO," + sc + "\n";
  setup();
  mark("boot");
  if (sc == "bad_version") {
    feed("h");
    mark("end");
  } else if (sc == "dry") {
    feed("d");
    mark("end");
  } else {
    feed("r");                                   // refused: not homed
    feed("h");
    mark("homed");
    feed("r");                                   // refused: gates
    feed(":E 150\n:I passive\n:Q sim 15mm=80% 60mm=81% 105mm=79%\n");
    feed("1");
    feed("2");
    feed("3");
    mark("quality_positions");
    feed("r");
    mark("end");
    feed("s");
  }
  fwrite(g_out.data(), 1, g_out.size(), stdout);
  return 0;
}
