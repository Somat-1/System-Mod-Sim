// Host simulation of longterm_v1 (MODE=CAL).  The sketch runs unchanged
// against a virtual clock, a stage with two end switches, a TMC2209 stub and an
// in-memory LittleFS.  Commands are sent when a pattern appears in the
// firmware's output, as an operator would.
//
//   ./sim <scenario> <ctable.csv> <crc32> [<bad tables: path crc ...>]
//   scenarios: full abort_cal abort_check upload_errors fault_switch
//              reset_wait flash_fail
// stdout: the firmware output, plus SIM lines (SIMPOS,<ms>,<pulses> every 2 s
// of motion and at every arrival) that are not part of the firmware's log.
#define SIM_HOST 1
#include "../firmware/longterm_v1/longterm_v1.ino"
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

uint64_t g_us = 0;
int64_t g_motor_pulses = 0;
uint8_t g_gstat = 0;
uint32_t g_drv_extra = 0;
bool g_uart_dead = false;
HWCDC Serial;
LittleFSFS LittleFS;
std::map<std::string, std::string> g_files, g_nvs;
bool g_moving = false, g_flash_fail = false;
long g_writes = 0, g_writes_moving = 0;
static std::string g_usb, g_rx;
static int g_dir = 1, g_en = 1, g_force_sw = 0;
static const int64_t PHYS0 = 50 * 1600, TRAVEL = 196416;   // 122.76 mm between the switches
static long g_pulses_disabled = 0;
static uint64_t g_last_trace = 0;

// A scenario is an ordered script: each step waits for a pattern in the
// firmware's USB output (after the point where the previous step fired), then
// sends its lines after a delay.
struct ScriptStep { std::string wait; double delay_s; std::vector<std::string> send; };
static std::vector<ScriptStep> g_script;
static size_t g_step = 0, g_from = 0, g_checked = 0;
static uint64_t g_fire_at = 0;
static bool g_armed = false;
uint32_t millis() { return (uint32_t)(g_us / 1000); }
void delay(uint32_t ms) { g_us += (uint64_t)ms * 1000; }
void delayMicroseconds(uint32_t us) { g_us += us; }
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t pin, uint8_t v) { if (pin == 8) g_dir = v ? 1 : -1; if (pin == 9) g_en = v; }
int digitalRead(uint8_t pin) {
  const int64_t x = PHYS0 + g_motor_pulses;
  if (pin == 10) return (x <= 0 || (g_force_sw & 1)) ? LOW : HIGH;
  if (pin == 11) return (x >= TRAVEL || (g_force_sw & 2)) ? LOW : HIGH;
  return HIGH;
}
static void inject(const std::string &what) {
  if (what == "@gstat_reset") g_gstat |= 1;
  else if (what == "@sw_neg_on") g_force_sw = 1;
  else if (what == "@sw_off") g_force_sw = 0;
  else if (what == "@ctrlc") g_rx += '\x03';
  else g_rx += what + "\n";
  printf("SIM,%u,inject,%s\n", millis(), what.substr(0, 60).c_str());
}
static void triggers() {
  if (g_step >= g_script.size()) return;
  ScriptStep &st = g_script[g_step];
  if (!g_armed) {
    if (g_usb.size() == g_checked && !st.wait.empty()) return;
    const size_t from = std::max(g_from, g_checked > st.wait.size() ? g_checked - st.wait.size() : 0);
    g_checked = g_usb.size();
    const size_t at = st.wait.empty() ? from : g_usb.find(st.wait, from);
    if (at == std::string::npos) return;
    g_armed = true;
    g_fire_at = g_us + (uint64_t)(st.delay_s * 1e6);
    g_from = at + st.wait.size();
  }
  if (g_us < g_fire_at) return;
  for (auto &l : st.send) inject(l);
  g_armed = false;
  g_from = std::max(g_from, g_usb.size());
  g_checked = g_from;
  ++g_step;
}
int HWCDC::available() { triggers(); return (int)g_rx.size(); }
int HWCDC::read() { if (g_rx.empty()) return -1; int c = (unsigned char)g_rx[0]; g_rx.erase(0, 1); return c; }
int HWCDC::printf(const char *fmt, ...) {
  char buf[2048];
  va_list ap; va_start(ap, fmt); int n = vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
  fputs(buf, stdout);
  g_usb += buf;
  return n;
}
static void trace(bool force) {
  if (force || g_us - g_last_trace >= 2000000) {
    g_last_trace = g_us;
    printf("SIMPOS,%u,%lld,%d\n", millis(), (long long)g_motor_pulses, g_en ? 0 : 1);
  }
}
esp_err_t rmt_new_tx_channel(const rmt_tx_channel_config_t *, rmt_channel_handle_t *) { return ESP_OK; }
esp_err_t rmt_new_copy_encoder(const rmt_copy_encoder_config_t *, rmt_encoder_handle_t *) { return ESP_OK; }
esp_err_t rmt_enable(rmt_channel_handle_t) { return ESP_OK; }
esp_err_t rmt_transmit(rmt_channel_handle_t, rmt_encoder_handle_t, const void *p, size_t bytes,
                       const rmt_transmit_config_t *) {
  const rmt_symbol_word_t *s = (const rmt_symbol_word_t *)p;
  const size_t n = bytes / sizeof(rmt_symbol_word_t);
  g_moving = true;
  for (size_t i = 0; i < n; ++i) g_us += s[i].duration0 + s[i].duration1;
  if (g_en) g_pulses_disabled += (long)n;
  g_motor_pulses += g_dir * (int64_t)n;
  trace(false);
  return ESP_OK;
}
esp_err_t rmt_tx_wait_all_done(rmt_channel_handle_t, int) { g_moving = false; trace(true); return ESP_OK; }

static std::vector<std::string> upload(const std::string &name, const std::string &path, const std::string &crc) {
  std::ifstream f(path);
  std::vector<std::string> lines;
  for (std::string l; std::getline(f, l);) lines.push_back(l);
  std::vector<std::string> out = {"TABLE BEGIN " + name + " " + std::to_string(lines.size()) + " " + crc};
  out.insert(out.end(), lines.begin(), lines.end());
  out.push_back("TABLE END");
  return out;
}
static void step(const std::string &wait, double delay_s, std::vector<std::string> send) {
  g_script.push_back({wait, delay_s, std::move(send)});
}
static std::vector<std::string> cat(std::vector<std::string> a, const std::vector<std::string> &b) {
  a.insert(a.end(), b.begin(), b.end());
  return a;
}

int main(int argc, char **argv) {
  const std::string sc = argc > 1 ? argv[1] : "full";
  const std::string ct = argc > 2 ? argv[2] : "", crc = argc > 3 ? argv[3] : "0";
  const std::vector<std::string> up = upload("ctable_v2", ct, crc);
  if (sc == "full") {                    // one CAL 0: warm-up ended by CAL, CAL 0 directly
    step("", 0, {"HOME"});
    step("SEQ_END,HOME,done", 5, {"CENTRE"});
    step("SEQ_END,CENTRE,done", 5, {"WARMUP"});
    step("RUNIN_START,WARMUP", 45 * 60, {"CAL"});
    step("EV,", 0, {});
    step("CAL_DONE", 30, {"STATUS", "LOGS", "LOGDUMP", "MOTOR OFF"});
  } else if (sc == "chain_abort") {
    step("", 0, {"HOME"});
    step("SEQ_END,HOME,done", 5, {"WARMUP"});
    step("RUNIN_START,WARMUP", 120, {"CAL 5", "CAL"});
    step("CAL 0 follows directly", 1, {"ABORT"});
    step("SEQ_END,WARMUP,abort", 5, {"STATUS"});
  } else if (sc == "upload_check") {     // the 1 h document: WARMUP 45, CAL 0, upload, CHECK 0
    step("", 0, {"HOME"});
    step("SEQ_END,HOME,done", 5, {"CENTRE"});
    step("SEQ_END,CENTRE,done", 5, {"WARMUP 45"});
    step("RUNIN_START,WARMUP", 60, {"STATUS", "CHECK", "PLAN"});              // only STATUS/PLAN act
    step("SEQ_END,WARMUP,done", 20, {"CAL 0"});
    step("RUN_BEGIN,1,U", 30, {"STATUS"});
    step(",WAIT_TABLE,", 10, {"TABLE INFO", "CHECK 0", "HOME", "TABLE BEGIN early 5 0", "WARMUP 40"});
    step("RUNIN_START,WARMUP", 20 * 60, {"STOP"});                           // the fit took 20 min
    step(",WAIT_TABLE,", 10, up);
    step("TABLE_OK ctable_v2", 1, {"TABLE ACTIVATE ctable_v2", "TABLE LIST"});
    step("# TABLE_ACTIVE,ctable_v2", 30, {"CHECK x", "CHECK 0"});
    step(",WAIT_TABLE,", 60, {"START_LONGTERM", "CAL 0", "DENSE 15"});
    step(",WAIT_TABLE,", 10, {"STATUS", "LOGS", "LOGDUMP"});
  } else if (sc == "abort_cal") {
    step("", 0, {"HOME"});
    step("SEQ_END,HOME,done", 5, {"CAL 30"});
    step("RUNIN_START,CAL", 10 * 60, {"ABORT"});
    step("SEQ_END,CAL,abort", 5, {"CHECK", "STOP", "CAL 1000", "CAL x", "WARMUP 10"});
    step("RUNIN_START,WARMUP", 100, {"STOP", "TABLE INFO"});
    step("SEQ_END,WARMUP,done", 5, {"CENTRE"});
    step("SEQ_END,CENTRE,done", 5, {"MOTOR OFF", "STATUS", "PLAN"});
  } else if (sc == "abort_check") {
    step("", 0, {"CAL 0"});
    step(",WAIT_TABLE,", 5, cat({"MOTOR OFF"}, up));
    step("TABLE_OK ctable_v2", 1, {"TABLE ACTIVATE ctable_v2", "CHECK 0"});
    step("RUN_BEGIN,3,C", 100, {"@ctrlc"});
    step("SEQ_END,CHECK,abort", 5, {"STATUS", "TABLE INFO"});
  } else if (sc == "upload_errors") {
    std::vector<std::string> s = {"MOTOR OFF"};
    s = cat(s, upload("bad_crc", ct, "0x12345678"));
    for (int i = 4; i + 2 < argc; i += 3) s = cat(s, upload(argv[i], argv[i + 1], argv[i + 2]));
    std::vector<std::string> shortBy1 = upload("short_count", ct, crc);
    shortBy1[0] = "TABLE BEGIN short_count " + std::to_string(shortBy1.size() - 3) + " " + crc;
    s = cat(s, shortBy1);
    s = cat(s, {"TABLE BEGIN bad/name 3 0", "TABLE ACTIVATE nosuch", "CHECK", "DENSE 117", "DENSE"});
    s = cat(s, up);
    step("", 0, {"HOME"});
    step("SEQ_END,HOME,done", 2, {"TABLE BEGIN early 5 0", "HOME"});        // motor on; HOME again is allowed
    step("SEQ_END,HOME,done", 5, s);
    step("TABLE_OK ctable_v2", 1, {"TABLE ACTIVATE ctable_v2", "TABLE LIST", "CHECK",
                                   "TABLE BEGIN late 56 0x0", "#a", "#b", "#c"});   // CHECK refused (READY); upload left hanging
    step("TABLE_ERR timeout", 2, {"STATUS"});
  } else if (sc == "boot_active") {
    std::ifstream f(ct);
    std::stringstream b;
    b << f.rdbuf();
    g_files["/tables/ctable_v2.csv"] = b.str();
    g_nvs["active"] = "ctable_v2";
    step("", 0, {"TABLE INFO", "CHECK", "DENSE 15", "MOTOR ON", "HOME"});
    step("SEQ_END,HOME,done", 5, {"DENSE 117", "DENSE 61.35"});
    step("DENSE_BEGIN", 60, {"STATUS"});
    step("SEQ_END,DENSE,done", 5, {"STATUS"});
  } else if (sc == "fault_switch") {
    step("", 0, {"CAL 0"});
    step("RUN_BEGIN,1,U", 120, {"@sw_neg_on"});
    step("FAULT latched", 1, {"@sw_off"});
    step("", 70, {"CAL", "HOME", "WARMUP", "STATUS"});
  } else if (sc == "reset_wait") {
    step("", 0, {"CAL 0"});
    step(",WAIT_TABLE,", 30, {"@gstat_reset"});
    step("FAULT latched", 5, {"CHECK", "HOME FORCE", "STATUS"});
  } else {
    fprintf(stderr, "unknown scenario %s\n", sc.c_str());
    return 2;
  }
  setup();
  const uint64_t limit = (uint64_t)(8.0 * 3600 * 1e6);
  uint64_t endAt = 0;
  while (g_us < limit) {
    loop();
    if (!endAt && g_step >= g_script.size() && g_rx.empty() && !busy) endAt = g_us + 300000000ULL;
    if (endAt && g_us >= endAt) break;
  }
  Out.flush();        // the firmware writes the RAM buffer every 5 s at standstill
  printf("SIM,%u,script_steps_done=%zu/%zu\n", millis(), g_step, g_script.size());
  // the flash log must hold exactly what went out over USB, apart from the
  // upload acks and LOGS/DUMP output, which go to USB only
  {
    std::string usbLog, dumped, line;
    std::istringstream in(g_usb);
    bool inDump = false, sawDump = false;
    while (std::getline(in, line)) {
      if (!line.compare(0, 13, "# DUMP_BEGIN,")) { inDump = sawDump = true; continue; }
      if (!line.compare(0, 11, "# DUMP_END,")) { inDump = false; continue; }
      if (inDump) { dumped += line + "\n"; continue; }
      if (!line.compare(0, 5, "# TL,") || !line.compare(0, 4, "LOG,") || !line.compare(0, 11, "# LOGS_DONE") ||
          !line.compare(0, 11, "# ERR,no_log")) continue;
      usbLog += line + "\n";
    }
    const std::string f = g_files["/log_000.log"];
    const bool dumpOk = !sawDump || (!dumped.empty() && !f.compare(0, dumped.size(), dumped));
    printf("FLASHCHECK,identical=%d,dump_prefix=%d,flash_bytes=%zu,usb_bytes=%zu,writes=%ld,writes_moving=%ld\n",
           f == usbLog, dumpOk ? 1 : 0, f.size(), usbLog.size(), g_writes, g_writes_moving);
  }
  printf("SIM,%u,end,scenario=%s,pulses_while_disabled=%ld,state=%s,homed=%d\n", millis(), sc.c_str(),
         g_pulses_disabled, STATE_NAMES[state], homed);
}
