// Host simulation of thermal_slope_v2: the sketch runs unchanged against a
// virtual clock, a stage with two end switches and a TMC2209 stub.
//   ./sim <scenario>     scenario: nominal abort_w blocknow abort_h reset_h
//                                  switch ot glitch
#include "../thermal_slope_v2.ino"
#include <string>
#include <vector>

uint64_t g_us = 0;
int64_t g_motor_pulses = 0;
uint8_t g_gstat = 0;
uint32_t g_drv_extra = 0;
bool g_uart_dead = false;
HWCDC Serial;
static int g_dir = 1, g_en = 1, g_force_sw = 0, g_glitch = 0;
static const int64_t PHYS0 = 50 * 1600, TRAVEL = 196416;   // 122.76 mm
static int64_t g_t0_us = -1;
static bool g_done = false;
static long g_pulses_disabled = 0;
static int64_t g_min = INT64_MAX, g_max = INT64_MIN;

struct Inject { double t_rel_s; std::string what; bool done; };
static std::vector<Inject> g_inj;
static std::string g_rx;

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
static void injections() {
  if (g_t0_us < 0) return;
  const double t = (double)((int64_t)g_us - g_t0_us) / 1e6;
  for (auto &j : g_inj) {
    if (j.done || t < j.t_rel_s) continue;
    j.done = true;
    printf("SIM,%u,inject,%s\n", millis(), j.what.c_str());
    if (j.what == "gstat_reset") g_gstat |= 1;
    else if (j.what == "ot") g_drv_extra |= 2;
    else if (j.what == "sw_neg_on") g_force_sw = 1;
    else if (j.what == "sw_off") g_force_sw = 0;
    else if (j.what == "glitch") g_glitch = 1;
    else if (j.what == "ctrlc") g_rx += '\x03';
    else g_rx += j.what + "\n";
  }
}
int HWCDC::available() { injections(); return (int)g_rx.size(); }
int HWCDC::read() { if (g_rx.empty()) return -1; int c = (unsigned char)g_rx[0]; g_rx.erase(0, 1); return c; }
int HWCDC::printf(const char *fmt, ...) {
  char buf[512];
  va_list ap; va_start(ap, fmt); int n = vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
  fputs(buf, stdout);
  if (strstr(buf, ",T0,") && g_t0_us < 0) g_t0_us = (int64_t)g_us;
  if (strstr(buf, ",RUN_END,")) g_done = true;
  return n;
}
esp_err_t rmt_new_tx_channel(const rmt_tx_channel_config_t *, rmt_channel_handle_t *) { return ESP_OK; }
esp_err_t rmt_new_copy_encoder(const rmt_copy_encoder_config_t *, rmt_encoder_handle_t *) { return ESP_OK; }
esp_err_t rmt_enable(rmt_channel_handle_t) { return ESP_OK; }
esp_err_t rmt_transmit(rmt_channel_handle_t, rmt_encoder_handle_t, const void *p, size_t bytes,
                       const rmt_transmit_config_t *) {
  const rmt_symbol_word_t *s = (const rmt_symbol_word_t *)p;
  const size_t n = bytes / sizeof(rmt_symbol_word_t);
  for (size_t i = 0; i < n; ++i) g_us += s[i].duration0 + s[i].duration1;
  if (g_en) g_pulses_disabled += (long)n;
  g_motor_pulses += g_dir * (int64_t)n;
  if (g_t0_us >= 0) { g_min = std::min(g_min, PHYS0 + g_motor_pulses); g_max = std::max(g_max, PHYS0 + g_motor_pulses); }
  return ESP_OK;
}
esp_err_t rmt_tx_wait_all_done(rmt_channel_handle_t, int) { return ESP_OK; }

int main(int argc, char **argv) {
  const std::string sc = argc > 1 ? argv[1] : "nominal";
  const double H = 3600, M = 60;
  if (sc == "abort_w") g_inj = {{40 * M, "ABORT"}};
  else if (sc == "blocknow") g_inj = {{45 * M, "BLOCKNOW"}, {45 * M + 7, "STATUS"},
                                     {10 * H + 15 * M, "BLOCKNOW"}, {10 * H + 15 * M + 30, "BLOCKNOW"}};
  else if (sc == "abort_h") g_inj = {{3 * H + 60, "ctrlc"}};
  else if (sc == "reset_h") g_inj = {{4.5 * H, "gstat_reset"}, {4.5 * H + 300, "RUN"}};
  else if (sc == "switch") g_inj = {{5 * H + 30, "sw_neg_on"}, {5 * H + 31, "sw_off"}};
  else if (sc == "ot") g_inj = {{12.5 * H, "ot"}};
  else if (sc == "glitch") g_inj = {{3.5 * H, "glitch"}};
  g_rx = "";
  setup();
  g_rx += "RUN\n";
  const uint64_t limit = (uint64_t)(21.0 * H * 1e6);
  uint64_t doneAt = 0;
  while (g_us < limit) {
    if (g_glitch && g_gstat == 0) { g_gstat = 1; g_glitch = 2; }
    loop();
    if (g_glitch == 2) { g_gstat = 0; g_glitch = 0; }
    if (g_done && !doneAt) doneAt = g_us;
    if (doneAt && g_us - doneAt > (uint64_t)(sc == "reset_h" ? 400e6 : 5e6)) break;
  }
  printf("SIM,%u,end,scenario=%s,pulses_while_disabled=%ld,phys_min_mm=%.3f,phys_max_mm=%.3f\n",
         millis(), sc.c_str(), g_pulses_disabled, g_min / 1600.0, g_max / 1600.0);
}
