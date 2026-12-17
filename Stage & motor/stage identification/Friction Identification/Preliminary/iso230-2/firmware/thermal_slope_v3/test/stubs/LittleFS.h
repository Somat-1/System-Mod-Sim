#pragma once
#include <Arduino.h>
#include <map>
#include <string>
// In-memory flash. A write costs time and is illegal while pulses are queued.
extern std::map<std::string, std::string> g_files;
extern bool g_moving, g_flash_fail;
extern long g_writes, g_writes_moving;
extern uint64_t g_us;
class File {
  std::string *s_ = nullptr; size_t pos_ = 0;
 public:
  File() {}
  explicit File(std::string *s) : s_(s) {}
  explicit operator bool() const { return s_; }
  size_t size() { return s_->size(); }
  size_t write(const uint8_t *b, size_t n) {
    if (g_flash_fail) return 0;
    ++g_writes; if (g_moving) ++g_writes_moving;
    s_->append((const char *)b, n); g_us += 60000; return n;
  }
  size_t read(uint8_t *b, size_t n) {
    n = std::min(n, s_->size() - pos_); memcpy(b, s_->data() + pos_, n); pos_ += n; return n;
  }
  void close() {}
};
class LittleFSFS {
 public:
  bool begin(bool) { return true; }
  bool exists(const char *p) { return g_files.count(p); }
  File open(const char *p, const char *m) {
    if (*m == 'r' && !g_files.count(p)) return File();
    return File(&g_files[p]);
  }
  size_t totalBytes() { return 1441792; }
  size_t usedBytes() { size_t n = 8192; for (auto &f : g_files) n += f.second.size(); return n; }
};
extern LittleFSFS LittleFS;
