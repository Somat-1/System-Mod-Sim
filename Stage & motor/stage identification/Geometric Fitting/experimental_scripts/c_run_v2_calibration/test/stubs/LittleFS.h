#pragma once
#include <Arduino.h>
#include <map>
#include <string>
// In-memory flash.  A write costs time and is illegal while pulses are queued.
extern std::map<std::string, std::string> g_files;
extern bool g_moving, g_flash_fail;
extern long g_writes, g_writes_moving;
extern uint64_t g_us;
class File {
  std::string *s_ = nullptr; size_t pos_ = 0;
  std::string dir_, name_; std::map<std::string, std::string>::iterator it_;
  bool isDir_ = false;
 public:
  File() {}
  File(std::string *s, const std::string &name) : s_(s), name_(name) {}
  static File dir(const std::string &d) { File f; f.isDir_ = true; f.dir_ = d + "/"; f.it_ = g_files.lower_bound(f.dir_); return f; }
  explicit operator bool() const { return s_ || isDir_; }
  size_t size() { return s_->size(); }
  const char *name() { return name_.c_str(); }
  int available() { return (int)(s_->size() - pos_); }
  int read() { return pos_ < s_->size() ? (unsigned char)(*s_)[pos_++] : -1; }
  size_t write(const uint8_t *b, size_t n) {
    if (g_flash_fail) return 0;
    ++g_writes; if (g_moving) ++g_writes_moving;
    s_->append((const char *)b, n); g_us += 60000; return n;
  }
  size_t read(uint8_t *b, size_t n) {
    n = std::min(n, s_->size() - pos_); memcpy(b, s_->data() + pos_, n); pos_ += n; return n;
  }
  File openNextFile() {
    if (it_ == g_files.end() || it_->first.compare(0, dir_.size(), dir_)) return File();
    File f(&it_->second, it_->first.substr(dir_.size())); ++it_; return f;
  }
  void close() {}
};
class LittleFSFS {
 public:
  bool begin(bool) { return true; }
  bool exists(const char *p) {
    if (g_files.count(p)) return true;
    std::string d = std::string(p) + "/"; auto it = g_files.lower_bound(d);
    return it != g_files.end() && !it->first.compare(0, d.size(), d);
  }
  bool mkdir(const char *) { return true; }
  bool remove(const char *p) { return g_files.erase(p) > 0; }
  bool rename(const char *a, const char *b) {
    if (!g_files.count(a)) return false; g_files[b] = g_files[a]; g_files.erase(a); return true;
  }
  File open(const char *p, const char *m) {
    if (!strcmp(p, "/tables")) return File::dir(p);
    if (*m == 'r' && !g_files.count(p)) return File();
    if (*m == 'w') g_files[p].clear();
    return File(&g_files[p], p);
  }
  size_t totalBytes() { return 1441792; }
  size_t usedBytes() { size_t n = 8192; for (auto &f : g_files) n += f.second.size(); return n; }
};
extern LittleFSFS LittleFS;
