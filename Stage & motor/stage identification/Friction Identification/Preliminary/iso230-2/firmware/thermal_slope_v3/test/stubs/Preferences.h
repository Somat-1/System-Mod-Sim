#pragma once
extern bool g_armed;
class Preferences {
 public:
  bool begin(const char *, bool) { return true; }
  bool getBool(const char *, bool) { return g_armed; }
  size_t putBool(const char *, bool v) { g_armed = v; return 1; }
  void end() {}
};
