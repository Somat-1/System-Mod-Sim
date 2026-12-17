#pragma once
#include <map>
#include <string>
extern std::map<std::string, std::string> g_nvs;
class Preferences {
 public:
  bool begin(const char *, bool) { return true; }
  size_t putString(const char *k, const char *v) { g_nvs[k] = v; return strlen(v); }
  size_t getString(const char *k, char *v, size_t n) {
    if (!g_nvs.count(k)) { if (n) v[0] = 0; return 0; }
    snprintf(v, n, "%s", g_nvs[k].c_str()); return g_nvs[k].size();
  }
  void end() {}
};
