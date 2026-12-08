#pragma once
#include <Arduino.h>
class Preferences {
 public:
  bool begin(const char *name, bool readOnly = false, const char *partition_label = NULL) { return true; }
  size_t putUInt(const char *key, uint32_t value) { return 4; }
  uint32_t getUInt(const char *key, uint32_t defaultValue = 0) { return defaultValue; }
  size_t putBytes(const char *key, const void *value, size_t len) { return len; }
  size_t getBytes(const char *key, void *buf, size_t maxLen) { return 0; }
  size_t putBool(const char *key, bool value) { return 1; }
  bool getBool(const char *key, bool defaultValue = false) { return defaultValue; }
  size_t putShort(const char *key, int16_t value) { return 2; }
  int16_t getShort(const char *key, int16_t defaultValue = 0) { return defaultValue; }
};
