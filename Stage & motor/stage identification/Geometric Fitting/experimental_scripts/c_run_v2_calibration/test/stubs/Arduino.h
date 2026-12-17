#pragma once
// Host stubs for thermal_slope_v2: virtual clock, pins and USB serial.
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <algorithm>
#include <strings.h>
#include <string>
#define HIGH 1
#define LOW 0
#define INPUT 0x01
#define OUTPUT 0x03
#define INPUT_PULLUP 0x05
#define SERIAL_8N1 0x800001c
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
int digitalRead(uint8_t pin);
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);
uint32_t millis();
class HWCDC {
 public:
  void begin(unsigned long) {}
  void setTxTimeoutMs(uint32_t) {}
  void setRxBufferSize(size_t) {}
  explicit operator bool() const { return true; }
  int available();
  int read();
  int printf(const char *fmt, ...);
  int println(const char *s) { return printf("%s\n", s); }
  void flush() {}
};
extern HWCDC Serial;
class HardwareSerial {
 public:
  explicit HardwareSerial(int) {}
  void begin(unsigned long, uint32_t = 0, int = -1, int = -1) {}
};
// Arduino String, the calls longterm_v1 makes
class String {
  std::string s_;
 public:
  String() {}
  String(const char *c) : s_(c) {}
  String &operator=(const char *c) { s_ = c; return *this; }
  String &operator+=(const char *c) { s_ += c; return *this; }
  String &operator+=(char c) { s_ += c; return *this; }
  void reserve(size_t n) { s_.reserve(n); }
  const char *c_str() const { return s_.c_str(); }
  size_t length() const { return s_.size(); }
};
using std::max;
using std::min;
