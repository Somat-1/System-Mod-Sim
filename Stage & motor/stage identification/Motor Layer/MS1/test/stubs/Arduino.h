// Minimal Arduino-ESP32 (core 3.x) surface used by ms1.ino, for the offline
// compile and the closed-loop simulation. Definitions live in sim_ms1.cpp.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <algorithm>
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
unsigned long millis();
unsigned long micros();
class Stream {};
class HardwareSerial : public Stream {
 public:
  explicit HardwareSerial(uint8_t uart_nr) : nr_(uart_nr) {}
  void begin(unsigned long baud, uint32_t config = SERIAL_8N1, int8_t rxPin = -1,
             int8_t txPin = -1, bool invert = false, unsigned long timeout_ms = 20000UL,
             uint8_t rxfifo_full_thrhd = 120) {}
  int available();
  int read();
  size_t write(uint8_t);
  size_t write(const uint8_t *buffer, size_t size);
  size_t printf(const char *format, ...) __attribute__((format(printf, 2, 3)));
  size_t print(const char *s) { return write((const uint8_t *)s, strlen(s)); }
  size_t println(const char *s) { return print(s) + print("\n"); }
  size_t println() { return print("\n"); }

 private:
  uint8_t nr_;
};
extern HardwareSerial Serial;
using std::max;
using std::min;
