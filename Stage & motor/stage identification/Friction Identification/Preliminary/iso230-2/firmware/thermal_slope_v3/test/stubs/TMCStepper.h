#pragma once
#include <Arduino.h>
// Driver stub: registers as the real chip reports them in the 8 Dec log.
extern int64_t g_motor_pulses;   // pulses emitted (signed by DIR)
extern uint8_t g_gstat;          // injected GSTAT bits
extern uint32_t g_drv_extra;     // injected DRV_STATUS bits
extern bool g_uart_dead;
class TMC2209Stepper {
  uint32_t chop_ = 0x10000053, gconf_ = 0x1C0;
  uint8_t irun_ = 0, ihold_ = 0, ifcnt_ = 0;
  void w() { ++ifcnt_; }
 public:
  TMC2209Stepper(HardwareSerial *, float, uint8_t) {}
  void begin() { w(); }
  uint8_t test_connection() { return g_uart_dead ? 1 : 0; }
  void toff(uint8_t) { w(); }
  void blank_time(uint8_t) { w(); }
  void pdn_disable(bool) { w(); }
  void mstep_reg_select(bool) { w(); }
  void I_scale_analog(bool) { w(); }
  void rms_current(uint16_t) { irun_ = 11; w(); }
  uint16_t rms_current() { return 397; }
  void ihold(uint8_t v) { ihold_ = v; w(); }
  uint8_t ihold() { return ihold_; }
  uint8_t irun() { return irun_; }
  void iholddelay(uint8_t) { w(); }
  uint8_t iholddelay() { return 0; }
  void TPOWERDOWN(uint8_t) { w(); }
  uint8_t TPOWERDOWN() { return 0; }
  void en_spreadCycle(bool) { gconf_ |= 4; w(); }
  void TPWMTHRS(uint32_t) { w(); }
  uint32_t TPWMTHRS() { return 0; }
  void intpol(bool) { w(); }
  void pwm_autoscale(bool) { w(); }
  void semin(uint8_t) { w(); }
  uint8_t semin() { return 0; }
  void TCOOLTHRS(uint32_t) { w(); }
  uint32_t TCOOLTHRS() { return 0; }
  uint32_t CHOPCONF() { return chop_; }
  void CHOPCONF(uint32_t v) { chop_ = v; w(); }
  uint16_t microsteps() { return 16; }
  uint32_t GCONF() { return gconf_; }
  uint32_t PWMCONF() { return 0xC1090024; }
  uint32_t IOIN() { return g_uart_dead ? 0 : 0x21000241; }
  uint8_t IFCNT() { return ifcnt_; }
  uint8_t GSTAT() { return g_gstat; }
  void GSTAT(uint8_t v) { g_gstat &= (uint8_t)~v; w(); }
  uint32_t DRV_STATUS() { return (11u << 16) | (1u << 31) | g_drv_extra; }
  uint16_t MSCNT() { return (uint16_t)((((8 + 16 * g_motor_pulses) % 1024) + 1024) % 1024); }
};
