#pragma once
#include <Arduino.h>
class TMC2209Stepper {
 public:
  TMC2209Stepper(Stream *SerialPort, float RS, uint8_t addr) {}
  void begin() {}
  uint8_t test_connection() { return 0; }
  void toff(uint8_t) {}
  void blank_time(uint8_t) {}
  void pdn_disable(bool) {}
  void mstep_reg_select(bool) {}
  void I_scale_analog(bool) {}
  void rms_current(uint16_t mA) {}
  void ihold(uint8_t) {}
  uint8_t ihold() { return 0; }
  void irun(uint8_t) {}
  uint8_t irun() { return 0; }
  void iholddelay(uint8_t) {}
  void TPOWERDOWN(uint8_t) {}
  void en_spreadCycle(bool) {}
  void TPWMTHRS(uint32_t) {}
  void intpol(bool) {}
  void semin(uint8_t) {}
  void TCOOLTHRS(uint32_t) {}
  void pwm_autoscale(bool) {}
  uint32_t CHOPCONF() { return 0; }
  void CHOPCONF(uint32_t) {}
  uint32_t GCONF() { return 0; }
  uint32_t DRV_STATUS() { return 0; }
  uint16_t MSCNT() { return 0; }
  uint8_t GSTAT() { return 0; }
  void GSTAT(uint8_t) {}
};
