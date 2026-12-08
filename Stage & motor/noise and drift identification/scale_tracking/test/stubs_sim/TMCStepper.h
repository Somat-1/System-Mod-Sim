#pragma once
#include <Arduino.h>
class TMC2209Stepper {
 public:
  TMC2209Stepper(Stream *SerialPort, float RS, uint8_t addr);
  void begin();
  uint8_t test_connection();
  void toff(uint8_t);
  void blank_time(uint8_t);
  void pdn_disable(bool);
  void mstep_reg_select(bool);
  void I_scale_analog(bool);
  void rms_current(uint16_t mA);
  void ihold(uint8_t);
  uint8_t ihold();
  void irun(uint8_t);
  uint8_t irun();
  void iholddelay(uint8_t);
  void TPOWERDOWN(uint8_t);
  void en_spreadCycle(bool);
  void TPWMTHRS(uint32_t);
  void intpol(bool);
  void semin(uint8_t);
  void TCOOLTHRS(uint32_t);
  void pwm_autoscale(bool);
  uint32_t CHOPCONF();
  void CHOPCONF(uint32_t);
  uint32_t GCONF();
  uint32_t DRV_STATUS();
  uint16_t MSCNT();
  uint8_t GSTAT();
  void GSTAT(uint8_t);
};
