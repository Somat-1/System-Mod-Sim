// The TMCStepper (0.7.x) calls ms1.ino makes, with the library's signatures.
// Definitions (a TMC2209 register model) live in sim_ms1.cpp.
#pragma once
#include <Arduino.h>
class TMC2209Stepper {
 public:
  TMC2209Stepper(Stream *SerialPort, float RS, uint8_t addr);
  void begin();
  uint32_t GCONF();
  void GCONF(uint32_t input);
  uint32_t CHOPCONF();
  void CHOPCONF(uint32_t input);
  void IHOLD_IRUN(uint32_t input);
  void TPOWERDOWN(uint8_t input);
  void TPWMTHRS(uint32_t input);
  void TCOOLTHRS(uint32_t input);
  void COOLCONF(uint16_t input);
  uint8_t GSTAT();
  void GSTAT(uint8_t input);
  uint8_t IFCNT();
  uint32_t IOIN();
  uint32_t PWMCONF();
  uint32_t DRV_STATUS();
  uint16_t MSCNT();
  uint32_t MSCURACT();
  bool CRCerror = false;

 protected:
  // as in the library, including its rejection of a valid reply with CRC 0
  virtual uint32_t read(uint8_t addr);
  uint8_t calcCRC(uint8_t datagram[], uint8_t len);
  uint64_t _sendDatagram(uint8_t datagram[], const uint8_t len, uint16_t timeout);
};
