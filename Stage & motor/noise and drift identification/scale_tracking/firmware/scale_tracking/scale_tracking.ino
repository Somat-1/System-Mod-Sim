/*
 * Scale-tracking campaign - ESP32-S3 + TMC2209 stage firmware.
 *
 * All code is in scale_tracking_fw.cpp (setup() and loop() included). It sits
 * in a .cpp file on purpose: the Arduino IDE generates prototypes for .ino
 * files and inserts them above the type declarations, which does not compile
 * for this sketch. Open this folder in the Arduino IDE and upload as usual.
 *
 * Board settings: see ../../README.md (ESP32S3 Dev Module, USB CDC On Boot
 * enabled, PSRAM enabled if the module has it). Library: TMCStepper.
 */
