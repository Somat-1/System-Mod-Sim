/* Types of longterm_v1, in a header so the Arduino prototype generator sees them. */
#pragma once
#include <stdint.h>

constexpr uint8_t TABLE_MAX_STOPS = 64;

struct TStop {
  uint8_t target;
  int8_t dir;
  int32_t stepNom, stepCmd;
  float corrUm, roundUm;
};
struct Table {
  char name[25];
  char modelSha[65];
  char kappa[24];
  char beta0[24];
  char kind[4];
  uint32_t crc;
  uint16_t lines;
  uint8_t n;
  TStop s[TABLE_MAX_STOPS];
  bool valid;
};

enum State : uint8_t { S_IDLE, S_READY, S_CAL, S_WAIT_TABLE, S_CHECK, S_DENSE, S_WARMUP, S_HOMING, S_FAULT };
static const char *const STATE_NAMES[] = {"IDLE", "READY", "CAL", "WAIT_TABLE", "CHECK", "DENSE", "WARMUP", "HOMING", "FAULT"};
