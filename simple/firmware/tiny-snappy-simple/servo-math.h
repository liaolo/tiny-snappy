#pragma once
// Which servo is where, and joint angle -> pulse. No Arduino in here: tests/logic_test.cpp runs it.
#include "motion.h"

struct ServoDef {
  const char* joint;
  uint8_t channel;               // of the servo board
  int8_t dir;                    // +1: a longer pulse turns the joint towards +. The web page's "Flip" changes it
  int8_t centre;                 // the joint's angle at 1500 us, where its horn goes on
};
static const ServoDef SERVO_MAP[NJ] = {                               // in motion.h's order; channels and turning directions are Sesame's
  {"Front left hip", 2, -1, 45},  {"Front right hip", 0, +1, 45},  {"Rear left hip", 3, -1, -45},  {"Rear right hip", 1, +1, -45},
  {"Front left leg", 6, +1, 45},  {"Front right leg", 5, -1, 45},  {"Rear left leg", 7, -1, 45},   {"Rear right leg", 4, +1, 45}};

static const int TRIM_MAX = 12;  // degrees. A horn's teeth are about 17 apart, so more than this means: move the horn a tooth

inline int toMicros(int j, int8_t dir, float deg, int trim, int midUs, int usPer90) {
  float q = deg > LO[j] ? (deg < HI[j] ? deg : HI[j]) : LO[j];        // (not a number: the lower limit)
  float us = (dir * (q - SERVO_MAP[j].centre) + trim) * usPer90 / 90.0f;
  us = us < -usPer90 ? -usPer90 : (us > usPer90 ? usPer90 : us);
  return midUs + (int)lroundf(us);
}
// A servo moved by hand, 0-180 with 90 its middle. Which way it turns may still be unknown, so only as far as is safe both ways.
inline float byHand(int j, int8_t dir, int value) {
  float reach = fminf(SERVO_MAP[j].centre - LO[j], HI[j] - SERVO_MAP[j].centre), d = dir * (value - 90);
  return SERVO_MAP[j].centre + (d > reach ? reach : (d < -reach ? -reach : d));
}
