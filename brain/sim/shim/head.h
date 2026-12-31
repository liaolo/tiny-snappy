// In place of the firmware's head.h (camera, microphone, speaker): sim/robot.py answers those addresses itself.
#pragma once
#include <Arduino.h>
static bool listening = false, talking = false;
inline void startHead() {}
inline void startCamera() {}
inline void startSound() {}
