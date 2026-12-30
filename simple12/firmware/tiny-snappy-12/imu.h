#pragma once
// The motion chip (QMI8658) of the screen board. It hangs on the same two wires as the servo board, so this board can read it. The screen board must leave
// those wires alone (eye-screen never touches them). Missing or unplugged: everything still works, only without steering by gyroscope.
// Register numbers: the maker's library, github.com/waveshareteam/ESP32-S3-LCD-3.16 (examples/arduino/libraries/SensorLib). Not tried on the real chip.
#include <Wire.h>

#include "config.h"
#include "place.h"

class Imu {
 public:
  bool found = false;
  Gyro gyro;
  // Every tick, from the motion task, which alone uses the two wires
  void tick(bool still, uint32_t now) {
    if (!found) {
      if (tried_ && now - tried_ < GYRO_MISSING_MS) return;
      tried_ = now | 1;
      found = start(0x6B) || start(0x6A);
      gyro.lost();
      return;
    }
    uint8_t b[12];
    if (!get(0x35, b, 12)) {
      if (++bad_ > 5) { found = false; gyro.lost(); }
      gyro.rate = 0;
      return;
    }
    bad_ = 0;
    float g[3], w[3];
    for (int i = 0; i < 3; i++) {
      g[i] = (int16_t)(b[2 * i] | b[2 * i + 1] << 8) / 8192.0f;       // 4 g = 32768
      w[i] = (int16_t)(b[6 + 2 * i] | b[7 + 2 * i] << 8) / 128.0f;    // 256 degrees a second = 32768
    }
    gyro.feed(g, w, still);
  }

 private:
  uint8_t at_ = 0x6B;
  int bad_ = 0;
  uint32_t tried_ = 0;
  bool put(uint8_t reg, uint8_t v) {
    Wire.beginTransmission(at_);
    Wire.write(reg); Wire.write(v);
    return Wire.endTransmission() == 0;
  }
  bool get(uint8_t reg, uint8_t* to, int n) {
    Wire.beginTransmission(at_);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(at_, (uint8_t)n) != n) return false;
    for (int i = 0; i < n; i++) to[i] = Wire.read();
    return true;
  }
  bool start(uint8_t at) {
    at_ = at;
    uint8_t who = 0;
    if (!get(0x00, &who, 1) || who != 0x05) return false;
    return put(0x08, 0x00) &&                                         // both sensors off while they are set up
           put(0x02, 0x40) &&                                         // CTRL1: the register number counts up by itself, low byte first
           put(0x03, 0x15) &&                                         // CTRL2: 4 g, 224 readings a second
           put(0x04, 0x45) &&                                         // CTRL3: 256 degrees a second, 224 readings
           put(0x06, 0x55) &&                                         // CTRL5: both smoothed to about 12 Hz, as it is read 50 times a second
           put(0x08, 0x03);                                           // CTRL7: both on
  }
};
