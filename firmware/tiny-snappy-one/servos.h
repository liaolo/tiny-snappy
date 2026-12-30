#pragma once
// 18 hobby servos on two PCA9685 boards. Everything stays off until wake() has staggered them on, and goes off by itself when
// this chip stops: OE (one wire to both boards) is held high by a 1k resistor to 3V3, and only a running program pulls it low.
// The boards keep sending their last pulses on their own, so without that wire's resistor a crash would leave the servos holding.
#include <Preferences.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <esp_task_wdt.h>
#include <hal/wdt_hal.h>
#include <soc/rtc.h>

#include "config.h"
#include "player.h"
#include "servo-map.h"

class Servos {
 public:
  int8_t trim[NJ] = {0};         // degrees, saved in flash
  int8_t dir[NJ];
  bool found[2] = {false, false};
  bool boardFound = false;       // both answer

  void begin() {
    gpio_set_level((gpio_num_t)SERVO_OE, 1);     // the level first, so that it is never low for a moment
    gpio_set_direction((gpio_num_t)SERVO_OE, GPIO_MODE_OUTPUT);
    for (int j = 0; j < NJ; j++) dir[j] = SERVO_MAP[j].dir;
    load();
    clearTests();
    Wire.begin(SERVO_SDA, SERVO_SCL, 400000);
    Wire.setTimeOut(10);                         // ms. A stuck wire must not hold up the 20 ms rhythm for long
    setUp();
  }

  bool on() const { return on_; }
  bool awake() const { return awake_ == NJ; }                       // every servo is powered up and following
  bool testing() const { for (int16_t t : test) if (t >= 0) return true; return false; }

  // Call every tick with the angles to hold and the player's `least`. Nothing reaches a servo without safeAngles(). While waking, one more servo joins every `stagger` ms.
  void write(const float* q, const float* least, uint32_t now) {
    if (!on_) {                                  // look for the boards now and then, so that a loose plug pushed in is noticed
      if (now - checked_ > 2000) { checked_ = now; setUp(); }
      return;
    }
    if (awake_ < NJ && now - lastWake_ >= stagger_) { awake_++; lastWake_ = now; }
    float want[NJ], safe[NJ], apart[2] = {0, 0};
    for (int j = 0; j < NJ; j++) want[j] = centring ? SERVO_MAP[j].centre / 1000.0f : q[j];
    safeAngles(SERVO_MAP, dir, want, centring ? apart : least, test, safe);
    uint16_t us[NJ] = {0};
    for (int j = 0; j < awake_; j++) us[j] = jointToMicros(SERVO_MAP[j], dir[j], safe[j], trim[j], SERVO_MID_US, SERVO_US_PER_90);
    bool ok = pulses(us);
    if (ok && now - checked_ > 500) { checked_ = now; ok = running(0) && running(1); }   // one that lost its power forgets everything
    bad_ = ok ? 0 : bad_ + 1;
    if (bad_ >= 5) { sleep(); fault = true; }    // a tenth of a second without an answer: off
  }
  bool centring = false;         // assembly: every servo at 1500 us
  bool fault = false;            // a servo board stopped answering while the servos were on
  int16_t test[NJ];              // by hand from the web page or the CLI: 0-180 degrees, held to what is safe; -1 = follow the movement
  void clearTests() { for (int16_t& t : test) t = -1; }

  void wake(uint32_t stagger = SOFT_START_STAGGER_MS) {
    if (on_) return;
    setUp();                                     // both boards fresh, every channel off, before OE lets anything out
    if (!boardFound) { fault = true; return; }
    fault = false;
    on_ = true; awake_ = 0; bad_ = 0; stagger_ = stagger; lastWake_ = millis() - stagger;
    digitalWriteOE(false);
  }
  void sleep() {
    digitalWriteOE(true);
    on_ = false; awake_ = 0; centring = false; clearTests();
    uint16_t none[NJ] = {0};
    pulses(none);
  }

  void save() {
    Preferences p;
    p.begin("servos", false);
    p.putBytes("trim", trim, NJ);
    p.putBytes("dir", dir, NJ);
    p.end();
  }

 private:
  bool on_ = false;
  int awake_ = 0, bad_ = 0;
  uint32_t lastWake_ = 0, checked_ = 0, stagger_ = SOFT_START_STAGGER_MS;

  static void digitalWriteOE(bool off) { gpio_set_level((gpio_num_t)SERVO_OE, off); }

  void load() {
    Preferences p;
    p.begin("servos", false);
    if (p.getBytesLength("trim") == NJ) p.getBytes("trim", trim, NJ);
    for (int8_t& t : trim) t = constrain(t, -TRIM_MAX, TRIM_MAX);
    if (p.getBytesLength("dir") == NJ) p.getBytes("dir", dir, NJ);
    p.end();
  }

  // ----- the PCA9685, by its data sheet: MODE1 0x00, MODE2 0x01, four bytes a channel from 0x06, PRESCALE 0xFE
  static const uint8_t AWAKE = 0x20, ASLEEP = 0x30;                 // both with "next register by itself"; no all-call address
  static bool put(int b, uint8_t reg, uint8_t v) {
    Wire.beginTransmission(PCA_ADDR[b]);
    Wire.write(reg); Wire.write(v);
    return Wire.endTransmission() == 0;
  }
  static bool running(int b) {                                      // still set up as we left it?
    Wire.beginTransmission(PCA_ADDR[b]);
    Wire.write((uint8_t)0x00);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(PCA_ADDR[b], (uint8_t)1) != 1) return false;
    return (Wire.read() & 0x7F) == AWAKE;
  }
  // Only while OE is high.
  void setUp() {
    for (int b = 0; b < 2; b++) {
      const uint8_t scale = (PCA_OSC_HZ + 4096UL * 50 / 2) / (4096UL * 50) - 1;       // 50 pulses a second
      found[b] = put(b, 0x00, ASLEEP) && put(b, 0xFE, scale) && put(b, 0x01, 0x04) && allOff(b) && put(b, 0x00, AWAKE);
    }
    delayMicroseconds(600);                                         // its clock needs 500 us
    boardFound = found[0] && found[1];
  }
  static bool allOff(int b) {
    Wire.beginTransmission(PCA_ADDR[b]);
    const uint8_t off[5] = {0xFA, 0, 0, 0, 0x10};                   // "all channels": fully off
    Wire.write(off, 5);
    return Wire.endTransmission() == 0;
  }
  // Every channel, every tick, so one lost message is put right 20 ms later. 0 = no pulse. About 2 ms for both boards.
  static bool pulses(const uint16_t* us) {
    bool ok = true;
    for (int b = 0; b < 2; b++) {
      uint8_t reg[1 + 4 * PCA_USED] = {0x06};
      for (int c = 0; c < PCA_USED; c++) reg[4 + 4 * c] = 0x10;     // fully off
      for (int j = 0; j < NJ; j++) {
        if (SERVO_MAP[j].board != b || !us[j]) continue;
        uint16_t t = (uint32_t)us[j] * 4096 / 20000;
        uint8_t* r = &reg[1 + 4 * SERVO_MAP[j].channel];
        r[2] = t & 255; r[3] = t >> 8;
      }
      Wire.beginTransmission(PCA_ADDR[b]);
      Wire.write(reg, sizeof(reg));
      ok &= Wire.endTransmission() == 0;
    }
    return ok;
  }
};

// Two watchdogs over the motion task. If it misses its turn for WATCHDOG_MS the first restarts the chip; the second is a timer of
// its own that works even if the rest of the chip hangs. A restart lets go of OE, the resistor pulls it high, the servos are off.
class Watchdogs {
 public:
  void begin() {                                                    // from the motion task
    esp_task_wdt_config_t c = {.timeout_ms = WATCHDOG_MS, .idle_core_mask = 0, .trigger_panic = true};
    if (esp_task_wdt_reconfigure(&c) != ESP_OK) esp_task_wdt_init(&c);
    esp_task_wdt_add(nullptr);
    wdt_hal_init(&rtc_, WDT_RWDT, 0, false);
    wdt_hal_write_protect_disable(&rtc_);
    wdt_hal_config_stage(&rtc_, WDT_STAGE0, (uint32_t)((uint64_t)rtc_clk_slow_freq_get_hz() * WATCHDOG_MS * 2 / 1000), WDT_STAGE_ACTION_RESET_SYSTEM);
    wdt_hal_enable(&rtc_);
    wdt_hal_write_protect_enable(&rtc_);
  }
  void feed() {
    esp_task_wdt_reset();
    wdt_hal_write_protect_disable(&rtc_);
    wdt_hal_feed(&rtc_);
    wdt_hal_write_protect_enable(&rtc_);
  }
 private:
  wdt_hal_context_t rtc_ = RWDT_HAL_CONTEXT_DEFAULT();
};
