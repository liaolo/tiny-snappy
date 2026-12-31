#pragma once
#include <Arduino.h>
// Tiny Snappy, the one with 12 servos: everything you may want to change is here.

// --- WiFi. The robot makes its own network, and whoever knows its password can move the robot. So there is no ready-made
// one: copy wifi-secrets.example.h to wifi-secrets.h and type your own there (git ignores that file).
#define AP_SSID "Tiny-Snappy"
#if __has_include("wifi-secrets.h")
#include "wifi-secrets.h"
#else
#error "Choose your own WiFi password first: copy wifi-secrets.example.h to wifi-secrets.h (same folder) and fill it in."
#define AP_PASS "not chosen yet"
#endif
#ifndef NETWORK_SSID
#define NETWORK_SSID ""
#define NETWORK_PASS ""
#endif
constexpr bool samePass(const char* a, const char* b) { return *a == *b && (!*a || samePass(a + 1, b + 1)); }
static_assert(sizeof(AP_PASS) > 8 && sizeof(AP_PASS) <= 64, "AP_PASS in wifi-secrets.h must be 8 to 63 characters long.");
static_assert(!samePass(AP_PASS, "12345678") && !samePass(AP_PASS, "choose your own"), "Choose your own AP_PASS in wifi-secrets.h: this one is public.");
#define ENABLE_NETWORK_MODE true    // join the home network too, if wifi-secrets.h names one
#define HOSTNAME "tiny-snappy"      // http://tiny-snappy.local
#define HOTSPOT_OFF_MS 60000UL      // on your home WiFi, and nobody on the robot's own: that one goes off. It comes back when the home WiFi is lost. 0 = never off

// --- DFRobot DFR1154, hardware V1.1 (printed on the board). NOT V1.0: a diode in its plug's GPIO44 line lets the chip only
// listen there, so it can't talk to the servo board.
#define SERVO_SDA 43                // Gravity plug "43". The chip chatters on this pin while it starts: harmless on SDA
#define SERVO_SCL 44                // Gravity plug "44". Plug + (3.3 V, an output) to VCC of the servo board, - to GND
#if !ARDUINO_USB_CDC_ON_BOOT
#error "Tools > USB CDC On Boot > Enabled. Otherwise the serial monitor uses the two wires of the servo board."
#endif

// --- Servo board (PCA9685, address 0x40, all A pads open). Which servo is on which channel: servos.h
#define PCA_ADDR 0x40
#define PCA_OSC_HZ 25000000UL       // nominal; if a servo tester reads other than 1500 us in centre mode, scale this
// Channels 14 and 15: nothing on their signal pins. Their + and - feed the screen and this board

// --- Servo behaviour. The walk itself is gait.h, its limits are in motion.h and always hold
#define DEFAULT_WALKS 0             // 0: the usual walks. 1: high steps, slower, for rugs and cables. 2: gentle walk, as fast as usual with lower current peaks, smooth floors only. 3: sprint, if allowed below. The web page can change it until the next restart
#define ALLOW_SPRINT 0              // 1: the sprint may be chosen too. It pulls more than a 3 A bank gives, so only with a stronger supply that you have measured
#define GENTLE_MOVES 0              // 1: stand up, and step in and out of the walking crouch, in the way that strains the servos less. On the dock always as before
#define DEFAULT_SPEED 0.8f          // 0.5 to 1; the web page can change it. 1 only after your bank held its 5 V with everything moving
#define SERVO_MID_US 1500
#define SERVO_US_PER_90 1000        // MG90S "180 degree": 500-2500 us end to end. Check yours, some are 900
#define WAKE_STAGGER_MS 300         // one servo wakes at a time and gets there before the next one: a waking servo may pull 0.7 A
#define KEEP_ASKING_MS 1000UL       // a walk or dance stops this long after the last time it was asked for
#define LONGEST_WALK_MS 30000UL     // after this much walking or dancing...
#define WALK_REST_MS 60000UL        // ...it sits this long, servos off
#define SETUP_OFF_MS 120000UL       // "Centre all servos" and "Test" switch the servos off after this long untouched
#define READY_REST_MS 5000UL        // waiting in its walking crouch this long: it stands up straight, claws down
#define READY_AI_MS 15000UL         // the same while the AI drives: it looks and thinks there. Then it sits down
#define DOCK_EXIT_MM 130            // walking backward this far off the dock's pad: it may move freely again
#define IDLE_REST_MS 8000UL         // standing or looking with nothing to do this long: down on its belly
#define IDLE_DETACH_MS 400UL        // sitting this long: servos off
#define WATCHDOG_MS 1000            // the program stuck this long: restart, which switches the servos off
#define KEEP_BANK_AWAKE_S 0         // many power banks switch off when little is drawn. If yours does, put 10: while it rests off the dock, one
                                    // rear leg servo twitches a little every 10 s

// --- The AI on your computer (brain/). It may move the robot only after a person allows it (web page or its keyboard).
#define BRAIN_SILENT_MS 1000UL      // nothing heard from it for this long: stop
#define BRAIN_MAX_MOVE_MS 4000UL    // the longest walk or dance it can ask for at once
#define BRAIN_MAX_ERRAND_MS 30000UL // the longest that "walk 300 mm" or "turn 90 degrees" may take before it is stopped
#define PERSON_HOLD_MS 20000UL      // after a person moves the robot, the AI waits this long

// --- Camera. The separate one between the claws: OV2640 or OV5640, 24 pins, 75 mm ribbon, 120 degrees. The board stands on its side in the body,
// so its picture is turned a quarter. Look at http://tiny-snappy.local:83/frame, then set:
#define CAMERA_FLIP 0               // 1: the picture is upside down
#define CAMERA_MIRROR 0             // 1: left and right are swapped (writing is mirrored)
#define CAMERA_ROTATE 90            // 0, 90, 180 or 270: turned clockwise, by the program on the computer. If it then stands on its head: 270
#define CAMERA_QUALITY 12           // by the camera: 10 = best, 30 = small files

// --- Sound
#define MIC_GAIN 8                  // 1-32; lower it if loud speech crackles
#define SPEAKER_VOLUME 70           // percent, the loudest it may ever be

// --- The screen board with the eyes (eye-screen/). Told what to show over the home WiFi. Its motion chip hangs on the servo board's two wires
#define EYES_PORT 8312              // UDP; the same number as in eye-screen/eye-screen.ino
#define GYRO_MISSING_MS 3000UL      // look for the motion chip again this often while it is missing
