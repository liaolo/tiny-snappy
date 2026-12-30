# Firmware for the simple Tiny Snappy (8 servos)

**Nobody has run this on a robot.** It compiles for the board's chip, its logic passes its tests, and its movements were simulated. The currents
below are estimates from data-sheet figures. That is what the table test is for: do it before you print a body.

## Before you buy

- **The camera board must say V1.1.** On V1.0 a diode sits in the GPIO44 line of the 4-pin plug, so it can't talk to the servo board at all.
  DFRobot's shop page says V1.1 is what it ships; with another seller, ask.
- **Buy the PCA9685 board with its pins already soldered on.** Adafruit's own one comes with loose pins that you have to solder.
- **Eye LEDs: white, blue or pure green.** Red and yellow ones would keep glowing when they should be dark.

## Wiring

| From | To |
|---|---|
| Power bank, 5 V 3 A | the screw terminal of the servo board (V+ and GND) |
| Servo board, channel 15, V+ and GND | the camera board's green VIN screw terminal (check + and -) |
| Camera board, 4-pin plug: 43, 44, GND, 3V3 | servo board: SDA, SCL, GND, VCC |
| Channels 0-3 | hips: front right, rear right, front left, rear left |
| Channels 4-7 | lower legs: rear right, front right, front left, rear left |
| Channels 8, 9 | right and left eye: long leg on V+, short leg on the signal pin |

Pins 43 and 44 are free while you flash: USB uses two others. Never connect anything of 5 V to the 4-pin plug.

## 1. Table test: `servo-bank-test`

Boards, bank and 8 loose servos, no body. Upload it, unplug the computer, press BOOT. It moves 1, 2, ... 8 servos, then all at once as hard as it
can, then waits three minutes to see whether the bank switches itself off. The start of the file explains the light signals.

- It fails in steps 1 to 8: this bank won't do. Try another cable first.
- It fails only in step 9: fine for the robot, but leave the speed at 80 %.
- It fails only in step 10: set `KEEP_BANK_AWAKE_S 10` in `config.h`.

## 2. The robot: `tiny-snappy-simple`

1. Copy `wifi-secrets.example.h` to `wifi-secrets.h` and type your own hotspot password and home WiFi in it.
2. Arduino IDE, esp32 by Espressif 4.0.0, board **ESP32S3 Dev Module**. Tools: *USB CDC On Boot* **Enabled**, *PSRAM* **OPI PSRAM**,
   *Flash Size* **16MB**, *Partition Scheme* **16M Flash (3MB APP/9.9MB FATFS)**. No extra library.
3. Upload. The page is at `http://tiny-snappy.local`, or `http://192.168.4.1` on its own hotspot. A picture: `http://tiny-snappy.local:83/frame`.
4. Page > Settings > Servo Setup > *Centre all servos*. Now put the horns on: front hips 45 degrees forward, rear hips 45 degrees back, feet 45 degrees out
   from straight down. Then trim and save. If a joint goes the wrong way, press *Flip*.

The program in `brain/` works with it as it is: `kind = "simple8"` in `brain/config.toml`.

## What it does

stand, sit, walk forward and backward, turn left and right, wave, dance, look left, right, up, down and around.

- The servos are off when it starts, and go off by themselves when it has sat down. It sits down after 8 seconds with nothing to do.
- It stops one second after the phone or the AI goes silent. After 30 seconds of walking it rests for a minute.
- **If the chip hangs, the servos keep holding for 1 to 2 seconds** until the watchdog restarts it. This board has no spare pin to cut them at once.
- While the microphone is on, the board's own light is on and the eyes never go fully dark.

## Current and speed (simulated: 24 robots of about 415 g, floors from slippery to rubber)

With 0.5 A added for the camera board (more than it should need):

| | usual peak | worst of 24 | speed |
|---|---|---|---|
| walking, 80 % (as it is set) | 2.2 A | 2.7 A | 57 mm/s |
| walking, 100 % | 2.5 A | 2.9 A | 71 mm/s |
| turning, 80 % | 2.3 A | 2.9 A | 26 degrees/s |
| turning, 100 % | 2.5 A | **3.0 A, at the limit** | 32 degrees/s |
| standing up | 2.5 A | 2.9 A | |
| Sesame's own walk, on the same robot | 4.4 A | 4.7 A | 80 mm/s |

It never fell over. If the servos need more than the data sheet says (0.9 A stalled, 0.25 A moving), the worst case is 3.4 A, over the bank's limit.

Running time with a 5000 mAh bank, calculated: a bit under 2 hours of pure walking, about 5 hours of AI use (15 % walking), about 10 hours sitting.

## Checks

`sh tests/run.sh` (logic), `sh compile.sh` (both sketches), `cd sim && SPEED=0.8 ../../../.venv/bin/python check.py` (all movements, after compiling
`trace.cpp`: `c++ -std=c++17 -O2 -o build/trace trace.cpp`). `sim/search.py` found the walk; `sim/sesame.py` is Sesame's own, for comparison.

The firmware derives from the [Sesame robot](https://github.com/dorianborian/sesame-robot) by Dorian Todd, Apache-2.0; its licence is in the sketch folder.
Pins: [DFRobot's wiki and schematic](https://wiki.dfrobot.com/dfr1154/) and [examples](https://github.com/DFRobot/DFR1154_Examples).
