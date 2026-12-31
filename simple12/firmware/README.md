# Firmware for Tiny Snappy with 12 servos

**Nobody has run this on a robot.** Both programs compile, their logic passes its tests, and the movements were simulated.

| Folder | What it is |
|---|---|
| `tiny-snappy-12` | The robot: for the camera board, DFR1154 **V1.1** |
| `eye-screen` | The eyes: for the Waveshare ESP32-S3-LCD-3.16 |
| `tests`, `sim` | Checks on a computer. `sh tests/run.sh`, `sh compile.sh` |

## Channels of the servo board

| | Left | Right |
|---|---|---|
| Middle hip | 0 | 1 |
| Rear hip | 2 | 3 |
| Middle leg | 4 | 5 |
| Rear leg | 6 | 7 |
| Arm | 8 | 9 |
| Claw | 10 | 11 |

12 and 13 are free. On 14 and 15 only + and - are used, for the screen and the camera board. All other wires: [fasteners-and-wires.md](../fasteners-and-wires.md).

## Putting it on

1. In `tiny-snappy-12`, copy `wifi-secrets.example.h` to `wifi-secrets.h` and type your own passwords in it. Copy that file into `eye-screen` too. Git ignores both.
2. Arduino IDE, esp32 by Espressif 4.0.0, board **ESP32S3 Dev Module**, for both. *USB CDC On Boot* **Enabled**, *PSRAM* **OPI PSRAM**, *Flash Size* **16MB**,
   *Partition Scheme* **16M Flash (3MB APP/9.9MB FATFS)**. No extra library.
   - **Never plug a computer into the screen while its power plug is in.** First pull the screen's power plug from channel 14. On this screen the USB-C socket and the power plug are the same line, so the computer and the power bank would push against each other. The camera board has a separate diode for each input, so it doesn't have this problem.
   - The screen has a slide switch for its power. Slide it until the eyes light up, and leave it there.
3. The robot's page is `http://tiny-snappy.local`, or `http://192.168.4.1` on its own hotspot. A picture: `http://tiny-snappy.local:83/frame`.
   If the picture lies on its head, change `CAMERA_ROTATE` in `config.h`. If the eyes do, change `UPSIDE_DOWN` in `eye-screen.ino`.
4. Page > Settings > Servo Setup > *Centre all servos*, before any horn goes on. Then put the horns on with the joints like this, trim, and save:
   middle hips 6 degrees forward, rear hips 15 back, thighs 37 up, arms at 100 (72 is low in front, 180 straight up), claws shut.
   *Test* moves one joint a little. If it goes the wrong way, press *Flip*.
5. In `brain/config.toml` set `kind = "simple12"`.

## What it does

Sit, stand, forward, backward, left, right, dance, wave, pinch, claws up, claws down, look up, look down, sit on the dock, leave the dock.

**Limits:** end stops, speeds, and the three rules in [notes-locked.md](../notes-locked.md). They are applied last, to what goes to the servos, so every command is meant to pass them.
They don't cover everything: with a middle hip 12 to 14 degrees back and the rear hip on that side 3 to 4 degrees forward, the parts overlap in the 3D model, and the program still allows it. Its own walks don't go there.

**Heat and current:** servos wake one by one, and switch off when it sits. After 30 s of walking it rests for 60 s. It stops 1 s after the phone or the AI goes silent. In the
simulation the usual peak is 2.8 A, the worst robot reaches 3.5 A for a moment, and the bank is rated for 3 A. So the speed starts at 80 percent. It can't measure current.

**High steps, for rugs and cables:** off unless you switch it on: page > Settings > *High steps*, or `walks 1` over USB (`walks 0` is the usual walk; `DEFAULT_WALKS` in
`config.h` is what it starts with). It counts from the next walk on. It moves one foot at a time and leans away from the raised one. All in the simulation, at 80 percent speed:

| Forward, 24 varied robots, 591.7 g | Usual walk | High steps |
|---|---|---|
| Least foot lifts, usual / worst robot | 5.5 / 3.4 mm | 10.3 / 8.0 mm |
| Over a 5 mm rug edge | 15 of 24 | 24 of 24 |
| Peak at that edge, usual / worst | 3.7 / 4.6 A | 2.5 / 3.1 A |
| Peak on a flat floor, usual / worst | 2.5 / 2.9 A | 2.3 / 2.9 A |
| Speed | 28 mm/s | 11 mm/s |

It is slow: about 33 cm before the 30 s walking limit. Only forward has high steps. Backward and turning stay as usual, as no good high-step way was found: **backward it can't cross even
a 3 mm edge**, so turn around on a rug. On the dock and on the line into it, it always walks as usual. Edges were taken as hard and fixed; a real rug is soft and may slip or fold.
To repeat: `sim/rug.py`, `sim/search.py`, `sim/pick.py`.

**Dock:** it sits down with claws up and shut. On the dock it can only walk backward, 15 cm in one go. It remembers through a restart that it is docked, and then stays still with
its servos off. If you put it there by hand, press *I put it on the dock*.

**Charging:** the robot can't feel it, as no wire tells it. Look at the bank's lights. If they are off, press `n` in the brain program: it backs out and tries again, twice at most.
A smart plug that measures power could do this by itself: `mind.charging` is the place for it.

**Going home:** press `h` in the brain program, or let the AI ask for it. How it finds the way: [finding-the-dock.md](../finding-the-dock.md).

**If the chip hangs**, the servos hold for 1 to 2 seconds until the watchdog restarts it.

## Only a real robot can show

- Whether the screen starts, and which way up. The start-up table is the maker's, but its two pages disagree about one pin, so both are driven.
- Whether the motion chip answers over the shared wires while the servos run.
- Servo directions, real currents and heat, whether the bank holds 5 V, and whether it charges while the robot is on.
- The camera's real lens, colours and focus. Measure `PER_RADIAN` in `brain/snappy/dock.py` before trusting distances.
- Grip, rugs, and whether it really sits down on the contacts.

## Taken from others

Parts of the robot program come from [Sesame](https://github.com/dorianborian/sesame-robot) by Dorian Todd, by way of `simple/firmware`. The screen's start-up table comes from
[Waveshare](https://github.com/waveshareteam/ESP32-S3-LCD-3.16). Both are Apache-2.0.
