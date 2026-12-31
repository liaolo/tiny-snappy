# COPY of the 12-servo firmware, with two extra ways of walking

A trial copy of `simple12/firmware`. **The robot's real firmware was not touched, and nobody has run this on a robot.** Simulation only.

| Way of walking | How to choose it | What it is |
|---|---|---|
| Usual (default) | `walks 0`, or Settings on the page | Exactly the old walk: 9 simulated hours, every angle the same bit for bit |
| High steps | `walks 1` | The old high steps. A middle hip now gives way a little earlier, at most 1.4 degrees of difference |
| Gentle walk | `walks 2` | As fast as the usual walk, but with a lower peak current. Turning and backward are about half as fast |
| Sprint | `walks 3`, only with `ALLOW_SPRINT 1` in `config.h` | About 130 mm/s. Its peaks go over 3 A: only with a stronger supply that you have measured |

- `GENTLE_MOVES 1` in `config.h` is a separate switch from Gentle walk: the robot stands up in small steps, which strains the servos less. Off, so that nothing changes unasked.
- Current guard: it guesses the current from how fast the servos are told to move and slows the whole step. **It can't measure anything**, so it doesn't notice a
  servo that is stuck or weak. In the simulation it hardly helped. It is a brake for mistakes, not a protection: that takes a current sensor or a fuse.
- Middle hips stop at 8 degrees back (14 in the real firmware) and give way at -2 (0), so that a middle hip can't meet the rear hip.
- On the dock every step is the usual one, whatever was chosen. Gentle walk or Sprint doesn't change what the robot learned for finding the dock.

What follows is the original text.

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
3. The robot's page is `http://tiny-snappy.local`, or `http://192.168.4.1` on its own hotspot. A picture: `http://tiny-snappy.local:83/frame`.
   If the picture lies on its head, change `CAMERA_ROTATE` in `config.h`. If the eyes do, change `UPSIDE_DOWN` in `eye-screen.ino`.
4. Page > Settings > Servo Setup > *Centre all servos*, before any horn goes on. Then put the horns on with the joints like this, trim, and save:
   middle hips 6 degrees forward, rear hips 15 back, thighs 37 up, arms at 100 (72 is low in front, 180 straight up), claws shut.
   *Test* moves one joint a little. If it goes the wrong way, press *Flip*.
5. In `brain/config.toml` set `kind = "simple12"`.

## What it does

Sit, stand, forward, backward, left, right, dance, wave, pinch, claws up, claws down, look up, look down, sit on the dock, leave the dock.

**Limits that nothing can get around**, as they are applied to what goes to the servos: end stops, speeds, and the three rules in [notes-locked.md](../notes-locked.md).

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
