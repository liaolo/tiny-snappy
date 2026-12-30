# Tiny Snappy

A small, low-cost crab robot with an AI that sees through its camera, talks, listens and moves by itself.

![Tiny Snappy, 3D model](simple12/robot.png)

It has 12 small motors, 4 legs, 2 claws that open and close, and a wide screen for its eyes. It is designed to be built **without soldering**.
The idea comes from [Snappy](https://github.com/visnia-ai/snappy-and-harambot), and the look follows
[Jumper](https://github.com/KingKongRobotics/jumper) by KingKong Robotics.

> **Status, 30 December 2026: still being designed. Don't buy parts or print the whole robot yet.**
> Nobody has built it. Almost everything here was checked only on a computer.

## The robot

| | |
|---|---|
| Motors | 12 x MG90S: 2 in each leg, 2 in each arm |
| Weight | about 650 g with wires (3D model) |
| Walking speed | about 4 cm a second (simulation) |
| Printed in | red ASA, black ABS, white PLA trim |
| Moves | walk, turn, sit, stand, dance, wave, pinch, claws up and down, look up and down, dock |
| Can't do | jump, climb, lift heavy things, or feel the edge of a table |

## What is done, and what isn't

| Part | Status |
|---|---|
| Outside look | Decided |
| 3D model | Newest: [`simple12/next-model-2026-12-31-b`](simple12/next-model-2026-12-31-b) |
| Toe cap | Printed, fits |
| Motor pockets for legs and hips | Redesigned after a real fit test. The new ones still have to be printed and tried |
| Electronics wall | Designed: both boards come out with 3 screws. Not printed |
| Shell posts | Stronger now, but a badly bonded print could still crack in a hard drop |
| Robot software | Compiles and passes its tests. Never run on a robot |
| AI program | Tried with a pretend robot only |
| Charging dock | Designed, and simulated. Not built |
| Power bank | Not chosen yet |

![The removable electronics wall](simple12/wall-in-place-b.png)

## Parts

Prices are from AliExpress in December 2026, in shekels, before shipping. VAT may be added.

| Part | How many | About |
|---|---|---|
| MG90S servo, **180 degrees**, metal gears | 12, plus 1 spare | ₪106 |
| DFRobot DFR1154 ESP32-S3 AI camera board, **version V1.1 only** | 1 | ₪82 |
| Waveshare ESP32-S3-LCD-3.16 screen | 1 | ₪80 |
| OV2640 camera, 24 pins, 75 mm cable, 120 degrees | 1 | ₪39 |
| PCA9685 servo board, **pins and blue terminal already fitted** | 1 | ₪16 |
| 5000 mAh power bank, 5 V 3 A, up to about 80 x 39 x 26 mm | 1 | not chosen yet |
| M2 screws: 5, 6, 8 and 10 mm | [full list](simple12/fasteners-and-wires.md#1-robot-screws) | ₪29 for a box |
| Cables and small things | [full list](simple12/fasteners-and-wires.md#to-buy-for-the-wiring) | |

The estimate is about ₪490 for the robot and ₪120 for the dock, without filament. A few small parts still have no checked price.

## Test prints

Start with the small tests, not the whole robot. Files and settings are in [`simple12/test-print-5`](simple12/test-print-5).

1. **Motor pockets:** does a real motor go in with its cable and plug still on?
2. **Shell post:** does it stay on when you try to bend it off by hand?
3. The full leg and hip, only after those fit.

Tests 1 to 4 are older versions. [`test-print-6`](simple12/test-print-6) is the electronics wall, which is only useful once there is a real board to try on it.

## Wiring and software

- **Screws, cables and how to take the electronics out:** [`simple12/fasteners-and-wires.md`](simple12/fasteners-and-wires.md)
- **Which motor plugs in where, and how to load the software:** [`simple12/firmware`](simple12/firmware)
- **How it finds its dock:** [`simple12/finding-the-dock.md`](simple12/finding-the-dock.md)

Check the screen's power plug with a multimeter before connecting it. A reversed plug can kill the screen.

## The AI

A program on your computer ([`brain/`](brain)) looks through the robot's camera, listens, asks an AI what to do, and sends the robot a move or
a sentence. The computer has to stay on, on the same Wi-Fi as the robot. It understands English and Hebrew.

Try it with a pretend robot, no key needed. The first run downloads a 1.6 GB speech model:

```sh
python3 -m venv .venv-brain
.venv-brain/bin/pip install -r brain/requirements.txt
.venv-brain/bin/python brain/run.py --fake
```

For the real robot:

1. In `brain/config.toml`, set `kind = "simple12"`.
2. Copy `brain/env.example` to `brain/.env` and put your own key in it. Git ignores that file. **Never upload it.**
3. Write what the robot should be like in `brain/goal.txt`.
4. For the first run, put the body on a box so that no foot touches anything.

The default is NVIDIA's free trial. It is for testing only, and its terms don't allow sending personal data. So the program looks for faces on your
computer first and doesn't send a picture when it finds one. It can miss some. The words you say to the robot are sent too.

**Space** stops the robot at once. The STOP button on the robot's web page does too.

## Safety

- Use it on the floor, away from stairs. It can't feel an edge.
- Keep small children and pets away. Claws and legs can pinch, and small parts could be swallowed.
- Never open the power bank. Stop using it if it swells, smells or gets hot.
- On the first long run, check that the motors, the camera board and the power bank don't get too hot.
- Use it only on a Wi-Fi you trust. Anyone on it could open the camera or move the robot.
- Have someone who knows electronics check the wiring before the first start.

## Folders

| Folder | What is in it |
|---|---|
| [`simple12/`](simple12) | **The current robot:** models, test prints, software, notes |
| [`brain/`](brain) | The AI program |
| [`motor-comparison/`](motor-comparison) | Videos comparing different numbers of motors, with the older look |
| [`simple/`](simple) | Old: a robot with 8 motors |
| `firmware/`, `print/`, `motion/`, `docking/`, `tests/` | Old: the [18-motor robot](OLD-18-MOTOR-ROBOT.md) and its [shopping list](SHOPPING-LIST.md), [on hold](ON-HOLD.md) |
| [`cat-shell/`](cat-shell) | An idea that was dropped |

## Tests

```sh
sh simple12/firmware/tests/run.sh
.venv-brain/bin/pip install pytest anthropic
cd brain && ../.venv-brain/bin/python -m pytest -q
```

## Made with work by others

- **Look:** Jumper by KingKong Robotics, Apache-2.0 ([licence](simple12/next-model-2026-12-31-b/JUMPER-LICENSE.txt), [notice](simple12/next-model-2026-12-31-b/JUMPER-NOTICE.txt), [changes](simple12/next-model-2026-12-31-b/JUMPER-CHANGES.txt)).
- **Robot software:** parts from [Sesame](https://github.com/dorianborian/sesame-robot) by Dorian Todd, Apache-2.0. The screen's start-up table is from [Waveshare](https://github.com/waveshareteam/ESP32-S3-LCD-3.16), Apache-2.0.
- **Face finder:** YuNet from OpenCV's model zoo, MIT ([licence](brain/face/LICENSE-yunet.txt)).
- **The older robot's moves:** [Snappy](https://github.com/visnia-ai/snappy-and-harambot), MIT.
