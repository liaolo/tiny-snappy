# Tiny Snappy

> **The robot being built now is the 12-motor one in [`simple12/`](simple12/).** The rest of this page describes the older 18-motor design,
> which is [on hold](ON-HOLD.md). Don't buy or print from it.
>
> - Newest 3D model: [`simple12/next-model-2026-12-31-b`](simple12/next-model-2026-12-31-b)
> - Test prints: [`simple12/test-print-5`](simple12/test-print-5)
> - Screws and wires: [`simple12/fasteners-and-wires.md`](simple12/fasteners-and-wires.md)
> - Robot software: [`simple12/firmware`](simple12/firmware)
> - AI program: [`brain/`](brain/)
>
> Nothing has been built yet. Everything is checked on the computer only, apart from a few fit tests.

A small, cheap version of [Snappy v1](https://github.com/visnia-ai/snappy-and-harambot), the crab robot, at 0.70 of its size: 18 hobby
servos, one small board with camera and microphone, two round eye screens, a speaker, and Snappy's own movements. The software is built on
[Sesame's](https://github.com/dorianborian/sesame-robot): you drive it from a web page on your phone. An AI on your computer can look,
listen, talk and move it ([The AI](#the-ai)).

**Nobody has built or run this robot yet.** The movements were checked in simulation and on the 3D model, the firmware compiles and passes its
tests on a computer, and the AI program was tried with a pretend robot. The rest is untested, so go slowly the first time.

It weighs about 640 g: 620 g by the 3D model, plus 12 to 18 g of wires, solder and glue. The 3D model's *Build it* tab leads you through the
building step by step. This page is for the parts, the wiring, the software and safety. Where the two differ, follow *Build it*, except for servo
channels and battery limits: those must match the firmware, so ask before you go on.

## Parts

| Part | How many | Price | Where the price is from |
|---|---|---|---|
| MG90S servo, **180 degree** (not 360: some sellers mix them up) | 18, plus 2 spare | $40-52 | $19.95 for 10 on eBay, $2.59 each at Waveshare |
| Seeed XIAO ESP32S3 **Sense** (runs everything; has the microphone) | 1 | $12-20 | C$16.99 RobotShop, £13.50 The Pi Hut |
| PCA9685 16-channel servo board, 62.5 x 25.4 mm, **nothing soldered on** | 2 | $18-30 | $8.89 Walmart, $14.95 Adafruit 815 (out of stock when we looked) |
| **Pololu D36V50F5** converter, fixed 5 V (item 4091) | 1 | $45 | Pololu, $44.95; the 3D model has its holes, so no other fits |
| 2S (7.4 V) **lithium-ion** pack of two 18650 cells, 3000-3500 mAh, XT30 and JST-XH plugs, 72 x 37.5 x 19 mm at most | 1 | $29-34 | Admiral 3500 mAh at Motion RC |
| 2S protection board, 8 A, type HX-2S-JH10, 40 x 17 x 3.5 mm (not the larger JH20) | 1 | $3-7 | eBay, ShillehTek |
| 5 A slow-blow ceramic fuse, Littelfuse 0215005.MXEP (a plain glass one may not stop a shorted pack) | 1 | $2 | estimate |
| Capacitor, 1000 µF, 10 V, about 10 x 16 mm | 2 | $1 | estimate |
| Resistors, 1 %, 1/4 W: **24 kΩ**, 1 kΩ, 100 kΩ, 33 kΩ; and a Schottky diode, 1 A or more | 1 each | $1-2 | estimate |
| Waveshare 0.71 inch DualEye LCD Module | 1 | $11 | €9.28 in Snappy's own parts list |
| Camera for ESP32: OV2640 or OV5640, 24 pins, **75 mm ribbon, 120 degree lens** | 1 | $5-14 | £3.45 Kunkune (66 degrees), $12-14 Newegg; check ribbon and lens |
| MAX98357A I2S amplifier, nothing soldered on | 1 | $6-8 | $5.95 Adafruit, $7.50 SparkFun |
| Speaker, 20 mm, 8 ohm, 1 W | 1 | $1-2 | $1.25 SparkFun |
| 3 XT30 leads, JST-XH 2S extension lead | | $5-10 | estimate |
| 7-pin plug and socket, pin headers, 2 servo extension leads (10 cm), wire (20, 24 and 28 AWG), 10 M3 x 6 screws with nuts and washers, 6 nylon M2 washers, heat-shrink, hot glue, superglue gel | | $15-22 | estimate |
| 2S battery checker (sold as "low-voltage buzzer"), used by hand | 1 | $3 | estimate |
| 45 M2 x 8 self-tapping screws and a few spares; ABS filament | | - | you have these |

**The list to buy from is [SHOPPING-LIST.md](SHOPPING-LIST.md): about $310-345 with the charger, spares and thermometer.** Leaner, from the table above: about $200-265, plus $15-25 for a balance charger that does **Li-ion, 2S**, and about $10 for a thermometer with a wire probe, if you have
none. Looked up in December 2026, without shipping and tax. An ordinary phone brick can't charge the pack.

## Print

**Everything is ABS.** About 138 g of the main colour (red now) and 66 g of the dark one (black now), before supports. The plates are in `print/`, and
[print/PRINT-LIST.txt](print/PRINT-LIST.txt) says how to print each one. They fit a 180 mm bed.

- Plates named **main** are all one colour, plates named **dark** the other. Another colour is only another roll: the files stay the same.
- **Start with plate 01, the fit test.** It also has the bar that tells you how much your ABS shrinks. Then try your real servo, horn, screen,
  camera, speaker and an M2 screw in it.
- Print plates 02a, 02b, 03 and 04 and build that one leg. Print the rest only when the leg moves freely.
- Hot bed, no drafts, an open window. The shell (09) is the most likely to split, and the bottom plate (10) must come out flat.
- Toes and claw tips are ABS cores, superglued on, with a skin of hot glue for grip.

## Wiring

One XIAO runs two servo boards. The wiring table, the servo plugs and the pins are in
[firmware/tiny-snappy-one/README.md](firmware/tiny-snappy-one/README.md#wiring). The order of work and all the checks are in *Build it*.

**Power:** pack → 5 A fuse → protection board → **the tail** (an XT30 plug outside the body: it is the power switch) → converter, 5 V → three
branches: left servo board, right servo board (20 AWG each, with a 1000 µF capacitor across each board's V+ and GND), and the XIAO through the
Schottky diode.

- **Don't leave out the 24 kΩ resistor between the converter's EN and GND.** It switches the converter off when the pack is down to about
  6.2 V. Before the first load, measure: output 4.8 to 5.2 V, and EN to GND about 19 % of the pack's voltage (1.4 to 1.6 V). A wire held
  from EN to GND makes the output fall to 0.
- **Don't leave out the 1 kΩ resistor from OE to 3V3.** It keeps the servos off while the XIAO starts or hangs.
- The diode's stripe points to the XIAO. It keeps USB from feeding the servos.
- On the right servo board, join the two A0 pads.
- **The right servo board sits turned round, so its channels count down**: 15, 14, 13 middle leg; 12, 11, 10 rear leg; 9, 8, 7 arm.

## Put the software on

> **USB rule: pull the tail and pull the 7-pin plug apart before you plug in USB, every time.** The diode is a second line of defence, not a reason
> to skip this.

1. Install the [Arduino IDE](https://www.arduino.cc/en/software), and in its Boards Manager **esp32** by Espressif. (It was compiled with 4.0.0.)
   No extra library.
2. In `firmware/tiny-snappy-one/`, copy `wifi-secrets.example.h` to `wifi-secrets.h` and **type your own password** for the robot's hotspot,
   8 characters or more. Without it the program refuses to build: whoever knows the password can move the robot. For the AI, type your home
   WiFi there too. Git ignores that file.
3. Open `tiny-snappy-one.ino`, choose the board **XIAO_ESP32S3** and *Tools → PSRAM → OPI PSRAM*, and upload.
4. The eyes should open and blink. If one looks wrong, there is a one-line setting in `config.h`: sides swapped, upside down, or yellow instead of cyan.
5. Unplug USB, join the 7-pin plug, then the tail. On your phone, join the WiFi **Tiny-Snappy** with your password. The page opens by itself; if not, go
   to `http://192.168.4.1`. On your home WiFi it is `http://tiny-snappy.local`.

## Set the servos (do this while building)

1. **Before any horn goes on**, plug the servos in and press *Settings → Servo Setup → Centre all servos*. They wake one at a time and hold their
   middle. After 2 minutes without a touch they switch off; press it again to go on.
2. Fit each horn with the joint at the angle in the [plug table](firmware/tiny-snappy-one/README.md#servo-plugs). A horn's teeth are about 17 degrees
   apart, so take the nearest.
3. For each servo move **Test**. If it turns the wrong way, press **Flip**. Servos sold as the same can differ. It goes only as far as is safe in both
   directions, so the ends of the slider do nothing on some joints.
4. Set each **trim** until the joint is exactly at its mark. Press **Save trims**. It goes to 12 degrees; if that isn't enough, the horn is a tooth off.
5. Press **Servos off**. Hold the robot up in the air and try **Stand**, then **Sit**, then the walk. Only then put it down.

A servo that hums or gets hot is pushing against something. Press **STOP**, then **Servos off**, and check its horn.

## Drive it

The web page has the arrows, the poses and a speed. Hold an arrow to walk. **A walk or dance lasts one second after the last time it was asked for**,
so it stops when you let go, when the page is hidden, or when the phone or WiFi is gone.

- **STOP** stands still. The servos stay on and hold the pose. It also switches the AI off.
- **SERVOS OFF** cuts the servos: it goes limp and sinks down. The battery stays connected.

The same through USB (115200 baud; type `help`) or the web: `http://tiny-snappy.local/cmd?go=forward`, repeated every 0.3 seconds, and Sesame's
`/api/status` and `/api/command`.

| | |
|---|---|
| Walks | forward, backward, left, right (turns), side_left, side_right, up_forward (claws up) |
| Moves | claws_up, claws_down, dance, swing, wave, salute |
| Rest | stand, sit, nap (down quickly, servos off), stop, off, centre |

It starts at 70 % of the pace. It walks for 30 seconds at most and then rests for 60, until you have done the heat checks (see Safety). It lowers its
claws after 10 seconds. After 6 seconds with nothing to do it lies down and switches its servos off, which saves the battery and lets them cool.

## Battery

Estimated, not measured. The range covers what we don't know: the servos' idle current, the camera's, and how much a pack gives under load.

| | Likely | From - to |
|---|---|---|
| walking without a break | 48 min | 38 - 60 min |
| 60 s walk, 30 s rest (only after the heat checks) | 67 min | 52 - 85 min |
| 30 s walk, 60 s rest (the firmware's limit) | 1.9 h | 1.4 - 2.5 h |
| the AI at home, moving 20 % of the time | 2.1 h | 1.5 - 2.8 h |
| sitting, listening and looking now and then | 9 h | 5 - 16 h |

How it ends, step by step (`config.h`, with the 24 kΩ resistor):

1. **Below 6.8 V for 4 seconds with the servos on**, or **below 7.1 V after 20 seconds with them off**: it sits down, switches its servos off, looks
   sleepy and moves no more. It can still talk. Only a charge clears this (above 7.7 V).
2. **At about 6.2 V the converter switches off** and everything goes dark. Above about 7.0 V it can come on again by itself; the servos then stay off,
   and the AI has to be allowed again.
3. The protection board is the last line, at 5 to 6 V by its sellers' figures. Never lean on it.

**Pull the tail as soon as it sits down for this or goes dark.** Charging takes 2 to 3 hours at 1.5 A.

## The AI

A program on your computer (`brain/`) looks through the robot's camera, listens, asks an AI what to do, checks the answer, and sends the robot a
movement or a sentence. The computer and the robot must be on the same 2.4 GHz home WiFi. The computer has to stay on.

### The rules of NVIDIA's free trial

The default is a free model on [build.nvidia.com](https://build.nvidia.com). **Its terms forbid sending personal data, and its
page names the voices and faces of people.** Read in December 2026
([terms](https://assets.ngc.nvidia.com/products/api-catalog/legal/NVIDIA%20API%20Trial%20Terms%20of%20Service.pdf), version of
19 September 2025; [FAQ](https://forums.developer.nvidia.com/t/nvidia-nim-faq/300317)), in our words:

- **Allowed use:** testing and evaluation only, not production. You must be of legal age to accept the terms.
- **Personal data:** you may not send information about identifiable people, or anything confidential or sensitive.
- **Logging and training:** use is logged for security, and shared with companies that do that for NVIDIA. NVIDIA may use what you
  send and what comes back to improve its products, AI models included; it says that this isn't linked to you.
- **Limits:** the models' pages show up to 40 requests a minute and 10,000 a day, less when it is busy. They can end a model, or your
  access, at any time.

So the program, by default:

- looks for faces **on your computer** and sends no picture in which it finds one. The AI is only told that a person is there. *It
  misses some*, from the side, far off or in the dark, and it doesn't notice names on paper or screens. With other people around,
  set `send = "asked"` (a picture only when you press p or ask it to look) or `"never"` in `brain/config.toml`.
- sends small pictures (448 wide). Your voice never leaves the computer, but **the words you say to it do**: use no names,
  addresses or secrets.
- refuses the setting that would send every picture to NVIDIA.

If you want it to see people, use another provider and read its terms. `provider = "claude"` is ready, and paid. Anthropic keeps
what is sent for a time too (30 days for Claude Opus 5.6).

### Set it up

1. With the robot on your home WiFi, open `http://tiny-snappy.local:83/frame`: a picture. If it lies wrong, set `CAMERA_FLIP`, `CAMERA_MIRROR` or
   `CAMERA_ROTATE` in `config.h`.
2. Install Python 3.11 or newer from [python.org](https://www.python.org/downloads/). In a terminal, in this folder:

   ```sh
   python3 -m venv .venv-brain
   .venv-brain/bin/pip install -r brain/requirements.txt
   .venv-brain/bin/python brain/run.py --fake
   ```

   The last line tries everything with a pretend robot and a pretend AI. The first time it gets the speech model (1.6 GB).
3. Make a free key on build.nvidia.com. Copy `brain/env.example` to `brain/.env` and paste the key there, nowhere else.
4. Write what kind of robot it should be in `brain/goal.txt`, in plain words.

### First run: legs off the ground

1. Stand the robot's body on a box or mug so that **no foot touches anything**. Keep a hand near the XT30 tail.
2. `.venv-brain/bin/python brain/run.py`, and answer where the robot is.
3. Press **r** to let it drive. Try **space**: it must stop at once. Try STOP on the web page, and say "stop".
4. Close the program while it walks: the robot must stop by itself within about a second.
5. Only then put it on the floor.

| Key | |
|---|---|
| **space**, s, Esc | STOP, and the AI is off until you press r |
| r | let the AI drive |
| l | talk without saying its name first |
| m | microphone on or off |
| p | let it have one picture |
| t | type to it |
| q | sit down and end |

**Use it on the floor, or on a table with a border all around.** It has no sensor for edges, and the camera doesn't see the last
18 cm of floor in front of it. If you answer "open table", the program lets it neither walk nor turn.

### What holds it back

Your STOP beats everything, and anything you do by hand makes the AI wait 20 seconds. The AI can only pick named movements, never
angles: at most 4 seconds at a time (3 forward, 1 backward), 8 movements a minute, and a rest for the servos. No jumping or getting
up. It stands still when the camera, the WiFi or the AI service fails, or when an answer makes no sense. Text it sees is treated as a
thing in the room, not an order; that is a rule in its instructions, and the limits above hold even if the AI ignores it.

### Talking

Say "Snappy" and what you want, in English or Hebrew; for 15 seconds after that it listens without the name. "Stop" and "עצור" work
at any time, without the name and without the internet. Speech is understood and made on your computer, with Whisper and the Mac's
own voices, and no sound is saved.

- **A green dot under each eye: the microphone is on. Green eyes: it is listening to you.** The XIAO's yellow light is on too.
- While it walks, only its name and the stop words count. It ignores its own voice.
- On an M5 Mac with computer-made voices, a stop took about 0.8 seconds after the word. Space is quicker. On a computer without a
  fast graphics chip it uses a smaller model that is weaker in Hebrew, and slower.
- The voices are the Mac's. On another computer it prints its answers, until you add a voice in `brain/snappy/speech/tts.py`.
- **Not tested: how it sounds, how far it hears, and how much the servos drown out.**

Anyone on your home WiFi could open the camera, the microphone or the robot's page: the robot asks for no password. Use it only on
a network you trust.

### What it costs

NVIDIA's trial: $0. For Claude, worked out from list prices in December 2026, not measured (`run.py --estimate` shows the assumptions):

| An hour | calm, 60 requests | lively, 300 | the ceiling, 600 |
|---|---|---|---|
| NVIDIA free trial | $0 | $0 | $0 |
| Claude Haiku 5.5 | $0.02 | $0.08 | $0.16 |
| Claude Opus 5.6 | $0.53 | $2.65 | $5.29 |

It asks only when something changed, somebody spoke, or a while has passed. It stops at **$1 a day** and 1,500 requests a day (both in
`brain/config.toml`), and writes each request and its cost, but no picture and no words, in `brain/logs/usage.jsonl`.

**Models.** The first in `config.toml` that NVIDIA still offers is used, and it says so if one is gone. By their pages all three take
pictures (PNG, JPEG, WebP) and call tools: `qwen/qwen4-35b-a3b` (the default: the fewest active parameters, so probably the quickest),
`nvidia/nemotron-3.5-super-vl-120b-a12b`, `thinkingmachines/inkling-2-mini`. Their speed and sense were not tried, as that takes a
key. `google/gemma-3-12b-it` is left out: its page no longer says what it takes.

## Compared with Snappy

**The same:** the shape and the way it stands; the round cyan eyes, each on its own round screen; and the movements of the legs, which come from Snappy's
own trained policies and planners, recorded in its own simulator and slowed for the size.

**Different:**

- **18 joints, not 22.** The elbows and wrists are solid. Each arm turns, lifts and opens its claw. The steps are a little longer and higher than
  Snappy's, and the wave, the dance's arms and the swing are ours.
- **It doesn't feel anything.** Snappy corrects its balance 50 times a second. This one replays a recording, so a push, a slope or a rug can tip it over.
- **It is weaker for its weight.** No backflip, barrel roll, jump, pull-up or climbing.
- It does one movement at a time: no walking and turning together, as the legs would touch.
- **With its claws up** it stands on four legs and hardly moves forward. The middle hips work hardest there.
- **Getting up from its back is switched off**: its limbs run into each other on the 3D model. Pick it up instead.

**In simulation**, with the saved 3D model's own shapes, weights and joints (version 1798477698-24e0) at 638 g: 24 robots with different weights, servos and
small assembly errors did every movement and a long mix of them on floors with a grip of 0.4 and 0.6. **None fell in 816 runs.** It walks 60 mm/s and
turns fully round in about 8 seconds. On the model's exact shapes the parts keep at least 1.0 mm apart in every movement. That is close: a horn one tooth off can
make parts touch.

## Safety

- **Pull the tail after every use, and as soon as the robot goes dead.** The pack stays connected behind a switched-off converter and still drains a little.
- **Nothing protects the servos and boards if the converter fails**: the battery's full voltage could reach them. Pull the tail at any smoke, smell or heat.
  The converter gets hot: don't touch it.
- This pack holds much more energy than a small one. Buy it from a maker or shop you can name, never loose or salvaged cells. Never let its two
  wires touch, and unplug it before you solder.
- Read the pack with the battery checker before and after use. **Never recharge a pack you find below 6 V**, or a swollen or dented one. Take it to battery
  recycling.
- Charge with the robot switched off, with a balance charger set to **Li-ion, 2S, 4.20 V per cell, 1.5 A at most**, or less if the pack's label says so,
  on something that can't burn, in sight.
- Drive it on the floor, with **stairs blocked off** and **pets and small children kept away**. It can't feel an edge.
- Claws and knees can nip fingers. Pull the tail before you reach in.
- Small parts: tug the toes, claw tips and their skins now and then. A child or pet could choke on one.

**Heat checks, before the first real walk.** Our figures are only calculations. You need the wire probe.

| | Where | Stop if above |
|---|---|---|
| 1. Shell off, on a box, feet in the air, 5 minutes with its own rests | the black plate right beside a converter post | 70 °C |
| | the pack | 45 °C |
| 2. Shell on, on the floor, 10 minutes with its own rests, from a full pack | the plate beside a converter post, at once after stopping | 70 °C |
| | the pack's back end | 50 °C |
| 3. **Servo cases**, right after check 2 | the lift servo of each middle leg (nos. 2 and 11: they work hardest), then any other that feels warmer | 60 °C |

- Pull the tail at once if the pack reaches 60 °C, or if anything smells or goes soft.
- Too hot? Let it cool, look for a servo that pushes against something, lower the speed and repeat.
- **Longer walks only after all three.** In `config.h`, `LONGEST_WALK_MS` 60000 and `WALK_REST_MS` 30000; then repeat all three. A rough estimate puts the
  busiest servo's case at 56 °C then, and much higher if the air inside is worse than we think, so the servos may be the limit. 60 °C is our own
  cautious line; if *Build it* gives a lower one, use that.
- Keep the shell's holes open, and let the robot cool for 15 minutes between packs.

## Folders

- `firmware/tiny-snappy-one/` **the robot's software**: one XIAO, 18 servos. Everything you may want to change is in `config.h`.
- `firmware/tiny-snappy/` and `firmware/tiny-snappy-head/` **old**: the earlier robot with 22 servos and two boards. Kept for reference; don't put them on this one.
- `brain/` the AI program. Tests: `cd brain`, then `../.venv-brain/bin/pip install pytest anthropic` and `../.venv-brain/bin/python -m pytest`.
- `print/` the plates.
- `motion/` where the movements come from ([how](motion/README.md)).
- `motor-comparison/` fewer motors compared, and the tests of the 18-motor robot.
- `docking/` a simulation of walking home to a charging dock. The robot can't do this yet.
- `tests/run.sh` checks the movements, the servo plugs, the eyes, the battery steps and the safety rules on a computer.
- `reference/` copies of both robots' repositories, for reading (not part of this project).

## Licences

- The firmware is derived from Sesame by Dorian Todd, Apache-2.0 (`firmware/tiny-snappy-one/LICENSE-Apache-2.0-sesame.txt`).
  The top of `tiny-snappy-one.ino` and of `captive-portal.h` says what was changed.
- The movement data comes from Snappy, MIT (`firmware/tiny-snappy-one/LICENSE-MIT-snappy.txt`).
- The face finder is YuNet from OpenCV's model zoo, MIT (`brain/face/LICENSE-yunet.txt`).
- The eye screens' start-up commands follow Waveshare's demo for the module.
