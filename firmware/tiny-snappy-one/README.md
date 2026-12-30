# The one-board, 18-servo version

One Seeed XIAO ESP32S3 Sense does everything: servos, eyes, camera, microphone, speaker and web page. It replaces the S2 Mini and the
plug strip. **Nobody has run it on a robot.** It compiles for the XIAO (39 % of the program space, 22 % of the memory before WiFi and the
camera start), and its movements, limits, eyes and safety rules pass their tests on a computer. Its body is version
1798477698-24e0 of the 3D model.

The arms have three servos each: turn, lift and claw. The elbow and wrist are solid, at −25 and −40 degrees (left arm; the right is its mirror).

## Wiring

One 5 V converter feeds three separate branches: the left servo board's V+, the right one's V+ (20 AWG each, with 1000 µF or more across each
board's V+ and GND), and the XIAO's 5V through a Schottky diode (1 A or more, stripe to the XIAO). All grounds are joined.

| XIAO pad | Goes to |
|---|---|
| D0 | OE of both servo boards, **and a 1 kΩ resistor from OE to 3V3** |
| D7, D8 | SCL, SDA of both servo boards |
| 3V3 | VCC of both servo boards and of the eyes |
| D3, D4, D5 | amplifier BCLK, LRC, DIN (its VIN goes to 5 V; GAIN and SD stay unplugged) |
| D9, D10 | eyes CLK, DIN |
| D6, D1, D2 | eyes CS1, CS2, DC |
| D2, also | battery sense: 100 kΩ from P+ of the protection board, and 33 kΩ to ground |

- **The 1 kΩ resistor is a safety part.** While the XIAO starts, restarts or hangs, it switches all servos off. Without it they could hold on
  with nobody in charge.
- **The memory card slot stays empty**: its pins are in use.
- On the right servo board, join the two **A0** pads with solder, so that it answers at 0x41. The left one stays at 0x40.
- All eleven pads are used. The battery is read through an eye pin between two pictures. This is the least certain part: **try it on a breadboard
  first**. If it misbehaves, leave the two resistors out and set `BATTERY_SENSE 0`; then only the converter's own switch-off protects the pack.

### Servo plugs

The right board sits turned round in the body, so its channels count **down** from 15. Only 7 to 15 have pins there.

| Left board, channel | Joint | Horn at | Right board, channel | Joint | Horn at |
|---|---|---|---|---|---|
| 0, 1, 2 | servos 1-3: middle leg yaw, lift, knee | −5, 40, −110 | **15, 14, 13** | servos 10-12: middle leg yaw, lift, knee | 5, −40, 110 |
| 3, 4, 5 | servos 4-6: rear leg yaw, lift, knee | 35, 45, −85 | **12, 11, 10** | servos 13-15: rear leg yaw, lift, knee | −35, −45, 85 |
| 6, 7, 8 | servos 7-9: arm turn, lift, claw | −50, −110, −20 | **9, 8, 7** | servos 16-18: arm turn, lift, claw | 50, −110, 20 |

The table is `servo-map.h`, written by `motion/build_18.py`; `tests/run.sh` checks all 18 plugs one by one.

## Put it on

1. **Pull the tail plug and pull the 7-pin plug apart before you plug in USB**, every time, diode or not.
2. Copy `wifi-secrets.example.h` to `wifi-secrets.h`; type your own hotspot password and your home WiFi.
3. Arduino IDE, esp32 by Espressif 4.0.0, board **XIAO_ESP32S3**, *Tools → PSRAM → OPI PSRAM*. No extra library.
4. Upload. The page is at `http://tiny-snappy.local` (or `http://192.168.4.1` on its hotspot), a picture at `http://tiny-snappy.local:83/frame`.

`brain/config.toml` needs only `address = "tiny-snappy.local"`.

## What is new

- **It rests to save the battery.** After 6 seconds with nothing to do it goes down on its belly in 1.5 seconds and switches the servos off, and
  gets up as quickly. The same in every rest after 30 seconds of walking. Claws up lasts 10 seconds at most.
- With nobody near for 2 minutes the eyes go dark, though the green dot stays while the microphone is on. The eyes' backlight can't be switched
  off, so this saves little. The camera sleeps between looks, the radio naps while the robot rests, and the hotspot goes off one minute after
  it joined your home WiFi (it returns by itself when that is lost).
- **Two watchdogs.** If the program hangs for one second it restarts, the servos go off, and the AI has to be allowed again. If a servo board stops
  answering for a tenth of a second, the servos go off too.
- **Low battery.** Below 6.8 V for 4 seconds with the servos on, or below 7.1 V once they have been off for 20 seconds, it sits down and moves no more until
  it is charged (above 7.7 V). The converter switches off at about 6.2 V, with its 24 kΩ resistor, and on again above about 7.0 V. The rules are in `battery.h`.
- No jump: with 18 servos it touched its knees and fell over. Getting up from its back stays off as well.

## In simulation

With the saved 3D model's own shapes, weights and joints, 638 g with wires and glue: 24 different robots (weight, servo strength, small assembly errors) on
floors with a grip of 0.4 and 0.6. **No fall in 816 runs.** Earlier runs at 580, 620 and 660 g, and on a grip of 0.9, had none either. A grip of 0.4 is like
smooth plastic on a polished floor. Parts keep 1.0 mm or more apart in every movement (get_up, which is off, was not counted).

| | |
|---|---|
| Walk | 60 mm/s (the weakest of 24 robots: 54) |
| Turn | 0.75 rad/s both ways, a full turn in about 8 s (weakest 0.35) |
| Backward, sideways | 49 and 46 mm/s; one weak robot managed only 14 backward |
| Marching with its claws up | 17 mm/s, some robots hardly move |
| Current at 5 V, servos only | walking 2.8 A, peaks 3.6 A; worst robot in any movement 6.4 A for a tenth of a second (7.0 A on a grip of 0.9) |
| Earlier model, 621 g: ledge, rug edge | 8 mm and 10 mm (23 of 24) |
| Earlier model, 621 g: ramp | up 5 degrees all, 8 degrees 22 of 24; down 15 degrees all |

## Battery

3000 mAh (22 Wh), estimated, nothing measured: `motor-comparison/battery18.py`.

| | Average current at 5 V | Likely | From - to |
|---|---|---|---|
| walking without a break | 3.05 A | 48 min | 38 - 60 min |
| 60 s walk, 30 s rest | 2.2 A | 67 min | 52 - 85 min |
| 30 s walk, 60 s rest (the firmware's limit) | 1.3 A | 1.9 h | 1.4 - 2.5 h |
| AI at home, moving 20 % of the time | 1.2 A | 2.1 h | 1.5 - 2.8 h |
| sitting, listening and looking now and then | 0.36 A (0.22 - 0.53) | 9 h | 5 - 16 h |

The sitting current, in mA at 5 V:

| | Low | Likely | High | From |
|---|---|---|---|---|
| XIAO with camera, microphone and WiFi | 100 | 160 | 250 | [Seeed](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/): camera page 140 on average and 347 when it takes a picture; 640 x 480 pictures 120 to 240 on average, by camera; recording sound 55 |
| 18 servos with power but no pulses | 72 | 126 | 180 | 4 to 10 each, "idle" in shops' and data sheets' lists; nobody lists it without pulses |
| eyes' backlights | 40 | 60 | 80 | our guess |
| servo boards, amplifier | 10 | 15 | 20 | [amplifier 2.4](https://www.analog.com/en/products/max98357a.html); the rest our guess |

An earlier figure of 0.17 A and 20 hours left out the servos and was too hopeful about the camera. **Measure it on the finished robot**: a multimeter
(10 A range) in series with the tail, while it sits, settles most of this in a minute.
