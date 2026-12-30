# Fasteners, springs and wires: Tiny Snappy with 12 servos

Counted hole by hole from design version 1798576779-67df, then changed for the removable electronics wall (model folder next-model-2026-12-31-b). Nothing has been built yet, so buy a few spares and try one screw of each length first.
**Bold "check"** marks what is not proven. Prices are in the cost list, not here.

## 1. Robot: screws

All are **M2 self-tapping screws for plastic, Phillips, pan or round head, head at most 4 mm wide**, driven straight into printed 1.7 mm holes. No nuts, no washers, no inserts.

| Screw | Count | Where | From the servo bags? |
|---|---|---|---|
| M2 x 8 | 16 | Ears of the 8 leg servos, 2 each | Yes, if they are about this size |
| M2 x 8 | 4 | Ears of the 2 arm-roll servos, 2 each | Yes, same |
| M2 x 8 | 4 | Palm lids over the claw servos, 2 each | Yes: the claw servos' ears are cut off, so their 4 screws are left over |
| M2 x 8 | 3 | Electronics wall onto the bottom plate, from above | Buy |
| M2 x 6 | 4 | Servo board onto the back of the wall. **Heads at most 3.7 mm wide here**, as the pin header is close | Buy |
| M2 x 6 | 2 | Top of the camera board onto the front of the wall. **Heads at least 3.6 mm wide here**, as the board's holes are 3.2 mm | Buy |
| M2 x 6 | 2 | Camera clamp. M2 x 8 hits the bottom of the hole | Buy |
| M2 x 10 | 6 | Up through the bottom plate and black hull into the red shell | Buy |
| M2 x 10 | 4 | Down through the bottom plate into the belly block | Buy |
| M2 x 5 | 6 | Down through the bottom plate into the 2 shoulders. Longer ones hit the bottom of the hole | Buy |
| M2 x 5 | 4 | Black face tray into the shell. Longer ones may come through the front | Buy |
| M2 x 5 | 2 | Belly strips, each with one ring terminal | Buy |
| M2 x 6 | 2 | Claw hinges, 1 each. Leave them just loose enough to turn | Buy |
| Servo horn screw | 12 | Centre of every horn | Yes, 1 per servo. Use only these, as the thread must match the shaft |

**Totals: 59 M2 screws + 12 horn screws.** Up to 24 of the M2 x 8 come with the servos. **To buy: M2 x 5 x 12, M2 x 6 x 10, M2 x 8 x 3, M2 x 10 x 10** (35 in all; take about 5 spare of each).

**Check:** shops list "2 case screws + 1 horn screw" per servo, but give no size, and some sellers pack fewer. If the bag screws are not about M2 x 8, buy 27 of M2 x 8 instead of 3.

**Tools and fit:** a small Phillips screwdriver with a shaft of 3 mm or less, 60 mm long. Cut the claw motors' ears off flush, or the motor will not go into its pocket.

Not used: screws for the screen (thin foam tape), the speaker (foam tape), the bank (rails and tail door), the leg pins (printed), or the white trim (glue).

### Taking the electronics wall out

1. Slide out the tail door, undo the 6 shell screws from below and lift the shell a little. Unplug the screen's two cables and the speaker, then take the shell off.
2. Undo the 3 wall screws (M2 x 8) from above. A straight screwdriver reaches all three. The power bank and belly block stay in.
3. Lift the wall about 15 mm, and not more than 30 mm, as the camera ribbon is still on. It is then clear of its three cones and of the bank's plug.
4. **Pull the USB plug out of the bank first, so that nothing has power.** Its other end can stay in the blue terminal. Then open the latch of the camera ribbon and pull the ribbon, as it is the shortest cable. Then the 12 servo plugs. **Mark each servo plug with its channel number first.**
5. Lift the wall out with both boards on it. The cable between the two boards can stay on.
6. Servo board alone: 4 screws at the back of the loose wall. Camera board alone: 2 screws at the top, then tilt its top about 11 degrees forward and lift it out of its two lower grooves. This also works with the wall still in the robot, once the shell is off and its cables are out.

Going back: set the wall on its cones, then turn each screw backwards until it drops into its old thread before tightening. Stop when it is snug. If a hole wears out, use a slightly thicker 2.3 mm plastic screw. Nuts would last longer, but they would sit under the plate where the belly block and motors are in the way.

Order when building: horns, shoulders and belly block first, then the wall. The belly block's 4 screws can only be reached with the wall out. The left inner shoulder screw needs the camera board out. Put the bank's two wires into the blue terminal before the wall goes in, as the bank's plug hides its screws afterwards.

## 2. Robot: wires, all without soldering

The servo board (PCA9685) has the **same 6 pins at both short ends**: GND, OE, SCL, SDA, VCC, V+. The camera board plugs into one end and the screen into the other. That joins SDA, SCL and GND of all three with no splice.

**Buy the servo board with its pins and blue screw terminal already fitted.** Many cheap ones come with loose pins that need soldering.

### Camera board (DFR1154, version V1.1) to servo board, end 1

Cable: the Gravity 4-pin cable from the camera board's box (PH2.0 plug to 2.54 mm female sockets, normally 30 cm).

| Printed on the camera board | Servo board pin |
|---|---|
| 43/T | SDA |
| 44/R | SCL |
| GND | GND |
| 3V3 | VCC |

Follow the printed names, not the wire colours: shops disagree about which of blue and green is which.

### Screen (Waveshare ESP32-S3-LCD-3.16) to servo board, end 2

Cable: SH1.0 4-pin plug to 4 female sockets, 15 cm. It is sold as "Qwiic / STEMMA QT to female jumper", for example Adafruit 4397. It goes into the socket marked **I2C**, not the same-size one marked UART.

| Screen's I2C socket | Usual wire colour | Servo board pin |
|---|---|---|
| GND | black | GND |
| SDA | blue | SDA |
| SCL | yellow | SCL |
| 3V3 | red | **Leave off and tape the end.** Each board makes its own 3.3 V |

The screen's box has two SH1.0 cables, but the shop does not say what is on their other end. **Check** them before buying one.

### 5 V power

| From | To | Cable |
|---|---|---|
| Bank, USB-A socket | Servo board, blue screw terminal (+ and -) | USB-A plug to 2 bare wires, 20 cm, 20 or 22 AWG, sold for 3 A or more |
| Servo board, channel 15: V+ and GND | Camera board, green terminal "Power IN" (+ and -) | 2 female jumper wires, 15 cm, other ends cut and stripped 6 mm |
| Servo board, channel 14: V+ and GND | Screen, socket marked **USB**: 5V and G | MX1.25 4-pin plug with wires, 15 cm, ending in female sockets. The two middle wires, D- and D+, are taped off |
| Camera board, socket marked SPK | Speaker | On the speaker already (MX1.25 2-pin) |

On channels 14 and 15 nothing goes on the signal pin. If the MX1.25 cable only comes with bare ends, clamp its 5V and G wires in the blue terminal beside the bank's wires.

**Check with a multimeter before plugging the screen in:** 5 V on the pin marked 5V, minus on G. Ready-made MX1.25 cables come in both wire orders and their colours mean nothing. A reversed plug can kill the screen.

### Servos

| Servo | Straight to the servo board | With the spare cable tied in the side pocket | Extension |
|---|---|---|---|
| 4 hip | 6 to 7 cm | 14 to 15 cm | None: the usual lead is about 25 cm |
| 4 leg lift | 9 to 10 cm | 16 to 19 cm | None |
| 2 arm roll | 8 to 9 cm | 16 cm | None |
| 2 claws | 15 cm, slack at the arm's turn included | 22 to 23 cm, too tight for a lift | Go straight, not through the pocket. Probably none. Have 2 servo extensions of 10 cm ready. **Check** |

Measured along paths in the 3D model, not on real cable. Leave these loops loose, so that the wall can be tilted before anything is unplugged:

| Cable | Spare length for lifting the wall |
|---|---|
| Camera ribbon, 75 mm | **The shortest.** By estimate about 3 cm of lift. Lift 15 mm, unplug, then go on |
| Servo leads | 6 cm or more, if the claws go straight |
| Bank to blue terminal, 20 cm; camera cable, 30 cm | Plenty |
| Speaker | Unknown. **Check** its real lead |

Two small cable ties per side (2.5 mm wide or less) go through the slots beside each cable opening and each side pocket: 4 to 8 in all.

Brown or black = GND, red = V+, orange or yellow = signal.

### Charging, inside the robot

| Item | Count | Detail |
|---|---|---|
| Nickel strip, pure, 0.15 mm, **15 mm wide roll** | 2 | 46 x 15 mm each, cut with scissors, folded twice, held flat with thin double-sided tape. Cheaper choice below |
| Cable to the bank | 1 | USB-A to USB-C, cut to about 15 cm from the C plug. Red and black are used; the data wires are cut back and taped |
| Ring terminals, crimp type, M2 hole, for 22 to 26 AWG | 2 | One on red, one on black. Outside at most 6 mm wide |

Front strip = plus, rear strip = minus. **Check** that the bank charges through this cable, and whether it can charge and power the robot at the same time. Many small banks can't.

### To buy for the wiring

1 USB-A to 2-bare-wire cable; 1 USB-A to USB-C cable to cut; 1 SH1.0 4-pin to female-socket cable; 1 MX1.25 4-pin to female-socket cable; 2 female jumper wires, 15 cm; 2 M2 ring terminals; nickel strip; 2 servo extensions, 10 cm (maybe); 8 small cable ties, 2.5 mm wide or less; electrical tape; 1 mm double-sided foam tape.

Tools: small Phillips screwdriver, side cutters, wire stripper, a crimp tool for the rings, a multimeter.

### Which nickel strip to buy

Tested in the simulation with the new dock contacts, 168 dockings per width. Sideways room is the same for every width, about 13 to 14 mm from the strip's middle, because all strips are 29.6 mm long.

| Strip | Good contacts | Front-to-back room |
|---|---|---|
| 17 mm (as drawn first) | 161 of 168 | 7.5 mm each way |
| **15 mm, one piece per pole** | 161 of 168 | 6.5 mm each way |
| Two 7 mm strips side by side per pole (14 mm) | 161 of 168 | 6 mm each way |
| 10 mm | 161 of 168 | 4 mm each way |
| 8 mm | 158 of 168 | 3 mm each way |
| 7 mm, one strip | 138 of 168 (153 if the contacts are moved for it) | 2.5 mm each way |

**Buy 15 mm.** It loses nothing against 17 mm. The cheapest that also keeps the room is the 7 mm roll, two strips side by side: cut each folded tab to 4 mm wide so both fit the slot, and clamp both under the same screw and ring. That joint has not been tried. Don't use one 7 or 8 mm strip alone. A 10 mm strip scored the same, but one of the 32 free-standing dock runs would have stopped too far off for it.

## 3. Charging dock

**Use design C, "Steady".** It replaces A and B, which looked and were too light. A and B stay below only for comparison.

### Same for all designs

| Item | Count | Exact version |
|---|---|---|
| M3 x 25 machine screw, brass or nickel-plated steel | 2 | The moving contact rod. Any head up to 6 mm wide |
| M3 dome (cap) nut, nickel-plated | 2 | On top; this is what touches the robot. 5.5 mm across the flats |
| M3 nut, 5.5 mm | 4 | Two under each rod, with the ring terminal clamped between them |
| Ring terminal, crimp type, M3 hole, 22 AWG | 2 | |
| Compression spring | 2 | **0.5 mm wire, 6 mm outside, 10 mm long.** The 15 mm one does not fit. Best at 0.4 to 0.6 N/mm |
| Micro switch, "KW12-3" or "SS-5GL" size | 1 | Body 19.8 x 6.4 x 10.2 mm, **straight hinge lever about 17 mm, no roller**, 3 A or more. **Either 2.8 mm (0.110 inch) push-on tabs, or wires already fitted at the factory.** Not the type with thin circuit-board pins |
| Push-on terminals, 2.8 mm, bare metal, 22 AWG | 2 | Only for the tab type. Bend the crimped end 90 degrees before pushing it on, as there is about 15 mm below the switch. Use COM and NO |
| Stick-on silicone feet, 8 mm wide, about 2.2 mm high | 6 for C (4 for A or B) | They sit half sunk in the base |
| 5 V supply cable | 1 | From the phone brick, two wires, 1 m, 3 A |
| Paper marker | 1 | AprilTag 36h11 no. 7, 80 mm black square, 10 mm white border, matt paper, corners rounded to 16 mm. **For C: 60 mm black square, 7.5 mm border (75 mm card), corners 12 mm** |

Buy one switch first and look at its legs. If they are round or very thin pins, it is the wrong one.

### Design C: screws, plastic, weight

| Item | Count | Where |
|---|---|---|
| M2 x 10 self-tapping | 2 | From below into the red cushion |
| M2 x 10 self-tapping | 2 | From below into the red sign's foot. Fit these before the lid |
| M2 x 6 self-tapping | 4 | Two weight lids, 2 each, from below. Longer ones hit the bottom of the hole |
| Glue | | Black plate, white line, marker |
| Plastic | | About 130 g black, 52 g red, 1 g white |
| Free weight | | Two closed pockets, 85 cm3 together: about 140 g of dry sand in small bags, or roughly 300 g of coins or steel nuts. Pack it so it cannot rattle |

Robot and dock C together need **14 of M2 x 10** and **14 of M2 x 6**.

### Designs A and B: screws and plastic

| | Design A, "Face" | Design B, "Shell" |
|---|---|---|
| M2 x 10 self-tapping, from below into the red cushion | 2 | 2 |
| M2 x 10 self-tapping, from below into the red frame | 2 | none: the shell is glued into its groove |
| Glue | Plate, white line, marker | Shell, plate, white line, marker |
| Plastic | 64 g black, 35 g red, 1 g white | 77 g black, 80 g red, 1 g white |

Robot and dock A together need 14 of M2 x 10 instead of 10.

**There is no USB meter.** Charging shows on the bank's own lights. Where those lights sit on the bank you buy is unknown, so no window is drawn for them yet.

**Check:** a USB-C phone brick gives no power to a plain two-wire cable. The cable must have the two 5.1 kilo-ohm resistors in its plug or socket. A brick with a USB-A socket and an A-to-bare-wire cable avoids this.

## 4. Using only the camera that comes on the board

The DFR1154's own camera can replace the separate 75 mm one, but its ribbon is about 3 mm too short to reach by itself. It needs two small parts, no soldering:

| Item | Count | Exact version |
|---|---|---|
| Ribbon joiner, 24 pin, 0.5 mm pitch | 1 | "24-pin 0.5 mm FFC / FPC extender", for example Adafruit 4524. Up to 24 x 17 x 4 mm fits |
| Flat cable, 24 pin, 0.5 mm pitch, 50 to 60 mm | 1 | **Type A: contacts on the same side at both ends.** The joiner swaps the pin order and this cable swaps it back |

**Check** the pin order with a multimeter before giving it power: pin 1 at the board must reach pin 1 of the camera. A reversed cable can kill the camera. Whether the picture stays clean through a joiner has not been tried.

## 5. Still unknown

- Two controllers share the SDA/SCL pair. The plan is that the camera board leads and the screen only listens. It has not been tried.
- Real lengths of servo leads, bag screws and box cables. Measure them when they arrive.
- Pin fit of copied PCA9685 boards. Compare the printed names at both ends before plugging in.

Sources: [DFR1154 wiki](https://wiki.dfrobot.com/dfr1154/), [Waveshare screen](https://www.waveshare.com/ESP32-S3-LCD-3.16.htm), [Gravity cable](https://www.dfrobot.com/product-1581.html), [SH1.0 cable](https://www.adafruit.com/products/4397), [camera drawing, in the maker's datasheet file](https://wiki.dfrobot.com/dfr1154/), [ribbon joiner](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/425/4524_Web.pdf), [servo bag example](https://www.readymaderc.com/products/details/86506-towerpro-mg90s-metal-gear-servo-90-degree-rotation), and the makers' board drawings.
