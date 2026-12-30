> **Old: this list is for the 18-motor robot, which is on hold. Don't buy from it.** The current parts are in the [README](README.md#parts).

# Tiny Snappy: shopping list

For design version 1798478948-57b9 (18 servos). Prices are US dollars without shipping or tax, looked up on 28 December 2026. "about" means a typical price, not one from a shop page I opened. Links are examples; another shop is fine if the exact name and size match.

## You have already

- ABS filament, red and black: about 140 g and 70 g, plus supports and spares
- M2 × 8 self-tapping screws: 45, count them (about $4 if missing)

## Order first

What the first leg and the size checks need, and what is hard to find. Measure everything before printing the rest.

| Part, exact name | Count | Price | Notes |
|---|---|---|---|
| MG90S servo, 180°, metal gears | 4 | [$2.59 each](https://www.waveshare.com/mg90s-servo.htm) | 3 for the first leg, 1 spare. The title must say 180°, not 360°. Get the rest from the same shop |
| M3 × 6 button-head screw, ISO 7380 | 10 + spares | about $2 | Pivots |
| M3 washer | 10 + spares | about $1 | |
| M3 nut, 5.5 mm across | 10 + spares | about $1 | |
| Superglue gel | 1 | about $4 | |
| Sandpaper 180 to 240 grit, baking paper | 1 sheet each | about $2 | |
| Pololu D36V50F5, item 4091 | 1 | [$44.95](https://www.pololu.com/product/4091) | 5 V converter. Marked "rationed" at Pololu, so order early |
| 2S 7.4 V Li-ion pack, two 18650 cells, 3000 to 3500 mAh, XT30 and balance plug | 1 | [$33.79, Admiral ADM6024-011](https://motionrc.com/products/admiral-3500mah-2s-7-4v-li-ion-battery-with-xt30-connector-adm6024-011) | 71 × 37 × 19 mm. Up to 72 × 37.5 × 19 fits. Its label must say 8.4 V or 4.20 V per cell |
| ToolkitRC M4AC charger, item TK10900 | 1 | [$29.99](https://www.motionrc.com/products/toolkitrc-m4ac-30w-4-cell-4s-lipo-ac-battery-charger-tk10900) | Plugs into the wall. Your USB-C charger can't charge this pack directly |
| Charge lead, XT60 female to XT30 male, BCT5002-023 | 1 | [$3.99](https://www.motionrc.com/products/benchcraft-300mm-12-charge-lead-with-xt60-to-xt30-connector-bct5002-023) | Compare both ends with charger and pack |
| HX-2S-JH10 protection board, 2S, 8 A, 40 × 17 × 3.5 mm | 2 | about $3 each | One spare. Not the HX-2S-JH20 (47 × 23 mm). Must pass the test in the guide |
| PCA9685 servo board, 62.5 × 25.4 mm, headers NOT soldered on | 2 | [$14.95 each, Adafruit 815](https://www.adafruit.com/product/815), copies about $9 | Four 3 × 4 pin blocks and a 6-pin row each |
| Seeed Studio XIAO ESP32S3 Sense, no pins soldered | 1 | about $14 to 20 | Controller and microphone |
| OV2640 camera, 24 pins, 75 mm ribbon, 120° lens, head 8.5 mm square | 1 | about [$6](https://www.aliexpress.us/item/3256807105240798.html) | Pick the 75 mm, 120° version. Shipping can be slow |
| Waveshare 0.71inch DualEye LCD Module | 1 | [$15.99](https://www.waveshare.com/0.71inch-dualeye-lcd-module.htm) | Both eyes on one cable |
| MAX98357A amplifier, 19.4 × 17.8 mm, no pins or screw terminal | 1 | about $6 | [Adafruit 3006](https://www.adafruit.com/product/3006) now has a terminal fitted. That may be too tall: 7.5 to 10 mm is free above the board |
| Speaker, 20 mm round, 8 Ω, 1 W, about 4 mm deep | 1 | about $2 | |
| Littelfuse 0215005.MXEP, 5 A slow-blow, wire leads | 2 | about [$3 each](https://www.digikey.com/en/products/detail/littelfuse-inc/0215005-MXEP/777439) | One spare. Not the MXP, which has no leads |
| Resistors 1/4 W 1 %: 24 kΩ, 1 kΩ, 100 kΩ, 33 kΩ, 220 Ω | 1 each | about $1, or $6 as a set | |
| Breadboard and jumper wires | 1 set | about $8 | For the eyes and battery-reading test |

**About $215 to $240**, of which the charger and its lead are $34.

## Order later

After the first leg moves freely and every size above fits.

| Part, exact name | Count | Price | Notes |
|---|---|---|---|
| MG90S servo, 180°, same shop | 16 | [$2.39 each](https://www.waveshare.com/mg90s-servo.htm) | 14 more, 2 spares |
| Capacitor 1000 µF, 10 V, up to 10 × 16 mm, such as Panasonic EEU-FR1A102L | 2 | about $1 each | The Panasonic is 8 × 15 mm |
| Schottky diode 1N5817 | 1 | about $1 | |
| XT30 lead with pins (male), 15 cm, 16 to 18 AWG | 1 | about $3 | Most packs carry the socket half. Compare with yours |
| XT30 extension, 10 cm | 0 or 1 | about $4 | Only if the pack's lead is too short |
| JST-XH 2S balance extension, 15 cm, with a cap | 1 | about $3 | |
| 7-pin plug and socket, 2.54 mm, with leads, fits one way only | 1 | about $3 | |
| Small push button | 0 or 1 | about $1 | Only if the protection board needs waking |
| Low-voltage buzzer for 2S packs | 1 | about $3 | |
| Wire: 20 AWG red and black, 0.5 m each; 24 AWG red and black, 30 cm each; 28 AWG, a few colors | 1 set | about $12 | |
| Heat-shrink: thin, and 25 mm flat for the protection board | 1 set | about $5 | |
| Solder | 1 | about $5 | |
| Foam tape 1 mm, cable ties 2.5 mm, fiber card 0.5 mm, hot glue stick | 1 each | about $8 | |
| Nylon M2 washers, 0.5 mm | 6 | about $2 | |
| 3-pin servo extension, 10 cm | 0 or 2 | about $2 | Only if the claw leads fall short |
| Thermometer with a thin wire probe | 1 | about $10 | Many multimeters include one |

**About $95 to $105.**

## Total

**About $310 to $345** with the charger, spares and thermometer. Copies of the servo boards and servos in 10-packs at about $20 save roughly $20 more. Buyers report some 10-packs that spin on and on, so test each servo before trimming it.

## Tools

Small Phillips screwdriver; a long thin one (shaft under 5 mm, at least 45 mm long); 2 mm hex key; side cutters; soldering iron; hot glue gun; multimeter; calipers; USB-C data cable and a computer.
