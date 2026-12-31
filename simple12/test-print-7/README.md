# Test print 7: soft toe caps

Three rubber toe caps with different holes. They show which hole grips the leg's 9.0 mm peg without glue, and how soft the toe feels. Try them on the leg from test print 5.

| File | Hole | Mark on the rim |
|---|---|---|
| `TEST7-three-soft-caps.stl` | All three, laid out | |
| `TEST7-cap-8.6mm-one-notch.stl` | 8.6 mm | 1 notch |
| `TEST7-cap-8.8mm-two-notches.stl` | 8.8 mm, my first guess | 2 notches |
| `TEST7-cap-9.0mm-three-notches.stl` | 9.0 mm | 3 notches |

The outside is the same as the hard cap's, apart from the test notches. The final caps have no notches.

## Which rubber

- **TPU 95A**, for example Bambu "TPU 95A HF". Nozzle 0.4 mm.
- **It must not go into the AMS 2 Pro.** Bambu's guide lists TPU 95A as not usable there. Feed it from outside the AMS, by its own tube.
- "TPU for AMS" does go through the AMS, but it is much harder (68D). The toe would hardly give.

## Settings (Bambu P2S, Bambu Studio)

| Setting | Value |
|---|---|
| Filament profile | "Bambu TPU 95A HF", or "Generic TPU" for other brands. Keep its temperatures and speed |
| Layer height | 0.16 mm |
| Walls | 3 |
| Infill | 15%, gyroid |
| Top layers / bottom layers | 5 / 3 |
| Supports | Off |
| Brim | Off, or 3 mm if a cap comes loose |
| Which way up | As in the file: hole on the plate, round tip up |
| Plate | Any except the Cool Plate SuperTack |

Dry the filament first. The AMS 2 Pro's dryer stops at 65 °C, which Bambu says may not be enough for TPU. Print with fresh air in the room.
The roof of the hole prints over air, 9 mm wide. It may sag a little. The hole has 1 mm of spare depth for that.
About 2 g in all.

## What to check

1. Push each cap all the way on. Its rim should touch the leg.
2. Pull and twist it. Choose the loosest one that you can't pull off with two fingers.
3. Press the toe on a kitchen scale to about 1.3 kg. The leg should sink 1 to 1.5 mm.
4. Too hard: print it with 2 walls and 10%. Too soft: 25%.

## Calculated, not tested

| Rubber stiffness | 3 walls, 15%: give at 1.3 kg |
|---|---|
| 10 MPa (Bambu's own figure for TPU 95A HF is 9.8) | about 1.4 to 1.5 mm |
| 20 MPa (some other 95A brands) | about 0.9 mm |
| 40 MPa | about 0.5 mm |

The 1.3 kg (12.6 N) is the "hard step" used in the leg's strength test, about twice the robot's weight on one toe. The calculation pushes straight along the toe. In the robot the toe leans about 23 degrees when standing.
