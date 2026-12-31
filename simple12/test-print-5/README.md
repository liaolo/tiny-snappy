# Test print 5: motor pockets that let the cable in

Print the coupons first. Print the full leg and hip only after a real motor with an uncut cable fits the coupons.

| File | What it is | Walls | Infill |
|---|---|---|---|
| `TEST5-coupons-ASA.3mf` | All four coupons, laid out | in the file | in the file |
| `TEST5-coupon-leg-pocket.stl` | Leg pocket, cable window, screw holes | 3 | 12% |
| `TEST5-coupon-hip-pocket.stl` | Hip pocket with the teardrop opening | 4 | 40% |
| `TEST5-coupon-claw-pocket.stl` | Claw arm pocket | 2 | 7% |
| `TEST5-coupon-claw-lid.stl` | Lid that holds the claw motor | 2 | 15% |
| `TEST5-leg-ASA.3mf` / `.stl` | Full new leg, support built in | 3 | 12% |
| `TEST5-hip-ASA.3mf` / `.stl` | Full new hip, supports built in. Replaces TEST4 | 4 | 40% |
| `TEST5-shell-post-ASA.3mf` | Shell coupon: one middle post with its wall and a bit of roof | in the file | in the file |
| `TEST5-hull-tab-and-plate-ABS.3mf` | The black hull tab that goes under it, and a piece of the bottom plate | in the file | in the file |
| `TEST5-coupon-shell-post.stl` | Same shell post | 2 | 10% |
| `TEST5-coupon-hull-tab.stl` | Same hull tab | 2 | 10% |
| `TEST5-coupon-plate-piece.stl` | Same plate piece | 3 | 25% |

- Nozzle 0.4 mm, layer height 0.12 mm, slicer supports off. Do not turn the parts.
- **Air:** ABS and ASA give off fumes. Print them in a room with fresh air, and don't sit or sleep beside the printer.
- **Dry spools:** ABS and ASA must be properly dry. [Bambu lists 80 °C for 8 hours](https://wiki.bambulab.com/en/filament-acc/filament/dry-filament) in a hotter dryer. The AMS 2 Pro only reaches 65 °C, and Bambu says that may not dry them fully. Never dry them together with PLA.
- Open the 3MF **as a project** (File > Open Project), not with *Import*: by Bambu Studio's own code, an import throws the stored settings away.
- ASA: keep the printer closed until it has cooled. Set an outer brim of 5 mm by hand for the hip.
- PLA works for these fit tests: choose a PLA preset. PLA shrinks less than ASA, so holes and pockets come out slightly bigger. A tight fit in PLA will be tighter in ASA.
- The coupons are about 16 g together, the leg about 12 g, the hip about 11 g (slicer support and brim not counted).
- Check in the slicer that walls, infill and layer height were kept. Set them by hand if you use an STL.

## How the motor goes in

See `how-the-motor-goes-in.png`.

1. Leg: push the plug through the pocket and out of the side window. Pull the cable after it.
2. Hold the motor with its cable end at the window. Push it a little toward the far end, so the cable lies flat in its channel.
3. Press it down. Near the bottom it slides back into place by itself.
4. Put in the two ear screws (M2 x 8).

Cut both ears off each claw motor, flush with its case, or it doesn't go into the claw pocket. Then it works the same way: the plug goes down the slanted way first. The hip has no channel: the motor's round top goes in first and the cable stays outside.

## Shell post coupon

The old posts were hardly joined to the shell. See `shell-holders-before-after.png`.

- These need **slicer supports ON, from the bed only**, for the shell post and the hull tab. The 3MF files have supports on; tick *On build plate only* yourself. This is the opposite of the other coupons.
- About 5 g red ASA and 2 g black ABS, supports not counted.

1. Stack them: plate piece at the bottom with the wide screw recess facing down, hull tab on it, shell post on top.
2. Put one M2 x 10 screw in from below and tighten it by hand.
3. Does the gap close, and does the post stay firmly on the wall?
4. Take it apart and try to bend the post off the wall with your fingers. It is meant to hold.
5. Look at the outside of the red wall and roof in low light. Can you see a mark where the post joins? If yes, tell us before the real shell is printed.

The coupon's cut edges make it softer than the whole shell.

## What to check

1. Does the motor go all the way down with its cable, without force?
2. Does it sit still before the screws are in? A tiny slide along the case is normal.
3. Do the screws bite at both ends, without the thin wall beside the cable bulging?
4. Does the round top drop through the teardrop, with the blue motor and with the black one?
5. Please measure: how far the cable stands off the case when bent flat, and the plug's width and thickness.

These are test parts. The final parts wait until the real motors and screen have been measured.

## Results

- 2026-12-30: toe cap (`TEST5-toe-cap-one.stl`, 9.2 mm hole) fits the 9.0 mm peg of the printed PLA leg perfectly. Keep this size. **That was a PLA leg:** the fit on an ASA leg is not known yet, so try it on the first one.
