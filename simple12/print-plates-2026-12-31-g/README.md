# Print plates for model next-model-2026-12-31-g

For a Bambu P2S (256 x 256 mm bed), 0.4 mm nozzle. `layout.png` shows every plate. Nothing here has been printed yet, and no slicer has opened these files. Against `print-plates-2026-12-31-f` plates 1 and 3 are new: ribs in the lower hull are tidier, and the speaker pocket in the top shell is stronger. Use these, not the `-f` files. Walls, infill, layer height and supports are stored in each file: **check that Bambu Studio kept them.**

## Opening a file

1. Open the 3MF **as a project** (File > Open Project), not with *Import*: by Bambu Studio's own code, an import throws the stored settings away.
2. Bambu Studio may say that the file is not from Bambu Lab and that it loads only the shapes. By its code the settings of each part should still be there, but we couldn't try it.
3. So compare **every part** with the settings table below: walls, infill, layer, supports.
4. For the top shell and the lower hull, *On build plate only* must be ticked under Support. It is stored in the files, but look. Without it, supports grow inside the shell, where they are hard to get out.

## Print now, or wait for the real part

**First:** `test-print-8` (PLA, small). It tries the bank's bay and the hull's corner.

| Part | On plate | Print now? | Measure or try first |
|---|---|---|---|
| Claw tips, palm edges, finger edges | 5 | **Now** | Nothing. White PLA |
| Leg covers, hard toe caps | 5 | **Now** | Nothing. Try them on the leg from test print 5 |
| Weight lids, marker plate | dock 2 | **Now** | Nothing |
| White line, cushion, sign | dock 4, dock 3 | **Now**, if you're happy with the dock's look | Nothing |
| Palm lids | 4 | Wait | They go with the claw arms |
| Hips, legs, shoulders | 3, 4 | Wait | A real MG90S **with its cable uncut**: does it go in, does the cable get out, does the round arm sit flush |
| Claw arms, fingers | 3, 4 | Wait | The same motor. Cut both ears off each claw motor, flush with its case, then try it |
| Bottom plate | 1 | Wait | The bank and both plugs in the test bay; the motor's round arm; the test corner |
| Lower hull | 1 | Wait | The test corner. The real camera's head (drawn 8.5 x 8.5 mm, lens 7.1 mm round) and its ribbon |
| Camera clamp | 1 | Wait | The camera's thickness (drawn 3 mm behind the lens part) |
| Tail door | 1 | Wait | How far the right-angle plug stands out (at most 6 mm) |
| Belly block | 1 | Wait | The nickel strip's width (drawn 15 mm) and its folded ends |
| Electronics wall | 2 | Wait | The camera board and the servo board: size, screw holes, where the plugs are |
| Face tray | 2 | Wait | The screen without its back cover: size, screw posts, where its cable comes out |
| Top shell | 3 | Wait, print it **last** | The speaker (room for 40.6 x 20.6 mm), and the tray with the screen in it. It is the biggest part and needs all the others to be right |
| Dock base | dock 1 | Wait | The micro switch (drawn 20 x 10 x 6 mm), the M3 x 25 screws with dome nuts, the springs |
| Power shelf | `power-option` | Wait | Only if you choose that option |

If a real part is more than about 0.3 mm bigger than drawn, stop and change the model first.

## The plates

**Only plate 5 and dock plates 2, 3 and 4 can be printed whole now.** The others wait, as the list says.

| File | Plastic | Parts | Height | Grams, without supports | Rough time |
|---|---|---|---|---|---|
| `robot-plate-1-abs.3mf` | black ABS | Lower hull, bottom plate, belly block, tail door, camera clamp | 52 mm | 55 | 5 to 11 h |
| `robot-plate-2-abs.3mf` | black ABS | Face tray, electronics wall | 37 mm | 14 | 1.5 to 3 h |
| `robot-plate-3-asa.3mf` | red ASA | Top shell, 2 claw arms, 3 legs, 1 shoulder | 51 mm | 123 | 12 to 25 h |
| `robot-plate-4-asa.3mf` | red ASA | 1 leg, 4 hips, 1 shoulder, 2 fingers, 2 palm lids | 37 mm | 65 | 7 to 13 h |
| `robot-plate-5-pla.3mf` | white PLA | 4 leg covers, 4 hard toe caps, 4 claw tips, 2 palm edges, 2 finger edges | 26 mm | 13 | 1.5 to 3 h |
| `dock-plate-1-abs.3mf` and `dock-plate-2-abs.3mf` | black ABS | Dock base; marker plate and 2 weight lids | 28 mm, 3 mm | 135 together | 14 to 27 h |
| `dock-plate-3-asa.3mf` | red ASA | Dock sign, dock cushion | 38 mm | 52 | 5 to 10 h |
| `dock-plate-4-pla.3mf` | white PLA | White line | 1 mm | 1 | under 0.5 h |

**The times are guesses:** grams divided by 5 to 10 g per hour, which I assumed for 0.12 mm layers. Supports add grams and time. Bambu Studio shows the real figures. No slicer was installed on the computer that made these files, so none of them has been sliced.

Robot: 69 g ABS, 189 g ASA, 14 g PLA. Dock: 135 g ABS, 52 g ASA, 1 g PLA. Supports, brims and failed prints come on top.

## Settings

| Part | Walls | Infill | Layer | Supports |
|---|---|---|---|---|
| Top shell | 3 (was 4) | 25% (was 10%) | 0.12 | **On, from the bed only** |
| Lower hull | 3 (was 2) | 40% (was 10%) | 0.12 | On, from the bed only |
| Bottom plate | 3 (was 4) | 35% (was 50%) | 0.12 | Off |
| Face tray | 3 | 100% | 0.12 | On |
| Electronics wall | 4 | 30% | 0.16 | Off |
| Belly block | 3 | 15% | 0.12 | Off |
| Tail door | 3 | 25% | 0.12 | On |
| Camera clamp | 3 | 40% | 0.12 | Off |
| Legs | 3 | 12% | 0.12 | On |
| Hips | 4 | 40% | 0.12 | On |
| Claw arms | 2 | 7% | 0.12 | On |
| Shoulders | 3 | 25% | 0.12 | On |
| Fingers | 3 | 15% | 0.12 | On |
| Palm lids | 2 | 15% | 0.12 | Off |
| White leg covers | 2 | 15% | 0.12 | On |
| Hard toe caps | 4 | 60% | 0.12 | Off |
| Claw tips | 4 | 40% | 0.12 | Off |
| Palm and finger edges | 2 | 15% | 0.12 | Off |
| Dock base / marker plate / sign / cushion | 2 / 2 / 3 / 2 | 10 / 15 / 15 / 12% | 0.12 | Off |
| Weight lids | 3 | 100% | 0.12 | Off |
| White line | 2 | 100% | 0.12 | Off |

- Don't turn the parts. They lie the way that their strength was calculated.
- The slicer adds the supports in these files. `TEST5-leg-ASA` and `TEST5-hip-ASA` have their supports drawn in: with those, slicer supports stay off.
- **Air:** ABS and ASA give off fumes. Print them in a room with fresh air, and don't sit or sleep beside the printer.
- **Dry spools:** ABS and ASA must be properly dry. [Bambu lists 80 °C for 8 hours](https://wiki.bambulab.com/en/filament-acc/filament/dry-filament) in a hotter dryer. The AMS 2 Pro only reaches 65 °C, and Bambu says that may not dry them fully. Never dry them together with PLA.
- Use the ASA and ABS profiles as they come. Keep the printer closed until it has cooled down. Set a 5 mm outer brim by hand for the hips, bottom plate and dock base.
- Print the shell alone if you want less to lose from one failed part: right-click the others in Bambu Studio and remove them, then print them later.
- Soft toes instead of the hard caps: see `test-print-7`. TPU can't go through the AMS 2 Pro.
