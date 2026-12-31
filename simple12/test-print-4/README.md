# Test print 4: one hip, red ASA, printed the new way up

**OUTDATED (2026-12-30): use the hip in `test-print-5` instead.** This hip's opening pinches the round top of the motor.

Open `TEST4-hip-ASA.3mf`, or load the STL. Do not turn the part: the flat deck lies on the bed.

| Setting | Hip |
|---|---|
| Filament preset | ASA |
| Nozzle | 0.4 mm |
| Walls | 4 |
| Infill | 40% |
| Layer height | 0.12 mm |
| Slicer supports | off (two pull-out supports are already in the file) |
| Brim | outer brim only, 5 mm |

- **Air:** ABS and ASA give off fumes. Print them in a room with fresh air, and don't sit or sleep beside the printer.
- **Dry spools:** ABS and ASA must be properly dry. [Bambu lists 80 °C for 8 hours](https://wiki.bambulab.com/en/filament-acc/filament/dry-filament) in a hotter dryer. The AMS 2 Pro only reaches 65 °C, and Bambu says that may not dry them fully. Never dry them together with PLA.
- Open the 3MF **as a project** (File > Open Project), not with *Import*: by Bambu Studio's own code, an import throws the stored settings away.
- Set the brim yourself: it is not in the file. It holds the corners and the two narrow supports down.
- Check in the slicer that the walls, infill and layer height were kept. Set them by hand if you use the STL.
- Keep the printer closed while it prints, and leave the part inside until it has cooled.
- After printing, cut off the brim. Pull each support straight out, away from the motor block.

What changed since test print 3: the hip prints with its deck on the bed instead of on its side, has 4 walls and 40% infill instead of 6 and 100%, and has small hidden fills beside the motor block. The leg is still the one from test print 3.

What to try:
1. Does a real motor drop into the pocket, and do its two screws bite without splitting the plastic?
2. Does the motor's horn sit flat in its slot?
3. Does the leg turn freely on the small pin? The pin has a flat on one side on purpose.
4. Did the corners stay flat on the bed, and did the supports come out cleanly?

This is a test part. The final parts wait until the real motors and screen have been measured.
