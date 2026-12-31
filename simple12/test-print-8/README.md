# Test print 8: does the power bank fit, and does the hull go on

Three small PLA pieces, about 13 g in all if printed solid, plus a little support. My guess is 1 to 2 hours. That is grams divided by 5 to 10 g per hour, and at 0.2 mm layers it may be quicker. No slicer has opened these files, so look at the time Bambu Studio shows.

`TEST8-fits.3mf` holds all three with their settings. Open the 3MF **as a project** (File > Open Project), not with *Import*: by Bambu Studio's own code, an import throws the stored settings away. Then compare with the table. The STL files are the same pieces one by one.

| Setting | Value |
|---|---|
| Plastic | Any PLA |
| Layer | 0.2 mm |
| Walls / infill | 3 / 15% |
| Supports | Only on the hull corner. Tick *On build plate only* yourself |
| Which way up | As in the file |

PLA shrinks less than ABS. So this shows whether the sizes are right, not how the final ABS parts come out.

## 1. The bay: `TEST8-bay`

It has the robot's own rails, stops, tail door face and distances. Print it now. Trying it needs the real bank and both cables.

1. Plug the power cable into the bank. Lay the bank between the low rails, with that plug at the end with the small wall.
2. Push the bank against the two stops.
   - **Good:** it lies flat and moves sideways a little. The foam fills the rest.
   - **Bad:** it jams between the rails, or it is higher than the tall wall. That wall is 27 mm, the most that fits under the roof.
3. The plug must end before the small front wall. If it pushes the bank back, the plug is too long.
4. **Bank with USB-C at the other end:** push in the flat right-angle plug. It must fit between the bank and the tall wall, in the shallow pocket, without bending. Lay its cable along the bank, above the low rail.
5. **Bank with both sockets at one end:** both plugs must fit side by side there.

Write down: the bank's length, width, height and weight, how far each plug stands out, and any place that touches.

The bay doesn't test the way in through the tail opening. A bank up to 40.5 mm wide and 27 mm high is meant to pass.

## 2. The corner: `TEST8-hull-corner` and `TEST8-plate-corner`

Cut straight out of the real hull and bottom plate, at the place where they touched before. Needs nothing else, so do this one first.

1. Clean off the support.
2. Put the plate piece on the table with its two thin walls up. Lower the hull piece straight down over its corner, until the hull's tab lies on the plate and the two screw holes line up. An M2 screw through both holes helps.
   - **Good:** it goes down without force. The gap to the thin wall is about half a millimetre.
   - **Bad:** it scrapes, or has to be bent. Then don't print plate 1 yet.
