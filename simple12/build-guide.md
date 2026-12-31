# Build guide: Tiny Snappy with 12 servos

For model `next-model-2026-12-31-g`. Screw sizes, wires and shopping list: `fasteners-and-wires.md`. Printing: `print-plates-2026-12-31-g/README.md`.

**Not proven yet.** No complete robot has been built from this. Steps marked **(unproven)** were only checked in the 3D model. Stop if something needs force.

## Before you start

1. Measure one motor: case 22.8 x 12.2 mm, ear holes 8.25 and 19.25 mm from the shaft. If yours differs by more than 0.2 mm, tell us before printing.
2. Get a power bank with **no built-in plug**, 5 V 3 A out, and power out while it charges. Two kinds fit: both sockets on one short end (at most 80.5 x 40.5 x 27 mm), or USB-A at one end and USB-C at the other (at most 75 x 40.5 x 27 mm). About 100 g is best. The list is in `fasteners-and-wires.md`. **(unproven: no bank is confirmed for all of this)**
3. **Try the bank on the table first.** Use the socket that will power the robot.
   - **Charging:** let the bank power something, plug its charger into USB-C, then pull the charger out. The power must not stop, not even for a moment. If it does, the robot restarts at the dock.
   - **3 A:** put a USB load tester on it, set to 3 A, for 10 minutes. The bank must not switch off or get hot, and the tester should show at least 4.75 V. Without a tester this stays unproven: motors moving on a box draw less than walking.
4. Put the programs on the camera board and the screen board, as `firmware/README.md` says.
   - **Never plug a computer into the screen while its power plug is in.** First pull the screen's power plug from channel 14. On this screen the USB-C socket and the power plug are the same line, so the computer and the power bank would push against each other. The camera board doesn't have this problem.
   - The screen board has a small slide switch for its power. Slide it until the eyes light up, and leave it there.
5. Power and capacitor, on the servo board:
   - Connect the bank for a moment with the power cable's bare wires apart, and measure which one is plus. Don't trust the colours. Unplug the bank.
   - Look whether a capacitor (a small upright can) is already fitted on the board. If it says 1000 uF or more and 10 V or more, add none.
   - If there is none, or a smaller one, add one: **1000 uF, 10 V or more, at most 8 mm wide and 20 mm long.** Its legs go into the blue terminal together with the two wires, without solder. **The leg beside the stripe goes to minus, with the black wire.** The wrong way round it can burst. Put tape round the bare part of the legs.
   - Lay it flat on the board beside the blue terminal, below the servo plugs, on the side without the big black chip. Hold it there with thin foam tape. **(unproven: the model has the room, but nobody has tried it)**
   - Tighten, then pull each wire and each leg by hand. All four must hold. If they don't fit, stop and tell us.
   - Connect the bank and measure 5 V at the terminal, with + and - the right way round. The bank must start with the capacitor on. Unplug the bank, and connect the camera board as in part 6.
6. Mark each servo plug with its channel number:

| | Left | Right |
|---|---|---|
| Middle hip | 0 | 1 |
| Rear hip | 2 | 3 |
| Middle leg | 4 | 5 |
| Rear leg | 6 | 7 |
| Arm | 8 | 9 |
| Claw | 10 | 11 |

Left is the robot's own left.

7. Plug the motors in, bare, without horns. On the robot's web page: Settings > Servo Setup > *Centre all servos*. Try each one with *Test*. Then unplug them and **don't turn their shafts by hand**.
8. Cut 12 one-arm horns so that 14 mm is left from the centre of the hole to the tip.

**The joints' positions when a horn goes on**, with the motor centred. Take the nearest tooth. The web page corrects up to 12 degrees later:

| Joint | Position |
|---|---|
| Middle hips | Leg 6 degrees forward |
| Rear hips | Leg 15 degrees back |
| Thighs | 37 degrees up |
| Arms | 100 degrees (72 is low in front, 180 is straight up) |
| Claws | Shut |

Tools: Phillips screwdriver with a shaft of 3 mm or less and 60 mm long, side cutters, wire stripper, crimp tool, multimeter, scissors. No soldering iron. Also have ready: superglue gel. Try it on a scrap first, and keep it away from the camera lens, the clear window and the motor shafts. And foam tape, electrical tape and 8 small cable ties.

## 1. Clean the prints

1. Take off all supports, above all inside the motor pockets and the shell's six posts.
2. Try one screw of each length in its hole before you build.

## 2. Hips (4 times)

1. Put a motor into the hip, round top first. The cable stays outside. Two M2 x 8 through its ears.

## 3. Legs (4 times)

1. Push the plug through the leg's pocket and out of the side window. Pull the cable after it.
2. Push the motor a little toward the far end, press it down, and let it slide back. Two M2 x 8.
3. Slide the leg onto the hip's pin. The motor's shaft goes in from the arm's open end.
4. Hold the thigh in the position from the table, press the horn on and tighten its own small screw.
5. Glue on the white cover with a little superglue gel, and push on the toe cap.

## 4. Claw arms (2 times)

1. Cut both ears off each claw motor, flush with its case.
2. Push its plug down the slanted way first, then put the motor in. Close the palm lid with two M2 x 8.
3. Fit the finger with the claw shut: horn and horn screw on one side, one M2 x 6 on the hinge side. It must turn freely. Glue on the white claw tips and edges.
4. Put the arm-roll motor into the shoulder with two M2 x 8.
5. Join arm and shoulder in the position from the table, with the horn and its screw. If the arm is in the way, tilt the screwdriver slightly.

## 5. Bottom plate

Keep this order. Later parts cover the earlier screws.

1. Set the four hip horns into the plate from above. Hang each hip below it in the position from the table, and tighten its horn screw.
2. Fix both shoulders with three M2 x 5 each, from above.
3. Fold the two nickel strips around the belly block. First find the plus wire of the charging cable: plug its cut-off USB-A half into a charger, keep the bare ends apart, and measure which colour is plus. The other half has the same colours. Crimp the two ring terminals onto the robot's half, then screw each strip on with one M2 x 5 and its ring: **front = plus, rear = minus.** Usually red is plus, but go by what you measured. With nothing plugged in, check with the multimeter's beeper: the plus wire to the front strip beeps, front strip to rear strip doesn't.
4. Fix the belly block with four M2 x 10, from above. Lead the charging cable up through the plate.
5. Lead all servo cables up through the slots at the sides, not past the plate's edge. Lay the spare length of the hip, leg and arm cables in the side pockets, and hold it with cable ties. The claw cables go straight on, not through the pockets.

## 6. Electronics wall

1. Set the camera board into the wall's two lower grooves and fix its top with two M2 x 6.
2. Screw the servo board to the back with four M2 x 6, heads at most 3.7 mm wide.
3. The power cable and the capacitor are already in the blue terminal. Check that all of them sit tight now, as you can't reach them later.
4. Connect the camera board to the servo board: SDA, SCL, GND, 3V3. Follow the printed names.
5. Set the wall on its three cones. Three M2 x 8 from above.
6. **Measure before anything else is plugged in:** connect the bank for a moment. The blue terminal must show 5 V, with + and - the right way round. Unplug the bank again.
7. Connect the camera board's power: channel 15, V+ to its + and GND to its - on the green terminal "Power IN". Nothing goes on channel 15's signal pin.
8. Plug in the 12 servos by their numbers.

## 7. Face and shell

1. Stick the dark window film to the back of the clear sheet, and the sheet to the tray's front. Take off the screen's clear back cover. Set the screen in from behind on thin foam tape.
2. Fix the tray into the shell with four M2 x 5. Longer ones may come through the front.
3. Stick the speaker under the roof with foam tape.
4. Clip the camera into the hull's nose with its clamp, two M2 x 6. Do this while the hull is still loose.
5. Lower the black hull straight down onto the plate. Now open the ribbon latch on the camera board, push the camera's ribbon in, and close it. The ribbon is only 75 mm long, so it can't be connected before the hull is on.
6. Plug the screen's power cable into channel 14, but not yet into the screen. **Connect the bank for a moment and measure the free plug:** 5 V on the pin marked 5V, minus on G. A reversed plug can kill the screen. Unplug the bank.
7. Hold the shell just above the hull. Connect the screen's power and data cables, and the speaker. **Connect the bank for a moment: the eyes must light up.** If they don't, check the screen's slide switch, as you can't reach it later. Unplug the bank, then lower the shell straight down.
8. Turn the robot over and drive six M2 x 10 up into the shell. Move the legs out of the way for each one.

## 8. Power bank (unproven)

1. Stick a cloth ribbon, about 10 mm wide, under the bank with double-sided tape. Let its end hang out at the back. It pulls the bank out later.
2. Is the bank smaller than 80.5 x 40.5 x 27 mm? Stick foam strips on it. The table in `fasteners-and-wires.md` gives the thickness. Put no foam between the bank and its two stops, unless a plug needs the room.
3. Pull both cables out through the tail.
4. **Bank with both sockets on one end:** plug both cables in outside the robot. Slide the bank in, sockets first, until it rests against the two stops. The cables fold up in front of it.
5. **Bank with USB-A in front and USB-C at the tail:** plug in the USB-A cable outside the robot. Lay the flat charging cable along one side of the bank, above the plate's low rail. Slide the bank in, USB-A first, until it rests against the two stops. Then push the flat right-angle plug into the USB-C socket, and put the foam pieces on both sides of it.
6. Don't push hard. Tuck the ribbon in and close the tail door. If it doesn't close easily, the plug stands out more than 6 mm: use a flatter one.
7. **Measure the two belly strips** with the bank in and switched on, away from the dock: 0 V between them. If there is voltage, take the bank out and don't use the dock.

To take it out: open the tail door, unplug a USB-C plug that sits at the tail, pull the ribbon, then unplug the rest outside.

## 9. First power

1. Lift the robot onto a box so that its legs hang free.
2. Switch the bank on. On the web page, *Centre all servos*, correct each joint until it sits as in the table at the start, and save. Then *Test* one motor at a time. If one goes the wrong way, press *Flip*.
3. Switch off at once if a motor hums, gets hot or pushes against something.
4. Only then let it stand, and later walk. **First walks: on a smooth, hard floor only, no rugs.** At a rug's edge the simulation needed up to 4.6 A, and the bank gives 3 A.

## 10. Dock

1. Fit the two contacts: M3 x 25 screw, spring, cap nut on top, two nuts below with the ring terminal between them.
2. Fit the switch. Red wire of the supply cable to the switch's COM. A short piece of red wire from NO to the ring of the contact nearer the sign (plus). Black wire straight to the ring of the other contact (minus).
3. Screw on the cushion and the sign with two M2 x 10 each, from below.
4. Fill both pockets with dry sand in small bags, or coins. Close each lid with two M2 x 6.
5. Glue on the marker plate and the white line with superglue gel, and the paper marker with a glue stick. Press in the six feet.
6. **Measure before the robot goes on:** 5 V only while the switch is pressed, front contact plus.
7. Put the robot on, wait a minute, and take it off. Measure the belly strips again: 0 V. (On the dock they carry the dock's 5 V, as they should.)
8. If the bank charges slowly, see "Faster charging" in `fasteners-and-wires.md`.

## Still open

- Where the real bank's sockets are, and whether it keeps the robot running at the moment the dock starts and stops charging it.
- How far a real flat right-angle USB-C plug stands out. The model allows 6 mm; no shop gives the number.
- **Middle hips can touch rear hips.** With a middle hip 12 to 14 degrees back and the rear hip on that side 3 to 4 degrees forward, the parts overlap, and the program still allows it. Its own walks don't go there. Don't move the hips there by hand.
- Whether the capacitor's legs and both wires hold together in the blue terminal.
- Whether all cables fold as drawn. Cables were only checked as simple paths.
- Strength figures are calculated, and vary by 10 to 20% between runs of the same shape. With badly bonded layers, several places have only 10 to 30% to spare at the test load. The camera's holder was the weakest and is stronger now: about 2.8 kg with badly bonded layers.
