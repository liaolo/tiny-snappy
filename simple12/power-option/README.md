# Optional power upgrade: does it fit?

A study with one small part. It is not in the main model `next-model-2026-12-31-g`. Nothing here was tested on a real part. Weights in sections 1 and 2 are from the 3D model and leave out about 25 g of wires: the real robot is nearer 661 g than 636 g.

## 1. Trigger and converter with the small bank: fits, but not with every bank

**It doesn't work with the Futurizta Pixy Mini.** The trigger needs a USB-C socket for power out, and that bank's only USB-C socket is needed for charging. It needs a bank with two USB-C sockets, or none of the charging dock.

The gaps and weights below were worked out with a 23.7 mm high bank in model `-d`. The shelf's place is the same in `-e`, `-f` and `-g`.

One hidden shelf (`POWER-shelf.stl`, black ABS, 3.3 g) holds both boards under the roof, above the servo plugs. The outside doesn't change.

| Part | Size | Place | Weight |
|---|---|---|---|
| 9 V trigger, Joy-it COM-ZY12PDN-ST | 31.5 x 15 x 14 mm | Shelf, front right, its USB-C socket to the left | about 8 g, guessed |
| 5 V 5 A converter, Lumenier size | 46 x 25 x 7 mm | Shelf, behind the trigger | 12 g |
| Shelf | 63 x 46 x 7 mm | On the servo board's two upper screws | 3.3 g |

- Smallest gaps: trigger to roof 1.2 mm, trigger to servo board 2.1 mm, shelf to bank 5.2 mm, converter to bank 7.0 mm. With the largest bank, 27 mm high, that is 1.9 and 3.7 mm.
- The robot gets 23 g heavier (635 to 658 g), and its balance moves from 2.44 to 1.99 mm forward. The limit is 0 to 2.5. With a 120 g bank of the largest size it is about 0.3 mm, close to the edge.
- Print the shelf as it lies in the file, 3 walls, 25% infill, 0.12 mm layers, no supports.
- Use two M2 x 8 screws in place of the M2 x 6 ones at the servo board's top. Hold both boards with small cable ties through the shelf's holes.
- It comes out together with the electronics wall.

**Wiring without solder:** a 15 to 20 cm USB-C to USB-C cable goes from the bank to the trigger. The trigger's screw terminal takes the converter's input wires. The converter's output wires go to the servo board's blue terminal. Cut off their servo plug and strip them.

**What could go wrong**

- **It isn't a real 5 A with a small bank.** 20 W at 9 V gives about 3.6 A at 5 V.
- **The dock may switch the robot off.** Many small banks fall back to 5 V while charging. The Lumenier converter needs at least 7.2 V.
- **Heat (my estimate only):** about 1 W is lost in normal use and 2.2 W at full load. That is about 25 to 30 °C above the room in normal use. At constant full load it could be about 65 °C above, close to where ABS and ASA soften. Don't run it at full load for long, and measure it first.
- The shop lists the Lumenier converter as discontinued. Buy only one with bare wires or screw terminals already on it.

**Section 2 was worked out on the older model `-c` and not repeated.**

## 2. INIU P50 (83 x 52 x 26 mm, 160 g) as a real 5 A source: does not fit as the robot is now

With 27 W (9 V 3 A) the converter could give about 4.9 A, so the power is about right. The body isn't:

| Check | Result |
|---|---|
| Lying flat in the bay | The bank clears the shell, hull and tail door, but not the plate's rails, stops and cable fences |
| In through the tail | **No.** The opening passes a bank about 48 mm wide. This one is 52 mm |
| Balance | **No.** With trigger and converter the robot weighs 722 g, and its balance is 2.6 mm behind the limit's rear edge |
| Plug | Sockets on a short end leave 14 mm for the plug, or 20 mm if the socket is at least 10 mm off the middle |
| On its edge, or crosswise | No. It hits the shell |

**What would have to move:** the bank's rails and stops, both fences for the spare servo cable, and about 30 g of extra weight in the nose. The bank would go in from above, with the shell off (6 screws), instead of through the tail. Or the tail opening gets at least 5 mm wider, which changes the look.

I couldn't confirm the P50's exact outputs, where its sockets are, or whether it gives power while it charges.

## 3. A 7.4 V battery (two 18650 cells) with a 5 V regulator: not for the first robot

**Verdict: stay with the 3 A bank.** The battery alone fits, and the idea could give a real 5 A. But no complete set passed: the 8 A regulator spoils the balance, no pack was found with the right size, plugs and current limit together, and the charger's manual rules out charging alone in the dock. Leave the space free and come back to this later.

**Does it fit?** Worked out in model `-g` with plain boxes, a guess of 75 mm for the charger with both plugs in, and a guessed space for the servo plugs.

| Parts inside | Result |
|---|---|
| Pack alone, 67 to 70 mm long, up to 39 x 20 mm | Fits in the bank's place, and goes in and out through the tail |
| + Hobbywing 8 A regulator + charger, pack 18 or 19 mm high | Only with 0.7 to 1.2 mm to spare, and the regulator lies right above the battery. Too tight for real parts and wires |
| The same, pack 20 mm high | **No place found** |
| + a small 5 A regulator (46 x 25 x 7 mm) + charger | Fits, 1.0 to 1.3 mm at the tightest (charger to roof). Needs a new shelf |

Fuse, switch and spare wire are not in these boxes. There is only 6 to 9 mm behind the pack for its plugs.

**Weight and balance** (wires included; the limit is 0 to 2.5 mm forward):

| | Weight | Claws down | Arms straight up |
|---|---|---|---|
| Robot `-g` today | 661 g | 2.2 mm forward | about 0.9 mm behind |
| 95 g pack, 8 A regulator where it fits | 701 g | **0.3 mm behind** | **3.3 mm behind** |
| 105 g pack, small 5 A regulator | 690 g | 1.9 mm forward | 1.1 mm behind |

One maker gives 95 g for a pack of 70 x 19 x 37 mm. A protected one is listed at 122 g.

**Charging from the dock**

- The strips give 5 V and the charger (RadioLink CM210) takes 5 V by USB-C, so the dock's shape could stay. At full speed it would want about 3.1 A by its own figures (8.4 V, 1.5 A, 82%). That is more than the 3 A brick. It is meant to slow down when the supply sags.
- **Are the strips dead off the dock? Unknown.** The maker doesn't say whether battery voltage can leak back out. Measure it first.
- **Running while charging: not documented.** The charger is meant to stop when the battery is full. A robot drawing power at the same time can hide that moment ([Battery University](https://batteryuniversity.com/article/how-to-charge-li-ion-with-a-parasitic-load)). The manual also doesn't say that it starts again later, so a robot waiting in the dock could slowly run flat.
- The manual says to connect the supply first and the battery second. In our dock the battery is always connected.

**Without solder:** not solved yet.

- The charger takes the pack's 3-pin balance plug (XH) directly.
- The 8 A regulator has a small red plug and an on/off switch on its input. I couldn't confirm that either may carry 4 to 7 A. Its output wires can be stripped for the blue terminal.
- Ready-made XT30 leads with bare ends exist, but a pack with an XT30 plug in this size wasn't found.
- The fuse (about 7.5 A) belongs in the plus wire, right at the pack. The switch comes after it, behind the tail door. **The balance plug's wires would still have no fuse.**
- The 8 A regulator has a 5 V / 6 V switch. At 6 V it could destroy the camera board. It would have to be fixed at 5 V.

**Safety, compared with a finished power bank**

- A power bank is one tested product. Here we would be building our own from a bare battery, a charger and a regulator, and nobody has tested them together.
- **This can cause a fire.** The cells can push a very large current through a short circuit. A pinched wire in a walking robot is a real way to get one.
- **The charger's manual says: supervise charging, keep it away from anything that burns, and keep it away from children under 14.** A robot that charges itself in a plastic body, with nobody watching, breaks the first two. The manual also names only LiPo batteries, not 18650 cells.
- **The protection board may be too weak.** 5 A at 5 V needs about 3.8 A from the pack, and 4.3 A when it is low. 8 A needs 6 to 7 A (90% efficiency assumed). One listed pack allows 4 A of steady current. The one with 8 A is 70 x 28 x 48 mm, too big. Whether the board also guards charging through the balance plug is unknown.
- **Heat:** about 3 W in the regulator at 5 A, and up to about 3 W in the charger (my estimates). In the layout that fits, the 8 A regulator is about 1 mm above the battery. One pack's datasheet allows charging only up to 45 °C.
- The regulator draws 60 mA even at rest. That empties a 2500 mAh pack in about 40 hours, so the off switch is a must.

**Before anyone uses it, all of this would have to be true:** a pack with built-in protection for at least 8 A, a balance plug and a datasheet; a charger whose maker allows a load and unattended charging; a fuse at the pack; plugs rated for the current; strips measured dead off the dock; and a long test outside the robot, on a surface that can't burn, with someone watching. Until then: charge it only outside the robot, and never alone.

**Price**

| Part | Price | Checked |
|---|---|---|
| Hobbywing 8 A regulator, 42 x 39 x 9 mm, 36 g | $18.49 | Page opened, in stock |
| Charger, 40.5 x 21 x 15 mm, 9 g | €14.75 without VAT, or 176 kr | Both pages opened, in stock |
| Pack, 3000 mAh, 66 x 36.9 mm | $23.98 | Page opened, but it's **not suitable**: 4 A, and no balance plug |
| Fuse holder, leads, shipping | ? | Not confirmed |

That is roughly $60 before the last line, and still without a suitable pack. The $11.99 pack from the earlier idea couldn't be checked, as its page didn't load. The small regulator from section 1 is discontinued. Pololu's 5.5 A one costs $44.95 and comes without wires.

## 4. Geekworm X1209 board (5.1 V, 6 A) with one or two 18650 cells: does not fit

**Verdict: no, with one cell or two.** The cells fit in the bank's place. The board doesn't fit anywhere, lying flat or standing up. It also switches itself off after 3 seconds when no Raspberry Pi is connected, says the maker's own picture, and our robot has none.

![Where the board would have to go](x1209-fit.png)

Worked out in model `-g` with boxes. **Estimated from photos:** the board's heights, its weight (35 to 50 g), the size and weight of the cell holders, and the space for the servo plugs. The board's outline and the places of its parts come from the maker's drawing.

**Why it doesn't fit**

- The board is 65 x 56.8 mm. With its socket strip below and its pins and power socket on top, it is about 21 mm high without any plugs in.
- Above the cells, a part 65 mm wide can only be about 54 mm long and 8 mm high. The electronics wall and servo board stop it in front, the speaker's frame behind, and the roof above.
- Even as a bare sheet, without any parts on it, I found no place for it. Taking out the speaker or the cells doesn't help.
- With the wall gone it goes in, just. But the wall carries the servo board and the camera board, so the whole front would need a new layout.

**The cells alone**

| | Size with holder (estimate) | Result |
|---|---|---|
| A: one cell | 77 x 21 x 20 mm | Fits, and goes in and out through the tail. 0.3 mm to the tail door |
| B: two cells | 77 x 41 x 21 mm | The same, but 0.5 mm wider than the 40.5 mm we allow for a bank. Measure the real holder first |

**Weight and balance**, if the board could sit above the cells (wires included; limit 0 to 2.5 mm forward):

| | Weight | Claws down | Arms straight up |
|---|---|---|---|
| Robot `-g` today | 661 g | 2.2 mm forward | 0.9 mm behind |
| A, board 35 to 50 g | 642 to 662 g | **3.7 to 5.8 mm forward, too far** | 0.5 to 2.5 mm forward |
| B, board 35 to 50 g | 691 to 716 g | 1.4 mm forward to **0.8 mm behind** | **1.6 to 3.7 mm behind** |

The ranges also cover moving the board 16 mm along the body.

**Largest board that could go above the cells**, with everything on it, its plugs and the bend of its cables, and 1 mm free all round:

| Height | Largest outline (across x along the body) |
|---|---|
| 8 mm | 68 x 54 mm |
| 10 mm | 62 x 54 mm |
| 12 mm | 60 x 36 mm |
| 16 mm | 68 x 22 mm |
| 18 mm | 60 x 22 mm |
| 20 mm or more | Nothing useful |

It's the same for one cell and two, as the cells are almost equally high. The board goes in from above with the shell off, and needs a new shelf. The cells can still come out through the tail.

**For any other board with 3.7 V cells**

- 4.5 A at 5.1 V needs about 7 A from the cells (90% efficiency and 3.5 V assumed). One cell must give all of it, so it has to be a high-current type. Two in parallel share it.
- The small white XH plugs are usually rated about 3 A each. That is too little for one plug at 4.5 A out, or 7 A in.
- It must stay on without a Raspberry Pi.
- The safety points in section 3 about loose cells and charging alone still count.

## Sources

- [Joy-it trigger](https://joy-it.net/en/products/COM-ZY12PDN-ST/)
- [Lumenier converter](https://www.getfpv.com/lumenier-ubec-5v-5-5v-6v-5a-2-6s-input.html)
- [INIU P50, size and weight](https://www.androidauthority.com/iniu-p50-power-bank-3574379/)
- [Hobbywing 8 A regulator, price](https://superstitionhobbies.com/products/hobbyiwng-ubec-8a) and [its manual](https://www.manualsdir.com/manuals/737955/hobbywing-ubec-8a-2-3s.html)
- Charger: [Sailboat RC](https://www.sailboatrc.com/product/portable-lipo-balance-charger-usb-c-fast-charging/), [Minicars](https://www.minicars.se/en/cm210-balance-charger-2s-lipo-usb-c), [RadioLink's manual](https://m.media-amazon.com/images/I/81eR0tnQtcL.pdf). Sailboat RC doesn't name the model, but size, weight and figures match the CM210
- Packs: [3000 mAh, 4 A](https://powerpackhub.com/products/18650-7-4v-3000mah-protected-battery-2s1p), [2500 mAh, 8 A, datasheet](https://robu-prod-media.s3.ap-south-1.amazonaws.com/uploads/2021/02/797324-2500-2s.pdf). The 95 g pack is from Elite Hobbies NZ, listed as out of stock
- [Pololu 5.5 A regulator](https://www.pololu.com/product/4091)
- [Geekworm X1209](https://geekworm.com/products/x1209) and [its two-cell holder](https://geekworm.com/products/2-way-parallel-18650-battery-pack)

## 5. The 3 A bank with a buffer capacitor (idea, calculated only)

The sprint (L3) needs 2.6 A on average, but peaks at 3.6 A in a usual simulated robot and 4.35 A in the worst. A 5.5 V 5 F supercapacitor (130 mohm, about 27 x 21 x 11 mm) at the servo board's terminal would lower the bank's own peak to 3.1 A usual and 3.8 A worst. 19 of 24 robots then stay under 3.3 A, against 3 of 24 without it.

- If real servos draw 1.3 times the estimate, it isn't enough: 3.8 A usual, 4.7 A worst.
- An empty supercapacitor looks like a short circuit to the bank when it is plugged in. The bank may refuse to start. Not solved.
- Its place in the robot wasn't checked. It doesn't help the fast sprint, which averages 3.2 A.
- To repeat: `motor-comparison/speed-study/buffer.py`, results in `buffer.txt`.
