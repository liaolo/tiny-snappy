# Can Tiny Snappy find its dock without the QR-style marker?

**Yes for the way there. No for the last check.** Nothing has to be added to the robot. It knows roughly where it is from counted steps and the gyroscope on its screen
board, finds the dock by the dock's own red shape, and lines up on that shape. Keep the small marker that dock C already has: the robot never has to search for it,
but it proves that the red thing is the dock, seen from its front.

Nothing here was tried on a real robot. **[S]** = simulated by me, **[P]** = published by others, **[E]** = my estimate.

## Recommendation

1. **Leaving the dock:** its place is then known exactly. From there it counts steps and uses the gyroscope.
2. **Going home:** it walks back by that count, looks for the red sign and corrects itself.
3. **The last 40 cm:** three stops to look, at 42, 20 and 6.5 cm, and one more on the pad. The red outline and the marker are used together.
4. **Before sitting down** it must have read the marker once. Then look at the power bank's lights. If they are off, it backs out and tries again, twice at most.
5. The phone scan is a nice extra for knowing walls and furniture. It does not help docking. Do it later, if at all.

This is written and tested in simulation: `firmware/` and `brain/snappy/dock.py`.

**Result [S]:** 24 varied robots, each starting 0.5 to 1.5 m from dock C and facing any way:

| What it used near the dock | Sat down on the dock | Within 6.5 mm front-to-back and 10 mm sideways | Usual miss sideways |
|---|---|---|---|
| Red shape + marker, first day | 24 of 24 | 21 | 3 mm |
| Red shape + marker, after learning its own walk | 24 of 24 | 21 | 3 mm |
| Red shape only, first day | 24 of 24 | 20 | 3 mm |
| Red shape only, after learning | 23 of 24, **1 sat down behind the dock** | 21 | 3 mm |
| Red shape only, dim room | 23 of 24, 1 gave up | 21 | 3 mm |
| Marker only | 24 of 24 | 20 | 4 mm |
| Steps and gyroscope only for the last 40 cm | 22 of 24 "sat", **none in the right place** | 0 | 11 mm, and 37 mm too short |

- A trip took about 2 minutes, 6 at most. On top of that come rests of 1 minute after every 30 seconds of walking.
- About 6 in 7 stops were good enough at once. The others need the check of the bank's lights and another try.
- Not simulated: glare, shadows, blur, rugs, other red things in the room, and a printed dock that differs from the drawing.

## The hardware it already has

| Part | What it gives |
|---|---|
| Motion chip on the screen board | It is a **QMI8658** (gyroscope and accelerometer), by the [maker's page](https://docs.waveshare.com/ESP32-S3-LCD-3.16). Its zero can be off by up to 10 degrees a second and its scale by 3 percent, by its [data sheet](https://files.waveshare.com/upload/5/5f/QMI8658A_Datasheet_Rev_A.pdf). So the robot measures its zero whenever it stands still |
| Its connection | **The planned wiring is enough.** The chip sits on the same two wires (SDA, SCL) as the screen's I2C socket, which already goes to the servo board, and from there to the camera board. The addresses don't clash. The screen program leaves those wires alone. Not tried yet |
| Camera, lens about 64 mm above the floor | 640 x 480 normally, 1600 x 1200 when standing still. About 73 degrees wide as it is mounted |
| Computer | All the looking is done there, in well under a second for each picture |

**What the dock needs:** about 6 mm sideways is comfortable, 10 mm is less so. Front to back there are 6.5 mm.

## What each way can do, with nothing added

| Way | Error after 1 to 2 m | At the last stop | What breaks it | Computing |
|---|---|---|---|---|
| a) Steps + gyroscope | 30 to 60 mm usual, 90 to 130 in 9 of 10, once it knows its own walk [S] | 37 mm short, 11 mm sideways [S]: **not enough** | Being carried, rugs, slipping | Almost none |
| b) The dock's red shape | 13 mm along and 27 across at 1 m, 125 and 50 at 2 m, in a large picture [S] | 1 to 2 mm in one picture [S] | Another red thing, glare, something in front of it, seen from behind | Small |
| c) How the room looks, from its own pictures | 20 to 50 mm with many good details, 100 or more with few [S, model] | Not enough alone | Moved furniture, plain walls, dim light | Largest: a one-time map, then about a second a picture [E] |
| d) Light or sound on the dock | Direction only | Not enough alone | See the additions below | Small |
| e) Wi-Fi strength | 1 to 5 m [P: [1](https://arxiv.org/abs/2205.14935), [2](https://cseweb.ucsd.edu/~snoeren/papers/wifi-lcn11.pdf)] | Useless | People, doors, turning round | None |
| Marker, 60 mm | Read to 1 m, or 1.5 m in a large picture [S] | 1 to 3 mm in one picture [S] | Not facing it, glare, dirt | Small |
| **f) a + b, marker as proof** | **As a, then as b** | **3 mm usual, 10 to 12 in 9 of 10 [S]** | Several of these at once | Small |

Wi-Fi's newer distance measuring (FTM) also stays at 1 to 2 m [P: [1](https://arxiv.org/abs/2509.03901), [2](https://arxiv.org/abs/2401.16517)] and needs a router that offers it.

**Drift of steps + gyroscope [S]**, with a turn of 30 to 90 degrees every half metre, slippery to grippy floors. Usual / 9 in 10 / worst, in mm:

| Walked | No gyroscope | Gyroscope | Gyroscope, and it has learned its own walk |
|---|---|---|---|
| 0.5 m | 52 / 104 / 144 | 73 / 152 / 168 | 17 / 50 / 67 |
| 1 m | 164 / 422 / 594 | 127 / 269 / 312 | 29 / 88 / 125 |
| 2 m | 466 / 1360 / 2054 | 221 / 460 / 623 | 61 / 131 / 218 |
| 3 m | 989 / 2320 / 3652 | 238 / 629 / 816 | 92 / 209 / 317 |

Its heading is then usually 3 degrees off after 3 m, 15 at worst. It learns its walk by itself, from each look at the dock.

**Could the marker be smaller or hidden?** 60 mm printed black on red works as well as the white card up to 60 cm, but worse further off and in dim light [S]. A 30 mm marker reads
only to about 30 cm, or 60 cm in a large picture [S]. As it is only a proof near the dock, black on red is possible if you like the look. White is safer.

## Your idea: one phone scan as the map

**It works in principle, but it can't replace the last look at the dock.** The robot has no lidar, so it must find its camera picture inside the scan.

How vacuum robots do it: they **keep using the lidar all the time**. Each turn of the lidar is matched to the saved map, together with wheel counting and a gyroscope. For the last stretch
many use infrared light from the dock instead ([one maker's explanation](https://us.narwal.com/blogs/product/robot-vacuum-fails-to-find-dock), [patent](https://patents.google.com/patent/US10737395B2/en)).

| How the scan could be used | Error [S, model] | Verdict |
|---|---|---|
| Match picture details to a scan made of photos + depth | 11 mm with 150 good matches, 25 with 60, 36 with 20, 48 with 8. In 9 of 10: 18, 51, 72, 113. Heading 0.1 to 1.2 degrees, up to 5 | Best of the three |
| Match edges of floor and walls to the scan's shape | 72 to 191 mm, in 9 of 10 up to 604 | Poor: the camera is so low that one dot of the picture at 1.5 m means about 10 cm |
| Scan only for walls, furniture and the dock's place. Steps + gyroscope + looks at the dock say where it is | As in the drift table | **The sensible use** |

Published results with good cameras in small rooms: 1 to 5 cm and 0.7 to 1.5 degrees ([hloc](https://github.com/cvg/Hierarchical-Localization)). In large real buildings a single picture was within 10 cm and 1 degree
in only 46 of 100 cases ([LaMAR](https://arxiv.org/abs/2210.10770)). Phone lidar itself is good to 1 to 3 cm ([study](https://doaj.org/article/713bedcb1a8149668a92c4e4703c42d4)).
None of these had a camera 6 cm above the floor. So near the dock expect 2 to 5 cm [E], not 6 mm.

What makes it worse: a scan from standing height sees tabletops, the robot sees chair legs, so far fewer matches. Also blur, dim light, moved furniture and plain walls.
**Scan close to the floor.** A short tour by the robot itself would match best, as it has the same eye and height, but its map would have no true size without the dock or the step count.
Ordinary phone photos without lidar also work for matching. Lidar adds true size and plain walls.

### Which app: Stray Scanner

iPhone Pro models have [lidar](https://support.apple.com/en-us/148591).

| App | Price | Gives what we need? |
|---|---|---|
| **[Stray Scanner](https://apps.apple.com/us/app/stray-scanner/id1557051662)** | Free, open source | **Yes:** video, depth pictures, the phone's place for every picture, lens data ([format](https://github.com/strayrobots/scanner/blob/main/docs/format.md)). It lists "Data Not Collected". The listing names older phones, so check that it opens on yours |
| [Polycam](https://learn.poly.cam/hc/en-us/articles/38276871185044) | Free plan exports only GLTF | Raw data needs its Developer Mode, switched on before the scan. I could not confirm that this is free |
| [3D Scanner App](https://apps.apple.com/us/app/-/id1419913995) | Free, with purchases inside | Probably, through "All Data". Not fully confirmed |

On the Mac: hloc with [pycolmap](https://pypi.org/project/pycolmap/), both free. They need a few gigabytes [E] and a small conversion program that **is not written yet**. For you it is: scan, copy one folder, start one command.

### One scan to try

1. Install Stray Scanner. Put the dock in its final place and switch on all lights. Ask people to leave the room.
2. Put a few flat things with a pattern near plain walls, such as a magazine or a poster.
3. Start in front of the dock, about 1 m away. Press record.
4. Hold the phone upright **5 to 15 cm above the floor**, camera looking level. Walk slowly round the room, facing the middle, then once facing the walls.
5. Do a second slow round at knee height, so that both heights join up.
6. End where you began, looking at the dock. Then stop. Move slowly all the time: blur ruins it.
7. Copy it to the Mac by cable with Finder, or AirDrop.

I found no source for how long a scan takes, so I give no time. Do a new scan when large furniture has moved.

**Privacy:** nothing has to leave your home. Stray Scanner saves on the phone, and matching runs on the Mac. Don't use an app's cloud processing. Finding the dock also stays on your computer: those pictures never go to the AI.

## Cheap things that could be added

None is needed, and none is built into the design. All need **no soldering**. Best first:

| | Addition | Cost | Your effort | What it gives | What breaks it |
|---|---|---|---|---|---|
| 1 | **Matt paper round the dock**, no gloss, a lamp nearby, nothing else red at floor level | 0 | 5 minutes [E] | Fewer wrong looks | Sunlight |
| 2 | **2 to 4 printed markers on the walls**, 16 cm, near the floor | Paper | Print, stick, measure once | Its place anywhere: 19 mm at 1 m, 52 at 2 m, 115 at 3 m [S]. In 9 of 10: 45, 161, 324 | Covered or moved sheets. Looks less nice |
| 3 | **Low guide walls on the dock**, a printed funnel | Plastic you have | A new dock part | Could push the last 10 mm into line [E]. **Must be tested:** feet may climb or catch | Slipping feet |
| 4 | **Smart plug that measures power** | [$20](https://us.shelly.com/products/shelly-plug-us-gen4-list), US type | Plug in | **Knows whether it really charges**, so the retry works alone. The program has a place for it | Small draw when the bank is full |
| 5 | **Wider contact strips** on the belly | Under $5 [E] | Change the design | More room for error. Sideways it is already 13 mm | Little space on the belly |
| 6 | **Old phone or webcam** watching the room | 0 if you have one | Fix it up high, small program | About 2 to 5 cm everywhere [E] | Furniture in the way. A camera always on |
| 7 | **Matt floor mat or tape** with a line to the dock | $3 to 10 [E] | Stick down | A line to follow for the last metre. The camera sees the floor only from about 10 cm ahead | Dirt, looks, thick edges trip it |
| 8 | **Battery light that blinks** on the dock | $3 to 8 [E] | Switch on, batteries | Tells the dock from other red things, also in the dark. Direction only | Slow pictures. Always blinking in the room |
| 9 | **Small distance sensor** (VL53L0X) | [$15](https://www.adafruit.com/product/3317) + cable | A plug, a new hole in the shell | Distance to the sign, 3 to 12 percent. No sideways help | Dark or shiny things |
| 10 | **Beep from the dock** | $5 to 10 [E] | Batteries or a plug | One microphone hears loudness, not direction. It would have to turn and compare: 20 to 40 degrees off [E] | Echo, noise, annoying |
| 11 | **Magnets** | $3 [E] | New holes in dock and belly | A pull over the last 2 to 4 mm only [E] | Sticks when leaving, attracts screws |
| 12 | **Mouse-type floor sensor** | [$24](https://thepihut.com/products/pmw3901-optical-flow-sensor-breakout) or [96 ILS](https://piitel.co.il/shop/paa5100je-near-optical-flow-spi-breakout/) | Many wires, new hole | Better step counting | The first needs 80 mm of height, the second 15 to 35 mm. **No free wires for either** |
| 13 | **Infrared light on the dock** | $3 to 10 [E] | Batteries | As the blinking light, but invisible | **The camera may block it.** The seller doesn't say whether our lens has an infrared filter. Try a TV remote in front of the camera first |

If you want just one: **number 4**, because charging is the one thing the robot can't check itself. If it should know its place in the whole room, number 2 beats the phone scan for far less work.

## How to repeat it

In `firmware/sim`: `home.py` (whole trips), `drift.py`, `look.py table` (drawn pictures), `scan.py` (room scan model), `tags.py` (wall markers), `walk.py`.
