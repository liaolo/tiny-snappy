# Servo saver in the lift joint: no, not inside the present leg

Calculated from the model. No part was made, because it doesn't honestly fit.

**The wish:** stiff up to about 1 kg cm, then 10 to 15 degrees of travel, with a spring back to the middle and no slop.

**The room:** the servo's horn sits in the hip's outer arm. That arm is 3.6 mm thick with a round end of 8.5 mm radius. After the horn's hub, 658 mm3 is left, and this material also carries the leg. On the servo's other side the gap to the leg is 0.2 mm.

| Spring | What it needs | Verdict |
|---|---|---|
| Printed ABS or ASA | Even with 60% of that material as spring: 34 to 42 MPa at full travel, and 18 to 23 MPa all the time from the preload | **No.** ABS gives way at roughly 40 MPa, and a constant load like that makes it creep, so the joint gets loose |
| Steel wire | 28 to 83 mm3 of spring wire, plus a hub, two stops and a cover | **No.** The volume is small, but it needs a custom-bent spring, and the pocket would hollow out the arm that holds the leg |

It would fit if the hip's arm got about 4 to 5 mm thicker (my estimate). That is visible, and it moves the leg.

**Normal walking would not trip it:** the toe stands only 3 to 24 mm sideways from the joint. That gives at most about 0.8 kg cm with the robot on two feet, just below the 1 kg cm limit.

## Compared with the soft toe

| | Soft TPU toe | Servo saver |
|---|---|---|
| New parts | 4 caps, about 3 g together | 4 springs, 4 hubs, 4 covers, new hips |
| Look | Same | Thicker hip |
| Work | One small print, push on | New design, new strength tests, custom springs |
| Helps with | Hard steps, straight down | Hard steps, side knocks and a blocked leg |

**Do the soft toe first.** It does not protect the gears when a leg is blocked or pushed sideways. For that, the program can stop pushing when a leg doesn't arrive, but it can't soften a sudden knock.
