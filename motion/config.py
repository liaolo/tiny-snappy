"""The one place for Tiny Snappy's size and servo. Everything in motion/ and the generated firmware tables read this."""
import math
import os

SCALE = float(os.environ.get("TINY_SCALE", 0.70))   # tiny robot / Snappy v1, for every joint-to-joint length

# Joint order: Snappy's own (its policies' "joints" list). Left limb joints are 0-10, right 11-21.
JOINTS = [f"{s}{l}_J{i}_joint" for s in "LR" for l, n in (("M", 3), ("R", 3), ("F", 5)) for i in range(n)]

# A 9 g class servo (MG90S / SG90) on 5 V. Estimates, not measurements.
SERVO_TRAVEL = math.pi            # rad, mechanical
SERVO_NOLOAD = math.radians(60) / 0.10   # rad/s, the usual 0.1 s / 60 deg listing
SERVO_SPEED = 0.6 * SERVO_NOLOAD  # rad/s a clip may ask for: what is left under load (estimate)
SERVO_STALL_NM = 1.8 * 0.0980665  # N m: 1.8 kg cm at 4.8 V (listing)

TIME_SCALE = math.sqrt(SCALE)     # dynamic similarity: a body SCALE as long moves in sqrt(SCALE) the time
KEY_HZ = 50                       # keyframes a second in the firmware's tables

MASS_KG = float(os.environ.get("TINY_MASS", 0.674))   # tiny robot, all up (its CAD, as printed)

# What the tiny CAD's joints allow, degrees, left side (the right is its mirror); None = as far as Snappy's
TINY_LIMITS = {"M_J2": (-154, 100), "R_J2": (-154, 100), "M_J0": (-35, 24), "R_J0": (-7, 76), "M_J1": (-15, 85), "R_J1": (-15, 85), "F_J0": (-95, -10), "F_J1": (-200, -20), "F_J2": (-88, 78), "F_J3": (-110, 90), "F_J4": (-90, 0)}

# Hip yaw added so that the tiny limbs, 36 mm wide where Snappy's scale to 30, clear each other: (middle legs back, rear
# legs back, arms back), degrees. Found with motion/check_clash.py, then on the CAD's real meshes.
SPREAD = {"forward": (0, 10, -11, 4), "backward": (0, 0, 4), "left": (8, 0, -4), "right": (8, 8, -8), "jump": (8, 0, -4),
          "up_forward": (6, 0, -23), "CLAWS_UP": (6, 0, -23)}   # a fourth number: arms rolled up. CLAWS_UP: the pose and every other movement in it

# With the claws up the middle hips carry nearly everything. Snappy's stance is too wide for these servos, so every movement
# with the claws up bends the middle knees this much more (degrees, left side): the feet come in under the body.
UP_STANCE = {"M_J2": -28}
# Movements reshaped for that stance: (hip turn x, leg lift x, pace x), each against the recording, and made the same left and right
RESHAPE = {"up_forward": (1.0, 1.0, 0.8)}

# Horn angles fixed by hand (degrees, left side) instead of the middle of what the movements use
HORN_AT = {"F_J1": -110, "F_J2": -25}
