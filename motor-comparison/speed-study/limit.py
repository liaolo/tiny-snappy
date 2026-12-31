"""The simple upper limit, no simulation: a foot on the floor can't push the body faster than the hip swings it.
speed = hip speed under load x distance from hip to toe x (share of the swing used well); and the leg must come back in the air."""
import math

import fast
from fast import bot

R = {n: None for n in (12, 16)}
if __name__ == "__main__":
    import numpy as np
    b = bot.Bot(12, m=bot.model(12)[0], d=__import__("mujoco").MjData(bot.model(12)[0]), stall=.17, trim=np.zeros(16)); b.place(bot.STAND)
    for lift, nm in ((28, "standing"), (45, "legs lower and wider"), (60, "very low")):
        q = bot.STAND.copy(); q[4:8] = lift; b.place(q); r = [np.hypot(*(b.d.geom_xpos[b.toe[l]] - b.d.xpos[b.m.body(f"{bot.LEGS[l]}_hip").id])[:2]) * 1000 for l in range(4)]
        for volts, share in ((4.8, .25), (4.8, .5), (5.8, .25)):
            stall, w = fast.curve("MG90S", volts); real = w * (1 - share); swing = math.radians(36); v = real * np.mean(r) * .95
            print(f"{nm:22} hip to toe {np.mean(r):.0f} mm, {volts} V at the motor, load {share * 100:.0f}% -> foot speed {v:.0f} mm/s; {real / 2 / swing:.1f} steps a second for {math.degrees(swing):.0f} deg swings")
