"""Do any parts cross on the way? Real meshes along the real motion of the simulated robot, every 0.04 s, robots 0, 201 and 205."""
import sys

import numpy as np

import fast
import race
import sprint
from fast import bot
import collide

if __name__ == "__main__":
    for f in sys.argv[1:]:
        p, pw, o = race.saved(f); bad = {}; m = bot.model(12)[0]; q0 = bot.Bot(12, m=m, d=__import__("mujoco").MjData(m), stall=.1, trim=np.zeros(16)).q
        for k in (0, 201, 205):
            rec = []; sprint.run(np.array(p), k, pw, secs=3, record=rec, lag=40, **o); q = [np.r_[np.degrees(r[q0]) * bot.SIGN[:12], 0, 0, 0, 0] for r in rec[::2]]
            for a, b in collide.crossing(12, q).items(): bad[a] = max(bad.get(a, 0), b)
        A = np.array(q); print(f, "parts that touch:", bad, "| middle hips %.0f..%.0f, rear %.0f..%.0f, lifts up to %.0f" % (A[:, :2].min(), A[:, :2].max(), A[:, 2:4].min(), A[:, 2:4].max(), A[:, 4:8].max()))
