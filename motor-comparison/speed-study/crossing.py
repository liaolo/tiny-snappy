"""Do any parts cross? Exact shapes along the real motion of simulated robots 0, 201, 205 and 220 with the walks in the firmware copy. Use with DESIGN, GRAMS, BALANCE."""
import sys
import numpy as np
import flow
import collide
from fast import bot
for w, st in ((("forward", 2), ("backward", 2), ("left", 2), ("right", 2), ("forward", 3)) if len(sys.argv) < 2 else ((sys.argv[1], 2),)):
    bad = {}; lim = []
    for k in (0, 201, 205, 220):
        rec = []; flow.steady("own", k, w, st, None, secs=2, record=rec); r = flow.Own(k, rec[0][1]); q = [np.r_[np.degrees(x[0][r.b.q]) * bot.SIGN[:12], 0, 0, 0, 0] for x in rec[::3]]; lim += q
        for a, b in collide.crossing(12, q).items(): bad[a] = max(bad.get(a, 0), b)
    A = np.array(lim); print(("", "", "Gentle walk", "Sprint")[st], w, "crossing:", bad or "none", "| real hips: middle up to %.1f back, rear down to %.1f" % (A[:, :2].max(), A[:, 2:4].min()), flush=True)
