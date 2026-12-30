"""As grip_floor.py, but every toe and claw tip has its own grip, drawn from 0.4 to 0.9 for each robot.   ../.venv/bin/python grip_uneven.py"""
import multiprocessing as mp

import numpy as np

import grip_floor
import sim
from versions import CANDIDATES

build0 = sim.build


def uneven(seed):
    def build(*a, **k):
        m = build0(*a, **k)
        rng = np.random.default_rng(1000 + seed)
        one = {}
        for g in range(m.ngeom):                       # a contact takes the larger grip of the two: the floor gets next to none
            b = m.geom_bodyid[g]
            m.geom_friction[g, 0] = 0.01 if b == 0 else one.setdefault(b, rng.uniform(.4, .9))
        return m
    return build


def go(a):
    sim.build = uneven(a[2])
    return grip_floor.go(a)


if __name__ == "__main__":
    S = {m: sim.sequence(CANDIDATES["22"], m) for m in sim.MOVES}
    with mp.get_context("spawn").Pool(16) as p:
        for grams in (633, 710, 745):
            R = p.map(go, [(.6, grams, k, *S[m]) for m in sim.MOVES for k in range(24)], chunksize=3)
            by = {m: R[i * 24:i * 24 + 24] for i, m in enumerate(sim.MOVES)}
            fell = {m: sum(not r["up"] for r in v) for m, v in by.items() if any(not r["up"] for r in v)}
            f = lambda m, k: [r[k] for r in by[m]]
            print(f"uneven {grams} g: falls {sum(fell.values())}/360 {fell or ''}; walk {np.median(f('forward','forward')):.0f} mm/s (slowest {min(f('forward','forward')):.0f}), "
                  f"drift: turns up to {max(map(abs, f('forward','turn'))):.3f} rad/s, turn left {np.median(f('left','turn')):.2f} right {np.median(f('right','turn')):.2f} rad/s", flush=True)
