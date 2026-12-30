"""Every move of the 22-motor robot at several floor grips and weights, 24 varied robots each (weight x0.85-1.2 around the figure,
servo strength, assembly errors; the grip is fixed).   ../.venv/bin/python grip_floor.py"""
import multiprocessing as mp
import os

import numpy as np

import sim
from versions import CANDIDATES

NOMINAL = 675
GRIPS, GRAMS = (.3, .4, .6, .9), (633, 675, 710, 745)


def go(a):
    g, grams, k, q, dur = a
    r0 = sim.robot
    sim.robot = lambda n: (r0(n)[0] * grams / NOMINAL, r0(n)[1], g, r0(n)[3])
    try:
        return sim.one(({}, k, q, dur))
    finally:
        sim.robot = r0


if __name__ == "__main__":
    S = {m: sim.sequence(CANDIDATES["22"], m) for m in sim.MOVES}
    print("grip grams falls | walk back side-left side-right mm/s | turn left right rad/s | walk servos: mean A, peak A | worst robot, any move A | hardest-worked servo, mean share")
    with mp.get_context("spawn").Pool(16) as p:
        for grams in GRAMS:
            for g in GRIPS:
                R = p.map(go, [(g, grams, k, *S[m]) for m in sim.MOVES for k in range(24)], chunksize=3)
                by = {m: R[i * 24:i * 24 + 24] for i, m in enumerate(sim.MOVES)}
                f = lambda m, k, h=np.median: h([r[k] for r in by[m]])
                fell = {m: sum(not r["up"] for r in v) for m, v in by.items() if any(not r["up"] for r in v)}
                hard = max(((max(r["hardest"] for r in v), m) for m, v in by.items()))
                print(f"{g:4} {grams} {sum(fell.values()):3}/360 {fell or ''} | {f('forward','forward'):.0f} (slowest {f('forward','forward',min):.0f}) {f('backward','forward'):.0f} {f('side_left','left'):.0f} {f('side_right','left'):.0f} | {f('left','turn'):.2f} {f('right','turn'):.2f} | "
                      f"{f('forward','amps'):.1f} {f('forward','amps_peak'):.1f} | {max((max(r['amps_peak'] for r in v), m) for m, v in by.items())[0]:.1f} {max((max(r['amps_peak'] for r in v), m) for m, v in by.items())[1]} | {hard[0]:.2f} {hard[1]}", flush=True)
