"""18 motors: every toe with its own grip (0.4 to 0.9), ledges, ramps and rugs, how high the feet lift, energy a metre by pace.
   ../.venv/bin/python extra18.py"""
import multiprocessing as mp
import os

import numpy as np

import check18
import climb
import sim

build0 = sim.build


def uneven(a):
    def build(*x, **k):
        m = build0(*x, **k)
        rng, own = np.random.default_rng(1000 + a[0]), {}
        for g in range(m.ngeom):                       # a contact takes the larger grip of the two: the floor gets next to none
            b = m.geom_bodyid[g]
            m.geom_friction[g, 0] = 0.01 if b == 0 else own.setdefault(b, rng.uniform(.4, .9))
        return m
    sim.build = build
    try:
        return check18.go(a)
    finally:
        sim.build = build0


def over(job):
    climb.CANDIDATES, climb.locked = {"18x": None}, lambda v: check18.LOCK
    return climb.go(job)


if __name__ == "__main__":
    moves = ["forward", "backward", "left", "right", "side_left", "side_right", "dance", "wave", "mix"]
    S = {m: check18.sequence(m) for m in moves}
    with mp.get_context("spawn").Pool(16) as p:
        R = p.map(uneven, [(k, *S[m], .6, 620) for m in moves for k in range(24)], chunksize=3)
        for i, m in enumerate(moves):
            v = R[i * 24:i * 24 + 24]
            k = check18.KEY.get(m)
            print(f"uneven grip, {m:11} falls {sum(not r['up'] for r in v)}/24", f"median {np.median([r[k] for r in v]):.2f}, weakest {min(abs(r[k]) for r in v):.2f}, turns up to {max(abs(r['turn']) for r in v):.2f} rad/s" if k else "", flush=True)
        q, *_ = sim.play(["stand", "forward:22"])
        q = check18.full(q)
        climb.CANDIDATES, climb.locked = {"18x": None}, lambda v: check18.LOCK
        climb.lift("18x", q[:500])
        for kind, sizes in dict(flat=[0], ledge=[2, 4, 6, 8, 10, 15], up=[3, 5, 10, 15], down=[5, 10, 15], rug=[5, 10]).items():
            for s in sizes:
                r = p.map(over, [("18x", kind, s, k, q) for k in range(24)])
                print(f"{kind} {s}: {sum(x[0] for x in r)} of 24, fell {sum(x[3] < .6 for x in r)}", flush=True)
        for pace in (.5, .6, .7, .85, 1.0):
            os.environ["SPEED"] = str(pace)
            w = check18.sequence("forward")
            r = p.map(check18.go, [(k, *w, .6, 620) for k in range(24)])
            v, a = np.mean([x["forward"] for x in r]), np.mean([x["amps"] for x in r]) - .5
            print(f"pace {pace}: {v:.0f} mm/s, servos {a:.2f} A mean, {np.median([x['amps_peak'] for x in r]) - .5:.1f} peak, {max(x['amps_peak'] for x in r) - .5:.1f} worst, {5 * a / v * 1000:.0f} J a metre, falls {sum(not x['up'] for x in r)}", flush=True)
