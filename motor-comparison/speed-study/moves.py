"""Every movement of the firmware from sitting, step by step through the compiled code, both simulations.  python moves.py [style] [speed] [name ...]
For each: the highest current while getting ready, while doing it, and while ending it."""
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import flow

KS = range(200, 224)


def whole(a):
    """sit -> do it (walks and dances 6 s) -> stop -> stand -> sit. Peaks of each part."""
    sim, k, name, style, speed, o = a; b = flow.Brain(style, speed); q = b.tick(0.0); r = flow.SIMS[sim](k, q, **o); last, rate, up, rub = r.pose()[2], 0.0, 1.0, set(); out = {}; where = {}
    for _ in range(15): r.tick(q)

    def go(part, done, most=1500):
        nonlocal last, rate, up
        A = []; 
        for i in range(most):
            q0 = b.out(); q = b.tick(rate); A.append(r.tick(q)); h, u = r.pose()[2:4]; rate = ((h - last + 180) % 360 - 180) / .02; last = h; up = min(up, u)
            if i % 3 == 0: rub.update(r.rubs())
            if u < .5 or done(i): break
        i = int(np.argmax(A)); out[part] = max(out.get(part, 0), float(A[i])); where[part] = i * .02
    kinds = {"sit and stand": lambda: (b.L.go(b.a, 1), go("up", lambda i: b.still()), b.L.go(b.a, 0), go("down", lambda i: b.still()))}
    if name in kinds: kinds[name]()
    else:
        loop = name in ("forward", "backward", "left", "right", "dance"); b.L.play(b.a, name.encode())
        if name in flow.WALK:
            go("up", lambda i: b.L.posture(b.a) == 2); go("into crouch", lambda i: b.playing() == name); b.L.told(b.a, 0, 0, last, 0); b.L.hold(b.a, 1 if flow.WALK[name] < 2 else 0, last)
        else: go("up", lambda i: b.playing() == name)
        go("doing", (lambda i: i > 300) if loop else (lambda i: b.still())); b.L.stop(b.a); go("end", lambda i: b.still()); b.L.go(b.a, 1); go("stand", lambda i: b.still()); b.L.go(b.a, 0); go("down", lambda i: b.still())
    return out, up, rub, where


if __name__ == "__main__":
    style = int(sys.argv[1]) if len(sys.argv) > 1 else 0; speed = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0; names = sys.argv[3:] or ["sit and stand"] + flow.W.NAMES
    with ProcessPoolExecutor(2) as pool:
        for n in names:
            for sim in flow.SIMS:
                R = list(pool.map(whole, [(sim, k, n, style, speed, {}) for k in KS])); parts = list(R[0][0])
                print(f"{n:13} {sim:7} falls {sum(r[1] < .7 for r in R)} | " + " | ".join(f"{p} {np.median([r[0].get(p, 0) for r in R]):.2f}/{max(r[0].get(p, 0) for r in R):.2f}" for p in parts) + f" | touched: {sorted(set().union(*[r[2] for r in R]))}", flush=True)
