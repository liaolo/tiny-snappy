"""Can a capacitor at the servo board keep the sprint's peaks away from a 3 A bank? Current curves from the project's own simulation (the stricter one).  python buffer.py"""
import multiprocessing as mp
import sys

import numpy as np

import projectsim as P


def trace(a):
    f, k = a; keep = {}; old = P.W.Robot

    class R(old):
        def __init__(s, *q): super().__init__(*q); keep["r"] = s
    P.W.Robot = R; P.one((f, k, 2)); P.W.Robot = old; return np.array(keep["r"].amps)


def bank(A, C, esr, r=.10, hungry=1.0):
    """Bank current when the load A (20 ms steps) is shared with a capacitor. r: bank, plug and cable, ohm. The bank is taken as a steady 5.1 V behind r; whether a real one
    allows peaks over 3 A isn't known. Exact step of the RC, so small capacitors are stable too. Servos really draw less when the voltage drops: not counted."""
    A = .75 + (np.repeat(A, 10) - .75) * hungry; v = 5.1 - r * A[:500].mean(); k = 1 - np.exp(-.002 / (C * (r + esr))); I = []
    for a in A: i = (5.1 - v + a * esr) / (r + esr); I.append(i); v += (5.1 - r * a - v) * k
    I = np.array(I); return I[500:]


if __name__ == "__main__":
    if not (P.race.fast.HERE / "buffer-traces.npz").exists():
        with mp.Pool(6) as pool: np.savez("buffer-traces.npz", **{f"{f}_{i}": a for f in ("L3", "L36") for i, a in enumerate(pool.map(trace, [(f, k) for k in range(200, 224)]))})
    Z = np.load("buffer-traces.npz")
    for f in ("L3", "L36"):
        t = [Z[f"{f}_{i}"][100:] for i in range(24)]; m = [a[50:].mean() for a in t]; print(f"{f}: average usual {np.median(m):.2f}, worst robot {max(m):.2f} A, robots averaging over 3 A: {sum(x > 3 for x in m)}/24")
        for hungry in (1.0, 1.3):
            for nm, C, esr in (("1 mF only", .001, .03), ("1.5 F, 320 mohm", 1.5, .32), ("5 F, 130 mohm", 5, .13), ("two 5 F, 65 mohm", 10, .065)):
                R = [bank(a, C, esr, .15, hungry) for a in t]; pk = [i.max() for i in R]
                print(f"  draws x{hungry} {nm:17}: bank peak usual {np.median(pk):.2f}, worst {max(pk):.2f} A; over 3 A for {np.mean([(i > 3).mean() for i in R]) * 100:.0f}% of the time, robots never over 3.3 A: {sum(p <= 3.3 for p in pk)}/24", flush=True)
