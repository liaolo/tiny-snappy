"""Judges the found walks on 24 varied robots that the search never saw, and tries small changes one at a time.  python study.py -> study.json"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import fast
import hunt
from fast import bot

KS = range(1, 25)


def soft(m):
    for l in bot.LEGS: m.geom_solref[m.geom(f"leg_{l}.toe").id] = [.02, .8]


def job(a):
    n, p, w, k, power, o = a; o = dict(o); hunt.stops(o.pop("wide", False)); fast.LAG_MS, fast.PLAY = o.pop("lag", 30), o.pop("play", 1.0); fast.ROTOR = o.pop("rotor", 2.5e-4)
    if o.pop("soft", False): o["edit"] = soft
    return fast.run(n, np.array(p), w, k, power, secs=7, **o)


def line(name, r):
    g = lambda f: np.array([q[f] for q in r], float)
    d = dict(v=np.median(g("v")), worst_v=g("v").min(), falls=int((g("up") < .7).sum()), drift=np.median(g("drift")), worst_drift=g("drift").max(), side=np.median(g("side")), mean=g("mean").mean(), peak=np.median(g("peak")), worst_peak=g("peak").max(), over=g("over").mean(), load=np.median(g("load")), hot=g("hot").max(), low_v=g("low_v").min(), rub=int((g("rub") > 0).sum()))
    print(f"{name:44} {d['v']:4.0f} mm/s (worst {d['worst_v']:.0f}) falls {d['falls']} drift {d['drift']:.0f}/{d['worst_drift']:.0f} deg  A mean {d['mean']:.2f} peak {d['peak']:.1f}/{d['worst_peak']:.1f} over limit {d['over'] * 100:.0f}%  load {d['load'] * 100:.0f}% heat-load {d['hot'] * 100:.0f}%  lowest {d['low_v']:.1f} V  body touches {d['rub']}", flush=True)
    return {k: float(v) for k, v in d.items()}


if __name__ == "__main__":
    old = lambda n: bot.G12["walk"] + ([0, 0, 0, 1, 0] if n == 16 else []); T = {"12 today's walk, 3A": (12, old(12), 1, "3A", {})}
    for f in sorted(fast.HERE.glob("best-*.json")):
        b = json.loads(f.read_text()); T[f"{b['motors']} best for {b['power']}{' wide hips' if b['wide'] else ''}"] = (b["motors"], b["p"], 1, b["power"], dict(wide=b["wide"]))
    b = json.loads((fast.HERE / "best-12-3A.json").read_text())["p"]
    for nm, o in {"no lag, no play": dict(lag=0, play=0), "double lag (60 ms)": dict(lag=60), "double play (2 deg)": dict(play=2), "heavier motor insides (5e-4)": dict(rotor=5e-4), "floor grip 0.4": dict(grip=.4), "floor grip 0.6": dict(grip=.6), "floor grip 1.0": dict(grip=1.), "floor grip 1.3": dict(grip=1.3), "softer toes": dict(soft=True), "balance 8 mm forward": dict(dx=8), "balance 8 mm back": dict(dx=-8)}.items(): T["12 best for 3A, " + nm] = (12, b, 1, "3A", o)
    T["12 sprint, 5A, ignoring heat"] = (12, [4.5, -13.28, 18.41, 22.0, 57.62, 25.7, .44, 400, 400, -160.08, .03, .7, .5, 4.67, .79, .5], 1, "5A", {}); T["12 sprint, 5A, heavier motor insides"] = (*T["12 sprint, 5A, ignoring heat"][:4], dict(rotor=5e-4))
    for nm, i, v in (("hips 4 deg further back", 1, -4), ("hips 4 deg further forward", 1, 4), ("legs 8 deg wider", 4, 8), ("legs 8 deg narrower", 4, -8)):
        q = list(b); q[i] += v; T["12 best for 3A, " + nm] = (12, q, 1, "3A", {})
    if len(sys.argv) > 1: T = {k: v for k, v in T.items() if any(s in k for s in sys.argv[1:])}
    R = {}
    with ProcessPoolExecutor(5) as pool:
        for nm, (n, p, w, power, o) in T.items(): R[nm] = line(nm, list(pool.map(job, [(n, p, w, k, power, o) for k in KS])))
    f = fast.HERE / "study.json"; f.write_text(json.dumps((json.loads(f.read_text()) if f.exists() else {}) | R, indent=1))
