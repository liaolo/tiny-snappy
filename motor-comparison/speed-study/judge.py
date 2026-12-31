"""Final word on a walk: 24 robots no search has used (200 to 223), both simulations, the compiled firmware copy, the whole way from sitting: stand up,
crouch, walk 2 m (or turn 8 s), stop.  python judge.py NAME-or-style ... [speed=1] [hungry=1] [gentle=1] [walk=forward]"""
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor

A = dict(a.split("=") for a in sys.argv[1:] if "=" in a); os.environ["GENTLE"] = A.get("gentle", "1")
import numpy as np

import flow

KS = range(200, 224)


def job(a): sim, k, walk, style, gait, speed, o = a; return flow.steady(sim, k, walk, style, gait, speed=speed, secs=8.0, **o)


def one(pool, n, walk="forward", speed=1.0, show=True, far=2000, arms=None, say=lambda t: print(t, flush=True), **o):
    f = flow.fast.HERE / f"peak-{n}.json"; gait, style = (json.loads(f.read_text())["gait"], flow.QUICK) if f.exists() else (None, dict(usual=0, high=1, quick=2, sprint=3)[n])
    if gait is None: gait = flow.table(style, "left" if walk == "turn" else walk)
    gait = list(map(float, gait)); gait[9] = arms if arms is not None else gait[9]; tag = "" if arms is None else " claws down"; out = {}
    for sim in flow.SIMS:
        ways = ("left", "right") if walk == "turn" else (walk,); o2 = o | dict(sit=True) | (dict(far=far) if walk != "turn" else {}); R = list(pool.map(job, [(sim, k, w, style, gait, speed, o2) for w in ways for k in KS])); g = lambda m: np.array([r[m] for r in R], float)
        d = dict(fell=int((g("up") < .7).sum()), late=int((~np.array([r["done"] for r in R])).sum() + (g("time") > 89).sum()), v=np.median(g("v")), vmin=g("v").min(), turn=np.median(g("turn")), turn_min=g("turn").min(), secs=np.median(g("time")), secs_max=g("time").max(), peak=np.median(g("peak")), peak_max=g("peak").max(), over=int((g("peak") > 3).sum()), over3=g("over3").mean() * 100, mean=g("mean").mean(), mean_max=g("mean").max(), lift=np.median(g("lift")), lift_min=g("lift").min(), off=np.median(g("off")) / 10, off_max=g("off").max() / 10, load=max(g("hips").max(), g("lifts").max()) * 100, rub=sum(bool(r["rub"]) for r in R), pace=g("pace").mean()); out[sim] = {a: float(b) for a, b in d.items()}
        if show: say(f"{n} {walk}{tag} x{speed} {o or ''} {sim:7} | fell {d['fell']} not there {d['late']} | " + (f"{d['turn']:.1f} deg/s (slowest {d['turn_min']:.1f})" if walk == "turn" else f"{d['v']:.0f} mm/s (slowest {d['vmin']:.0f}), 2 m {d['secs']:.0f} s (worst {d['secs_max']:.0f})") + f" | peak {d['peak']:.2f}/{d['peak_max']:.2f} A, robots over 3 A: {d['over']}/{len(R)}, {d['over3']:.1f}% of time | mean {d['mean']:.2f}/{d['mean_max']:.2f} | lift {d['lift']:.1f}/{d['lift_min']:.1f} mm | aside {d['off']:.0f}/{d['off_max']:.0f} cm | worst motor {d['load']:.0f}% | body touches {d['rub']}")
    return out


if __name__ == "__main__":
    names = [a for a in sys.argv[1:] if "=" not in a]
    with ProcessPoolExecutor(int(A.get("workers", 3))) as pool:
        for n in names: one(pool, n, A.get("walk", "forward"), float(A.get("speed", 1)), **({"hungry": float(A["hungry"])} if "hungry" in A else {}))
