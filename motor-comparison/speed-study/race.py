"""2 m from standing on robots no search has seen (200 to 223).  python race.py [part of a name ...]"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import fast
import huntsprint as h
import sprint

KS = range(200, 224)


def saved(f):
    b = json.loads((fast.HERE / f"sprint-{f}.json").read_text()); o, i = {}, 19
    for k in b["keys"]: n = len(h.EXTRA[k][0]); o[k] = tuple(b["p"][i:i + n]); i += n
    return b["p"][:19], b["power"], o


def job(a):
    p, k, power, o = a; o = dict(o)
    learn = o.pop("learn", False)
    if learn:                                                   # 'other': the slide was measured on another floor, with 10 g of balance shift
        r = sprint.run(np.array(p), k, power, far=2000, **(o | (dict(grip=.45 if k % 2 else 1.1, dx=3) if learn == "other" else {}))); o["crab"] = float(np.clip(-np.degrees(np.arctan2(r["off"], 2000)), -20, 20))
    return sprint.run(np.array(p), k, power, far=2000, **o)


def show(nm, R):
    g = lambda f: np.array([r[f] for r in R], float); t = g("time"); e = np.abs(g("off")) / 10
    d = dict(time=np.median(t), worst=t.max(), late=int((t > 60).sum()), v=np.median(g("v")), falls=int((g("up") < .7).sum()), off=np.median(e), off_max=e.max(), mean=g("mean").mean(), peak=np.median(g("peak")), peak_max=g("peak").max(), p100=g("peak100").max(), over3=g("over3").mean() * 100, over36=g("over36").mean() * 100, hips=g("hips").mean(), lifts=g("lifts").mean(), hot=g("hot").max(), lift=np.median(g("lift")), lift_min=g("lift").min(), low=g("low_v").min(), rub=int((g("rub") > 0).sum()))
    print(f"{nm:34} 2 m in {d['time']:.1f} s (worst {d['worst']:.0f}, not there {d['late']}) steady {d['v']:.0f} mm/s falls {d['falls']} | off line {d['off']:.0f}/{d['off_max']:.0f} cm | A mean {d['mean']:.2f} peak {d['peak']:.1f}/{d['peak_max']:.1f} 0.1 s {d['p100']:.1f} over3 {d['over3']:.0f}% over3.6 {d['over36']:.0f}% | rms hips {d['hips'] * 100:.0f}% lifts {d['lifts'] * 100:.0f}% worst {d['hot'] * 100:.0f}% | lift {d['lift']:.1f}/{d['lift_min']:.1f} mm | {d['low']:.1f} V | touches {d['rub']}", flush=True)
    return {k: float(v) for k, v in d.items()}


def go(cases):
    f = fast.HERE / "race.json"; R = json.loads(f.read_text()) if f.exists() else {}
    with ProcessPoolExecutor(6) as pool:
        for nm, (p, power, o) in cases.items(): R[nm] = show(nm, list(pool.map(job, [(p, k, power, o) for k in KS])))
    f.write_text(json.dumps(R, indent=1))


if __name__ == "__main__":
    today = fast.bot.G12["walk"] + [1, 0, 0]; slow = list(h.DASH); slow[0] = 4.2; C = {}
    for nm, p in (("today's walk", today), ("outside 5.4 Hz", h.DASH), ("outside 4.2 Hz", slow), ("ours, plain 3A", saved("plain")[0])):
        for lag in (30, 40): C[f"{nm}, lag {lag}, 3A bank"] = (p, "3A", dict(lag=lag))
        C[f"{nm}, lag 40, 5A"] = (p, "5A", dict(lag=40))
    go({k: v for k, v in C.items() if not sys.argv[1:] or any(a in k for a in sys.argv[1:])})
