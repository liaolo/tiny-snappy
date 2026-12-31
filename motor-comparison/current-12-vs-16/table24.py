"""24 slightly different robots (weight, motor strength, floor grip, trims, balance; the same 24 for both), each move.  python table24.py -> numbers.json"""
import json
from concurrent.futures import ProcessPoolExecutor

import mujoco
import numpy as np

import body
import bot

KS = range(1, 25)


def still(n, k):
    b = bot.Bot(n, k); q = bot.STAND.copy(); q[8:10] = -165; b.place(q); A = []; T = np.zeros(b.N)
    for i in range(1500):
        mujoco.mj_step(b.m, b.d)
        if i > 750: a, t = b.amps(); A.append(a); T = np.maximum(T, t)
    return dict(mean=float(np.mean(A)), load=float(T.max()))


def job(a):
    n, what, k = a
    if what == "stand": return a, still(n, k)
    kind = dict(walk="walk", back="walk", left="turn", right="turn").get(what, "step"); p = np.array(json.loads((bot.HERE / f"walks-{n}-{kind}.json").read_text())["p"])
    r = bot.run(n, p, dict(back=2, left=3, right=4).get(what, 1), k, secs=9, edge=int(what[4:]) if what.startswith("edge") else 0, most=30); r["touch"] = len(r["touch"]); return a, r


if __name__ == "__main__":
    jobs = [(n, w, k) for n in (12, 16) for w in ("stand", "walk", "left", "right", "step", "edge5", "edge10", "edge15") for k in KS]; R = {}
    with ProcessPoolExecutor(5) as pool:
        for (n, w, k), r in pool.map(job, jobs, chunksize=4): R.setdefault(f"{n} {w}", []).append(r)
    json.dump(R, open(bot.HERE / "numbers.json", "w"))
    for key, v in R.items():
        g = lambda f: np.array([r[f] for r in v], float)
        s = f"{key:10} mean {g('mean').mean():.2f} A"
        if "peak" in v[0]: s += f"  peak usual {np.median(g('peak')):.2f} worst {g('peak').max():.2f}  load usual {np.median(g('load')) * 100:.0f}% worst {g('load').max() * 100:.0f}%  rms {g('T').max():.2f}  falls {(g('up') < .7).sum()}  least upright {g('up').min():.2f} other parts touch in {(g('touch') > 0).sum()}"
        else: s += f"  load {np.median(g('load')) * 100:.0f}% worst {g('load').max() * 100:.0f}%"
        if "v" in v[0]: s += f"  speed {np.median(g('v')):.0f} (worst {g('v').min():.0f}) mm/s  turn {np.median(g('turn')):.1f} (worst {g('turn').min():.1f}) deg/s  lift {np.median(g('lift')):.1f} (worst {g('lift').min():.1f}) mm  over 3 A {g('over3').mean() * 100:.0f}% of the time"
        if "over" in v[0]: s += f"  over {int(g('over').sum())} of {len(v)}  time {np.median(g('t')):.0f} s"
        print(s)
