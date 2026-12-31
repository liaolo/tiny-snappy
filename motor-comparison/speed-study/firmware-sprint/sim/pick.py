"""Chooses between a few finished walks on robots 24-71, which none was tuned on. The winner is then judged on others again (rug.py unseen, FROM=72).
pick.py forward|backward|turn A.json B.json ..."""
import json, sys
import multiprocessing as mp
import numpy as np
import rug as R
import walk as W


def job(a):
    what, n, k, o, at = a
    if what == "walk": return R.walk((n, k, o))
    R.AT = at; return R.cross((what, n, k, o))


if __name__ == "__main__":
    W.build(); name, G = sys.argv[1], [json.load(open(f))["gait"] for f in sys.argv[2:]]; ways = ("left", "right") if name == "turn" else (name,)
    C = {f"{i}": g for i, g in enumerate(G)}
    for i in range(len(G)):
        for j in range(i): C[f"{j}+{i}"] = ((np.array(G[i]) + G[j]) / 2).tolist()
    K = range(24, 72)
    with mp.get_context("spawn").Pool(W.WORKERS) as pool:
        for c, g in C.items():
            for s in (.8, 1):
                o = dict(style=1, gait=g, speed=s); r = pool.map(job, [("walk", n, k, o, 0) for n in ways for k in K], chunksize=2)
                e = [] if name == "turn" else pool.map(job, [(("edge 5", "cable 5", "edge 4 25")[k % 3], name, k, o, 85 + k) for k in K], chunksize=1)
                p = np.array([x["all"] for x in r]); q = np.array([x["peak"] for x in e] or [0])
                print(f"{c:5} speed {s}: {np.mean([x['v'] for x in r]):.1f}, lift {np.mean([x['lift'] for x in r]):.1f}/{min(x['lift'] for x in r):.1f}, falls {sum(x['up'] < .7 for x in r)}, peak {p.mean():.2f}/{p.max():.2f}, over 3 A {(p > 3).sum()}/{len(p)}"
                      f" | over the edge {sum(x['over'] for x in e)}/{len(e)}, peak {q.mean():.2f}/{q.max():.2f}, over 3 A {(q > 3).sum()}, falls {sum(x['up'] < .7 for x in e)}, touching {[t for x in e for t in x['touch']]}", flush=True)
