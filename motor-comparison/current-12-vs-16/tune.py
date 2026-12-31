"""Finds a walk for each robot with the same effort: same search, same number of tries, same practice robots (6, and 4 for the edges), same score.
python tune.py 12|16 walk|turn|step   ->  walks-<motors>-<kind>.json"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import bot

#            hz   mid  rear reach lift height duty hipR liftR arm rearLift rearH behind lean round across | knee kneeRear swing rearSwing bow
SIZE = np.array([.25, 4, 5, 3, 6, 5, .06, 80, 80, 5, 4, .15, .08, 3, .15, .02, 10, 6, 10, .3, 5])
LOW = np.array([.3, -24, -10, 3, 0, 5, .50, 60, 80, -180, -10, .4, .2, 0, .35, .45, 0, -20, -40, 0, -20])
# steps a second, reach and share of time on the floor: the limits the present robot's walk was chosen under (simple12/firmware/sim/search.py)
TOP = np.array([1.5, 0, 40, 18, 60, 45, .9, 400, 400, -160, 25, 1.6, .8, 20, 1, .55, 60, 20, 50, 2, 25])
PRACTICE = (0, 101, 102, 103, 104, 105)              # not among the 24 used for the numbers
GENS, POP, STARTS = 45, 20, 2


def score(a):
    n, kind, p = a; s = []
    for k in PRACTICE[:4] if kind == "step" else PRACTICE:
        if kind == "step":
            for e in (5, 10):
                r = bot.run(n, p, 1, k, edge=e, most=24)
                s.append((60 + 30 * (1 - r["t"] / 24) if r["over"] else 50 * np.clip(r["x"] / 215, 0, 1) - 10) - 25 * max(0, r["peak"] - 3) - (40 if r["up"] < .8 else 0))
        else:
            r = bot.run(n, p, 1 if kind == "walk" else 3, k, secs=6)
            good = r["v"] - .5 * r["side"] if kind == "walk" else 3 * r["turn"] - .5 * abs(r["v"])
            s.append(good - 40 * max(0, r["peak"] - 3) - 10 * max(0, 4 - r["lift"]) - 300 * max(0, .97 - r["up"]) - (5 if r["touch"] else 0))
    s = np.array(s); return float(.7 * s.mean() + .3 * s.min())


def cma(n, kind, seed, pool):
    base = np.array(bot.G12[kind] + ([5, 0, 5, 1, 0] if n == 16 else []), float); N = len(base); S, lo, hi = SIZE[:N], LOW[:N], TOP[:N]
    r = np.random.default_rng(seed); mu = POP // 2; w = np.log(mu + .5) - np.log(np.arange(1, mu + 1)); w /= w.sum(); me = 1 / (w ** 2).sum()
    cs = (me + 2) / (N + me + 5); ds = 1 + cs + 2 * max(0, ((me - 1) / (N + 1)) ** .5 - 1); cc = (4 + me / N) / (N + 4 + 2 * me / N)
    c1 = 2 / ((N + 1.3) ** 2 + me); cm = min(1 - c1, 2 * (me - 2 + 1 / me) / ((N + 2) ** 2 + me)); chi = N ** .5 * (1 - 1 / (4 * N) + 1 / (21 * N * N))
    x, sg, C, ps, pc = np.zeros(N), .7, np.eye(N), np.zeros(N), np.zeros(N); best = (-1e9, None)
    for g in range(GENS):
        d, B = np.linalg.eigh(C); d = np.sqrt(np.maximum(d, 1e-12)); Y = (r.normal(size=(POP, N)) * d) @ B.T; X = x + sg * Y
        if g == 0: X[0] = x; Y[0] = 0
        real = [np.clip(base + S * q, lo, hi) for q in X]; f = np.array(list(pool.map(score, [(n, kind, q) for q in real])))
        far = ((X - (np.array(real) - base) / S) ** 2).sum(1); o = np.argsort(-(f - 2 * far)); i = int(f.argmax())
        if f[i] > best[0]: best = (float(f[i]), real[i])
        y = w @ Y[o[:mu]]; x = x + sg * y; ps = (1 - cs) * ps + (cs * (2 - cs) * me) ** .5 * (B @ ((B.T @ y) / d))
        h = np.linalg.norm(ps) / (1 - (1 - cs) ** (2 * g + 2)) ** .5 < (1.4 + 2 / (N + 1)) * chi; pc = (1 - cc) * pc + h * (cc * (2 - cc) * me) ** .5 * y
        C = (1 - c1 - cm) * C + c1 * np.outer(pc, pc) + cm * (Y[o[:mu]].T * w) @ Y[o[:mu]]; sg *= np.exp(cs / ds * (np.linalg.norm(ps) / chi - 1))
        if g % 10 == 9: print(n, kind, "start", seed, "round", g + 1, "best", round(best[0], 1), "now", round(float(f.max()), 1), "size", round(float(sg), 2), flush=True)
    return best


if __name__ == "__main__":
    n, kind = int(sys.argv[1]), sys.argv[2]
    with ProcessPoolExecutor(6) as pool:
        got = [cma(n, kind, s, pool) for s in range(1, STARTS + 1)]
    s, p = max(got, key=lambda b: b[0]); print(n, kind, [round(g[0], 1) for g in got], np.round(p, 3).tolist())
    json.dump(dict(score=s, starts=[g[0] for g in got], tries=GENS * POP * STARTS, p=p.tolist()), open(bot.HERE / f"walks-{n}-{kind}.json", "w"))
