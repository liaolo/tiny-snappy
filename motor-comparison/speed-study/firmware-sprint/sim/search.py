"""Looks for walks that lift the feet higher.   nice ../../../.venv/bin/python search.py forward|backward|turn OUT.json [generations] [seed]
Tuned on the ten varied robots in TUNE only; judged afterwards on others (rug.py). An evolution strategy (CMA-ES) over the numbers of one Gait."""
import json
import multiprocessing as mp
import sys
import time

import numpy as np

import rug as R
import walk as W

TUNE = (0, 2, 5, 6, 9, 13, 14, 16, 21, 12)
CROSS = (0, 3, 6, 9, 10, 13, 14, 16, 18, 21)
#               hz   mid  rear reach lift height duty hipRate liftRate arm rearLift rearHeight behind lean round across
LOW = np.array([.30, -24, -5, 4, 15, 12, .50, 100, 120, -180, -15, .6, .15, -4, .35, .4999 if len(sys.argv) < 2 or sys.argv[1] != "turn" else .45])
HIGH = np.array([1.5, -4, 30, 18, 60, 50, .88, 400, 400, -160, 30, 1.6, .60, 26, 1., .9 if len(sys.argv) > 1 and sys.argv[1] == "turn" else .5])
NAME = sys.argv[1] if len(sys.argv) > 1 else "forward"
if NAME == "backward": LOW[12], HIGH[12] = .4, .85                       # the same one foot at a time, in the other order
WAYS = ("left", "right") if NAME == "turn" else (NAME,)


def tidy(u):
    x = LOW + np.clip(u, 0, 1) * (HIGH - LOW)
    x[3] = min(x[3], x[1] + 26, 14 - x[1])                             # the middle hips' own range
    return np.r_[x[:12], 1, x[12:]]                                    # speed is filled in at the end


def job(a):
    what, x, k = a
    for n in WAYS: R.put(1, n, x)
    n = WAYS[k % len(WAYS)]
    o = dict(style=1, speed=(1, .8)[k // 2 % 2])                          # half of them at the default speed
    if what == "walk": return R.walk((n, k, o))
    R.AT = 88 + 2.3 * k                                                  # the edge comes at another moment of the step for each
    return R.cross((("edge 5", "cable 5", "edge 5")[k % 3], n, k, o | dict(most=40)))


def score(r, c):
    turn = NAME == "turn"
    v = np.array([i["v"] for i in r]) * (6 if turn else 1); peak = max(i["all"] for i in r)
    lift, least = np.mean([i["lift"] for i in r]), min(i["lift"] for i in r)
    s = min(v.mean(), 60) / 2 + min(v.min(), 60) / 2 - 250 * max(0, peak - 2.7) - 10 * max(0, (8 if turn else 10) - lift) - 10 * max(0, (5 if turn else 7) - least) - 400 * sum(i["up"] < .85 for i in r)
    if not turn: s -= .5 * np.mean([abs(i["side"]) for i in r])
    s -= 20 * sum(bool(i["touch"]) for i in r)
    if c: s -= 25 * sum(not i["over"] for i in c) + 60 * float(np.mean([max(0, i["peak"] - 2.6) for i in c])) + 40 * max(0, max(i["peak"] for i in c) - 2.8) + 200 * sum(i["up"] < .8 for i in c)
    elif not turn: s -= 260
    return s, dict(v=v.mean(), vmin=v.min(), lift=lift, least=least, peak=peak, over=sum(i["over"] for i in c) if c else None, cpeak=max(i["peak"] for i in c) if c else None)


def generation(pool, U):
    X = [tidy(u) for u in U]
    got = pool.map(job, [("walk", x, k) for x in X for k in TUNE], chunksize=2); n = len(TUNE)
    r = [got[i * n:(i + 1) * n] for i in range(len(X))]
    first = [score(q, None)[0] for q in r]
    good = [i for i in np.argsort(first)[::-1][:len(X) // 2] if first[i] > -420] if NAME != "turn" else []        # only the better half walks over the edge
    c = pool.map(job, [("cross", X[i], k) for i in good for k in CROSS], chunksize=1); m = len(CROSS)
    c = {i: c[j * m:(j + 1) * m] for j, i in enumerate(good)}
    return [score(r[i], c.get(i)) for i in range(len(X))]


if __name__ == "__main__":
    out, gens, seed = sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 30, int(sys.argv[4]) if len(sys.argv) > 4 else 1
    W.build(); rng = np.random.default_rng(seed); N = len(LOW); t0 = time.time()
    with mp.get_context("spawn").Pool(W.WORKERS) as pool:
        x = np.array([*json.load(open(sys.argv[5]))["gait"], .5][:17]) if len(sys.argv) > 5 else R.gait(0, WAYS[0]); u0 = (np.r_[x[:12], x[13:]] - LOW) / (HIGH - LOW)
        U = [u0] + ([np.clip(u0 + rng.normal(0, .08, N), 0, 1) for _ in range(40)] if len(sys.argv) > 5 else [rng.uniform(0, 1, N) for _ in range(160)])
        for duty, behind in ((.8, .25), (.75, .25), (.8, .75 - .2), (.7, .3), (.6, .4), (.55, .5)):           # hand-made starts
            for h in (25, 35):
                for lean in (0, 6, 12):
                    y = x.copy(); y[0], y[5], y[6], y[13], y[14], y[15] = .5, h, duty, behind, lean, .7
                    U.append((np.r_[y[:12], y[13:]] - LOW) / (HIGH - LOW))
        if NAME == "turn":                                                 # around the robot, one foot after the other
            for hz in (.4, .7, 1.):
                for lean in (0, 8, 16):
                    for across, behind, duty in ((.75, .25, .8), (.5, .3, .8), (.6, .3, .75), (.75, .25, .72)):
                        U.append((np.array([hz, -8, 12, 12, 35, 22, duty, 250, 250, -174, 15, .8, behind, lean, .5, across]) - LOW) / (HIGH - LOW))
        U = np.clip(U, 0, 1); got = generation(pool, U); o = np.argsort([-g[0] for g in got])
        print("start", *[(round(got[i][0], 1), {k: v if v is None else round(float(v), 2) for k, v in got[i][1].items()}) for i in o[:4]], sep="\n ", flush=True)
        best = (got[o[0]][0], U[o[0]], got[o[0]][1])
        lam, mu = 24, 8; w = np.log(mu + .5) - np.log(np.arange(1, mu + 1)); w /= w.sum(); me = 1 / (w ** 2).sum()
        cs = (me + 2) / (N + me + 5); ds = 1 + cs; cc = 4 / (N + 4); c1 = 2 / ((N + 1.3) ** 2 + me); cm = min(1 - c1, 2 * (me - 2 + 1 / me) / ((N + 2) ** 2 + me))
        m, sig, Cv, ps, pc, chi = best[1].copy(), .08 if len(sys.argv) > 5 else .15, np.eye(N), np.zeros(N), np.zeros(N), np.sqrt(N) * (1 - 1 / (4 * N))
        for g in range(gens):
            d, B = np.linalg.eigh(Cv); d = np.sqrt(np.maximum(d, 1e-12))
            Y = (rng.normal(size=(lam, N)) * d) @ B.T; U = m + sig * Y
            got = generation(pool, U); pen = [20 * ((u - np.clip(u, 0, 1)) ** 2).sum() for u in U]
            o = np.argsort([-(q[0] - p) for q, p in zip(got, pen)])
            if got[o[0]][0] > best[0]: best = (got[o[0]][0], np.clip(U[o[0]], 0, 1), got[o[0]][1])
            y = w @ Y[o[:mu]]; m = m + sig * y
            ps = (1 - cs) * ps + np.sqrt(cs * (2 - cs) * me) * (B @ ((B.T @ y) / d)); pc = (1 - cc) * pc + np.sqrt(cc * (2 - cc) * me) * y
            Cv = (1 - c1 - cm) * Cv + c1 * np.outer(pc, pc) + cm * (Y[o[:mu]].T * w) @ Y[o[:mu]]
            sig *= np.exp(cs / ds * (np.linalg.norm(ps) / chi - 1))
            json.dump(dict(score=best[0], gait=tidy(best[1]).tolist(), what={k: v if v is None else float(v) for k, v in best[2].items()}), open(out, "w"))
            print(g, f"{time.time() - t0:.0f} s, sigma {sig:.3f}, best {best[0]:.1f}", {k: v if v is None else round(float(v), 2) for k, v in best[2].items()}, np.round(tidy(best[1]), 2).tolist(), flush=True)
