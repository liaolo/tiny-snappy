"""Search for the sprint walk of the 12-motor robot.  python huntsprint.py NAME POWER [feel] [spring] [toe] [wide] [from=NAME]  -> sprint-NAME.json
First start: the walk from an outside experiment (1.8 strides a second). Second start: a quicker one."""
import json
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import fast
import hunt
import sprint

FLAGS = [a for a in sys.argv[3:] if "=" not in a]; PRACTICE = (0, 101, 102, 103, 105); GENS, POP = 30, 20
SIZE = list(hunt.SIZE[:16]) + [.2, .06, .3]; LOW = list(hunt.LOW[:16]) + [.4, -.2, 0]; TOP = list(hunt.TOP[:16]) + [1.8, .2, 1]
LOW[0], TOP[0], LOW[3] = .9, 5.6, 7
if len(sys.argv) > 2 and fast.POWER.get(sys.argv[2], fast.POWER['3A']).hips == 'DS919MG': TOP[7] = TOP[8] = 600     # faster hips may get faster orders
OUTSIDE = [1.8, -12, 10, 13, 42, 10, .5015, 400, 241.1, -178.16, 4, 1, .5, 0, 1, .5, 1, 0, 0]
DASH = [5.4, -15.23, 7.77, 10.77, 45.8, 13.9, .454, 400, 400, -178, 7.54, 1.009, .534, 0, .711, .5, 1, 0, 0]          # a later outside walk, 5.4 strides a second
LATE = 40 if 'late' in FLAGS else 30
QUICK = [2.45, -11.2, 17.5, 18.9, 50.9, 15.4, .6, 394, 394, -172, 4.4, .6, .35, 3, .4, .5, 1, 0, 0]
EXTRA = dict(feel=([.15, .15, .5], [-.6, -.6, -3], [.8, .8, 3], [0, 0, 0]), spring=([.1, .1, 10, 10], [0, 0, -60, -60], [.6, .6, 30, 30], [.2, .2, -20, -20]), toe=([1, .15], [.5, .05], [10, .8], [3, .3]))
KEYS = [k for k in EXTRA if k in FLAGS]


def split(v):
    o, i = {}, 19
    for k in KEYS: n = len(EXTRA[k][0]); o[k] = tuple(v[i:i + n]); i += n
    return np.array(v[:19]), o


def score(a):
    v, power, wide = a; hunt.stops(wide); p, o = split(v); s = []
    for k in PRACTICE:
        r = sprint.run(p, k, power, secs=4.5, lag=LATE, **o)
        s.append(r["v"] - .7 * r["side"] - 1.5 * max(0, r["drift"] - 6) - 400 * max(0, .95 - r["up"]) - (150 if LATE == 40 else 60) * max(0, r["peak"] - fast.POWER[power].amps) - 200 * r["over"] - 300 * max(0, r["hot"] - .5) - (15 * max(0, 5 - r["lift"]) if LATE == 40 else 12 * max(0, 3.5 - r["lift"])) - (30 if r["rub"] else 0) - 2 * max(0, r["bounce"] - 12))
    s = np.array(s); return float(.6 * s.mean() + .4 * s.min())


def cma(base, power, wide, pool, seed):
    S = np.array(SIZE + [q for k in KEYS for q in EXTRA[k][0]]); lo = np.array(LOW + [q for k in KEYS for q in EXTRA[k][1]]); hi = np.array(TOP + [q for k in KEYS for q in EXTRA[k][2]]); hi[3] = 32 if wide else hi[3]; N = len(base)
    r = np.random.default_rng(seed); mu = POP // 2; w = np.log(mu + .5) - np.log(np.arange(1, mu + 1)); w /= w.sum(); me = 1 / (w ** 2).sum()
    cs = (me + 2) / (N + me + 5); ds = 1 + cs + 2 * max(0, ((me - 1) / (N + 1)) ** .5 - 1); cc = (4 + me / N) / (N + 4 + 2 * me / N)
    c1 = 2 / ((N + 1.3) ** 2 + me); cm = min(1 - c1, 2 * (me - 2 + 1 / me) / ((N + 2) ** 2 + me)); chi = N ** .5 * (1 - 1 / (4 * N) + 1 / (21 * N * N))
    x, sg, C, ps, pc = np.zeros(N), .5, np.eye(N), np.zeros(N), np.zeros(N); best = (-1e9, base)
    for g in range(GENS):
        d, B = np.linalg.eigh(C); d = np.sqrt(np.maximum(d, 1e-12)); Y = (r.normal(size=(POP, N)) * d) @ B.T; X = x + sg * Y
        if g == 0: X[0] = x; Y[0] = 0
        real = [np.clip(base + S * v, lo, hi) for v in X]; f = np.array(list(pool.map(score, [(v, power, wide) for v in real])))
        far = ((X - (np.array(real) - base) / S) ** 2).sum(1); o = np.argsort(-(f - 2 * far)); i = int(f.argmax())
        if f[i] > best[0]: best = (float(f[i]), real[i])
        y = w @ Y[o[:mu]]; x = x + sg * y; ps = (1 - cs) * ps + (cs * (2 - cs) * me) ** .5 * (B @ ((B.T @ y) / d))
        h = np.linalg.norm(ps) / (1 - (1 - cs) ** (2 * g + 2)) ** .5 < (1.4 + 2 / (N + 1)) * chi; pc = (1 - cc) * pc + h * (cc * (2 - cc) * me) ** .5 * y
        C = (1 - c1 - cm) * C + c1 * np.outer(pc, pc) + cm * (Y[o[:mu]].T * w) @ Y[o[:mu]]; sg *= np.exp(cs / ds * (np.linalg.norm(ps) / chi - 1))
    return best


if __name__ == "__main__":
    name, power, wide = sys.argv[1], sys.argv[2], "wide" in FLAGS; src = [a[5:] for a in sys.argv[3:] if a.startswith("from=")]; got = []
    starts = [json.loads((fast.HERE / f"sprint-{s}.json").read_text())["p"][:19] for s in src] or [OUTSIDE, QUICK]; starts += [DASH] if name in ('L3', 'L36', 'L5') else []
    with ProcessPoolExecutor(5) as pool:
        for i in range(max(2, len(starts))):
            b = cma(np.array(list(starts[i % len(starts)]) + [q for k in KEYS for q in EXTRA[k][3]], float), power, wide, pool, i + 1); got.append(b); print(name, power, "start", i + 1, round(b[0], 1), np.round(b[1], 2).tolist(), flush=True)
    b = max(got, key=lambda q: q[0]); json.dump(dict(name=name, power=power, keys=KEYS, wide=wide, score=b[0], starts=[g[0] for g in got], p=list(map(float, b[1]))), open(fast.HERE / f"sprint-{name}.json", "w"))
