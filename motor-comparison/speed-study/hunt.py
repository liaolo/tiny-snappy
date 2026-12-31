"""Looks for the fastest walk that stays upright, straight and clear of itself, with the honest servo.
python hunt.py MOTORS POWER [wide]  ->  best-MOTORS-POWER.json.   Starts from four ways of moving; the search may blend them.  wide: hip stops opened up"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import fast
from fast import bot

STYLES = {"diagonal trot": dict(behind=.5, across=.5, duty=.5, height=16), "bounding": dict(behind=.5, across=0, duty=.5, height=18), "crawl with overlap": dict(behind=.25, across=.5, duty=.7, height=20), "shuffle": dict(behind=.5, across=.5, duty=.55, height=5)}
#                hz  mid  rear reach lift height duty hipR liftR arm rearLift rearH behind lean round across | knee kneeRear swing rearSwing bow
SIZE = np.array([.5, 5, 6, 4, 8, 6, .07, 60, 60, 5, 6, .2, .06, 2, .15, .05, 10, 6, 10, .3, 5])
LOW = np.array([.5, -24, -14, 4, 0, 0, .30, 100, 100, -180, -20, .3, -.1, 0, .35, -.1, 0, -20, -40, 0, -20])
TOP = np.array([4.5, 0, 40, 22, 65, 45, .85, 400, 400, -150, 30, 1.8, 1.1, 20, 1, 1.1, 65, 25, 50, 2, 30])
PRACTICE = (0, 101, 102, 103, 105); GENS, POP = 28, 20


def stops(wide):
    if wide: bot.HI[:2], bot.LO[2:4], bot.LO[:2], bot.HI[2:4] = 30, -30, -40, 55
    return np.r_[TOP[:3], 34, TOP[4:]] if wide else TOP


def score(a):
    n, power, p, wide = a; stops(wide); s = []
    for k in PRACTICE:
        r = fast.run(n, p, 1, k, power, secs=4.5)
        s.append(r["v"] - .5 * r["side"] - 1.5 * max(0, r["drift"] - 8) - 400 * max(0, .95 - r["up"]) - 150 * max(0, r["over"] - .02) - 300 * max(0, r["hot"] - .5) - (30 if r["rub"] else 0) - 2 * max(0, r["bounce"] - 12))
    s = np.array(s); return float(.6 * s.mean() + .4 * s.min())


def cma(n, power, style, wide, pool, seed=1, start=None):
    q = dict(zip(bot.P12, [2.0, -12, 12, 14, 38, 16, .5, 400, 400, -170, 6, .8, .5, 0, .8, .5])) | STYLES.get(style, {})
    base = np.array(list(q.values()) + ([10, 0, 8, 1, 0] if n == 16 else []), float) if start is None else np.array(start, float); N = len(base); S, lo, hi = SIZE[:N], LOW[:N], stops(wide)[:N]
    r = np.random.default_rng(seed); mu = POP // 2; w = np.log(mu + .5) - np.log(np.arange(1, mu + 1)); w /= w.sum(); me = 1 / (w ** 2).sum()
    cs = (me + 2) / (N + me + 5); ds = 1 + cs + 2 * max(0, ((me - 1) / (N + 1)) ** .5 - 1); cc = (4 + me / N) / (N + 4 + 2 * me / N)
    c1 = 2 / ((N + 1.3) ** 2 + me); cm = min(1 - c1, 2 * (me - 2 + 1 / me) / ((N + 2) ** 2 + me)); chi = N ** .5 * (1 - 1 / (4 * N) + 1 / (21 * N * N))
    x, sg, C, ps, pc = np.zeros(N), .6, np.eye(N), np.zeros(N), np.zeros(N); best = (-1e9, base)
    for g in range(GENS):
        d, B = np.linalg.eigh(C); d = np.sqrt(np.maximum(d, 1e-12)); Y = (r.normal(size=(POP, N)) * d) @ B.T; X = x + sg * Y
        if g == 0: X[0] = x; Y[0] = 0
        real = [np.clip(base + S * v, lo, hi) for v in X]; f = np.array(list(pool.map(score, [(n, power, v, wide) for v in real])))
        far = ((X - (np.array(real) - base) / S) ** 2).sum(1); o = np.argsort(-(f - 2 * far)); i = int(f.argmax())
        if f[i] > best[0]: best = (float(f[i]), real[i])
        y = w @ Y[o[:mu]]; x = x + sg * y; ps = (1 - cs) * ps + (cs * (2 - cs) * me) ** .5 * (B @ ((B.T @ y) / d))
        h = np.linalg.norm(ps) / (1 - (1 - cs) ** (2 * g + 2)) ** .5 < (1.4 + 2 / (N + 1)) * chi; pc = (1 - cc) * pc + h * (cc * (2 - cc) * me) ** .5 * y
        C = (1 - c1 - cm) * C + c1 * np.outer(pc, pc) + cm * (Y[o[:mu]].T * w) @ Y[o[:mu]]; sg *= np.exp(cs / ds * (np.linalg.norm(ps) / chi - 1))
    return best


if __name__ == "__main__":
    n, power, wide = int(sys.argv[1]), sys.argv[2], "wide" in sys.argv; got = {}
    with ProcessPoolExecutor(4) as pool:
        for s in list(STYLES) if (n, power, wide) == (12, '3A', False) else ['diagonal trot', 'crawl with overlap']:      # the other two gave no more
            b = cma(n, power, s, wide, pool); got[s] = b; print(n, power, "wide" if wide else "", s, round(b[0], 1), np.round(b[1], 2).tolist(), flush=True)
        s = max(got, key=lambda q: got[q][0]); b = cma(n, power, s, wide, pool, 2, got[s][1]); b = max(b, got[s], key=lambda q: q[0]); print("   best", s, round(b[0], 1), flush=True)
    json.dump(dict(motors=n, power=power, wide=wide, style=s, score=b[0], p=list(map(float, b[1])), styles={q: dict(score=v[0], p=list(map(float, v[1]))) for q, v in got.items()}), open(fast.HERE / f"best-{n}-{power}{'-wide' if wide else ''}.json", "w"), indent=1)
