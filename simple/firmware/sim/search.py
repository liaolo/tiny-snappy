"""Looks for the fastest walk whose current stays under a limit, on 8 varied robots.   python search.py [servo amps, default 2.3] -> prints
The best row goes into ../tiny-snappy-simple/gait.h by hand."""
import multiprocessing as mp
import sys

from robot import *

NAMES = ["hz", "front", "rear", "reach", "height", "duty", "stance", "crawl", "hipRate", "liftRate"]
LOW = np.array([0.4, 0, -60, 8, 15, 0.5, 0, 0, 80, 80])
HIGH = np.array([3.0, 45, 0, 37, 40, 0.80, 20, 0, 450, 450])
START = [1.06, 22, -6, 21.9, 24, 0.5, 19.5, 0, 222, 390]         # from an earlier search
G, LIMIT = geometry(), float(sys.argv[1]) if len(sys.argv) > 1 else 2.3


def score(p, robots=(0, 1, 3, 4, 5, 6, 8, 9)):
    p = p.copy()
    p[3] = min(p[3], 54 - p[1], p[1] + 19, 74 + p[2], 19 - p[2])          # stay inside the hips' limits
    lift = 47 * (np.cos(np.radians(p[6])) - np.cos(np.radians(p[6] + p[4])))
    if p[7] > 0.5:
        p[5] = max(p[5], 0.76)
    q, d = trace("forward", 5, p)
    rs = [run(G, q, d, k) for k in robots]
    v = np.array([r["forward"] for r in rs])
    peak = max(r["peak"] for r in rs)
    s = v.mean() * 0.5 + v.min() * 0.5 - 200 * max(0, peak - LIMIT) - 1000 * max(0, 0.95 - min(r["up"] for r in rs)) - 200 * max(r["belly"] for r in rs)
    s -= 30 * max(0, 5 - lift)                                # a foot must clear 5 mm: carpet, crumbs, a wrong trim
    s -= 1.5 * np.mean([abs(r["turn"]) for r in rs])
    return s, p, (v.mean(), v.min(), v.max(), peak, np.mean([r["mean"] for r in rs]), max(r["hard"] for r in rs))


def main():
    rng = np.random.default_rng(5)
    with mp.get_context("spawn").Pool(16) as pool:
        for crawl in (0, 1):
            X = rng.uniform(LOW, HIGH, (160, 10)); X[:, 7] = crawl
            X[0] = START[:7] + [crawl] + START[8:]
            best = sorted(pool.map(score, X), key=lambda r: -r[0])[:12]
            for i in range(14):
                base = np.array([best[j][1] for j in rng.integers(0, len(best), 64)])
                X = np.clip(base + rng.normal(0, 1, base.shape) * (HIGH - LOW) * 0.12 * 0.85 ** i, LOW, HIGH); X[:, 7] = crawl
                best = sorted(best + pool.map(score, X), key=lambda r: -r[0])[:12]
            for s, p, r in best[:3]:
                print(f"{s:6.1f}", " ".join(f"{n}={x:.2f}" for n, x in zip(NAMES, p)), "| mm/s mean %.0f min %.0f max %.0f, peak %.2f A mean %.2f A, hottest %.2f" % r, flush=True)


if __name__ == "__main__":
    main()
