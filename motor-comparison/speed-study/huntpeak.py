"""Search for a walk whose WORST practice robot keeps its current peak under a limit, in both simulations at once, through the compiled firmware copy.
python huntpeak.py NAME forward|backward|turn LIMIT [soft] [spread] [guard] [from=NAME] [gens=50] [seed=1] [lift=3.5] [rounds=4]   -> peak-NAME.json
After each round the best walk is tried on 200 practice robots in both simulations; the ones that draw most join the practice set."""
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import flow

ARG = dict(a.split("=") for a in sys.argv[1:] if "=" in a); PLAIN = [a for a in sys.argv[1:] if "=" not in a]
HARD = json.loads((flow.fast.HERE / 'hard.json').read_text()); PRACTICE = [('project', k) for k in HARD] + [('own', k) for k in HARD[:5] + HARD[-2:]]        # the 14 thirstiest of robots 100 to 199, and four ordinary ones
#      hz mid rear reach lift height duty hipRate liftRate arm rearLift rearHeight speed behind lean round across rearReach rearLate even soft spread guard
LOW = np.array([.5, -24, -8, 4, 20, 6, .45, 80, 100, -180, -15, .5, 1, .1, -4, .35, .45, .4, -.2, 0, 0, 0, 0.])
TOP = np.array([5.0, -2, 32, 24, 65, 34, .85, 400, 400, -160, 25, 1.6, 1, .75, 20, 1., .75, 1.8, .2, 1, 0, 0, 0.])
SIZE = np.array([.3, 2.5, 4, 2, 5, 3, .05, 50, 50, 5, 4, .15, 1, .08, 2.5, .15, .05, .2, .06, .3, .1, 200, .25])


WIDE = [(s, k) for s in flow.SIMS for k in (*range(100, 200), *range(300, 400))]


def bounds(flags):
    lo, hi = LOW.copy(), TOP.copy()
    if "soft" in flags: hi[20] = .75
    if "spread" in flags: lo[21], hi[21] = 250, 3200
    if "guard" in flags: lo[22], hi[22] = 1.7, 4.0
    return lo, hi


def legal(x, walk):
    x = x.copy(); x[3] = min(x[3], x[1] + 26, 7 - x[1]); x[17] = min(x[17], (45 - x[2]) / x[3], (x[2] + 15) / x[3], (x[2] + 3) / x[3] if x[1] + x[3] > -3 else 9); return x


def job(a):
    walk, x, k, sim = a; w = walk if walk != "turn" else ("left", "right")[k % 2]
    return flow.steady(sim, k, w, flow.QUICK, x, secs=5.0)


def score(R, walk, limit, want):
    g = lambda n: np.array([r[n] for r in R], float); v = g("turn") * 5 if walk == "turn" else g("v"); peak = max(g("peak")); top = np.sort(g("peak"))[-4:].mean()
    s = .5 * v.mean() + .5 * v.min() - 300 * max(0, peak - (limit - .06)) - 100 * max(0, top - (limit - .1)) - 12 * max(0, want - g("lift").min()) - 4 * max(0, want + 1.5 - np.median(g("lift"))) - 400 * max(0, .95 - g("up").min()) - 300 * max(0, max(g("hips").max(), g("lifts").max()) - .55) - 15 * sum(bool(r["rub"]) for r in R)
    if walk != "turn": s -= .5 * g("side").mean() + 2 * max(0, np.abs(g("turn")).max() - 4)
    else: s -= .3 * np.hypot(g("v"), g("side")).mean()
    return float(s) - 500 * sum(not r["done"] for r in R)


if __name__ == "__main__":
    name, walk, limit = PLAIN[0], PLAIN[1], float(PLAIN[2]); flags = PLAIN[3:]; gens, seed, want = int(ARG.get("gens", 45)), int(ARG.get("seed", 1)), float(ARG.get("lift", 3.5)); lo, hi = bounds(flags); f = flow.fast.HERE / f"peak-{name}.json"
    src = ARG.get("from", "sprint"); x0 = np.array(json.loads((flow.fast.HERE / f"peak-{src}.json").read_text())["gait"]) if (flow.fast.HERE / f"peak-{src}.json").exists() else flow.table(dict(sprint=flow.SPRINT, usual=flow.USUAL, high=flow.HIGH)[src], "left" if walk == "turn" else walk)
    x0[0] *= float(ARG.get("pace", 1)); x0[20:] = np.where(hi[20:] > 0, np.where(x0[20:] > 0, x0[20:], [.2, 1600, 3.0]), 0); x0 = np.clip(x0, lo, hi)
    on = np.where(hi > lo)[0]; N = len(on); POP, mu = 24, 9; r = np.random.default_rng(seed); w = np.log(mu + .5) - np.log(np.arange(1, mu + 1)); w /= w.sum(); me = 1 / (w ** 2).sum()
    cs = (me + 2) / (N + me + 5); ds = 1 + cs + 2 * max(0, ((me - 1) / (N + 1)) ** .5 - 1); cc = (4 + me / N) / (N + 4 + 2 * me / N); c1 = 2 / ((N + 1.3) ** 2 + me); cm = min(1 - c1, 2 * (me - 2 + 1 / me) / ((N + 2) ** 2 + me)); chi = N ** .5 * (1 - 1 / (4 * N) + 1 / (21 * N * N))
    x, sg, C, ps, pc, best, t0 = np.zeros(N), .7, np.eye(N), np.zeros(N), np.zeros(N), (-1e9, x0), time.time()
    per = max(1, gens // int(ARG.get('rounds', 4))); done = []
    with ProcessPoolExecutor(int(ARG.get('workers', 5))) as pool:
        for g in range(gens):
            d, B = np.linalg.eigh(C); d = np.sqrt(np.maximum(d, 1e-12)); Y = (r.normal(size=(POP, N)) * d) @ B.T; Y[0] = 0; Y[1] = ((best[1][on] - x0[on]) / SIZE[on] - x) / sg if g and g % per == 0 else Y[1]; real = []
            for y in x + sg * Y: z = x0.copy(); z[on] += SIZE[on] * y; real.append(legal(np.clip(z, lo, hi), walk))
            R = list(pool.map(job, [(walk, z, k, s) for z in real for s, k in PRACTICE], chunksize=5)); n = len(PRACTICE); best = best if g % per else (-1e9, best[1]); F = np.array([score(R[i * n:(i + 1) * n], walk, limit, want) for i in range(POP)])
            X = x + sg * Y; far = ((X - (np.array(real)[:, on] - x0[on]) / SIZE[on]) ** 2).sum(1); o = np.argsort(-(F - 1.5 * far)); i = int(F.argmax())
            if F[i] > best[0]: best = (float(F[i]), real[i]); q = R[i * n:(i + 1) * n]; what = {m: [round(float(np.median([z[m] for z in q])), 2), round(float((min if m in ("v", "turn", "lift") else max)([z[m] for z in q])), 2)] for m in ("v", "turn", "peak", "mean", "lift", "hips", "lifts")}; f.write_text(json.dumps(dict(name=name, walk=walk, limit=limit, flags=flags, score=best[0], practice=what, gait=best[1].tolist())))
            y = w @ Y[o[:mu]]; x = x + sg * y;  ps = (1 - cs) * ps + (cs * (2 - cs) * me) ** .5 * (B @ ((B.T @ y) / d)); h = np.linalg.norm(ps) / (1 - (1 - cs) ** (2 * g + 2)) ** .5 < (1.4 + 2 / (N + 1)) * chi; pc = (1 - cc) * pc + h * (cc * (2 - cc) * me) ** .5 * y
            C = (1 - c1 - cm) * C + c1 * np.outer(pc, pc) + cm * (Y[o[:mu]].T * w) @ Y[o[:mu]]; sg *= np.exp(cs / ds * (np.linalg.norm(ps) / chi - 1))
            if (g + 1) % per == 0:
                R = list(pool.map(job, [(walk, best[1], k, s) for s, k in WIDE], chunksize=8)); pk = np.array([r_["peak"] for r_ in R]); key = "turn" if walk == "turn" else "v"; v = np.array([r_[key] for r_ in R]); half = len(WIDE) // 2
                done.append(dict(score=score(R, walk, limit, want), gait=best[1].tolist(), v=[float(np.median(v)), float(v.min())], peak={s: [float(np.median(q_)), float(np.quantile(q_, .95)), float(q_.max()), int((q_ > limit).sum())] for s, q_ in zip(flow.SIMS, (pk[:half], pk[half:]))}, lift=[float(np.median([r_["lift"] for r_ in R])), float(min(r_["lift"] for r_ in R))]))
                for i in np.argsort(-pk)[:8]:
                    if WIDE[i] not in PRACTICE: PRACTICE.append(WIDE[i])
                sg = max(sg, .3); print(name, g + 1, {a: b for a, b in done[-1].items() if a != "gait"}, len(PRACTICE), "practice robots", flush=True)
    top_ = max(done, key=lambda z: z["score"]); J = json.loads(f.read_text()); f.write_text(json.dumps(J | dict(gait=top_["gait"], wide={a: b for a, b in top_.items() if a != "gait"}, rounds=done))); best = (top_["score"], np.array(top_["gait"]))
    print(name, walk, limit, flags, f"score {best[0]:.1f}", np.round(best[1], 2).tolist(), f"{time.time() - t0:.0f} s", flush=True)
