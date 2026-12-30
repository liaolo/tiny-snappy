"""Looks for the fastest walk (or turn) at each knee angle whose current stays under a limit.
   python search12.py forward|backward|turn [servo amps 2.3] [knees -100,-115,...] [arm high|low|any] [grams] [com_x]  -> prints and adds to gaits.json"""
import json
import os
import multiprocessing as mp
import sys

if os.environ.get("GEO") == "draft2":                      # the second draft's own parts. The first round: GEO=old, or none
    from draft2 import *
else:
    from robot12 import *

A = sys.argv[1:] + [None] * 6
MOVE, LIMIT = A[0] or "forward", float(A[1] or 2.3)
KNEES = [float(x) for x in (A[2] or "-95,-110,-125,-141,-150").split(",")]
ARM, GRAMS, COM = A[3] or "high", float(A[4] or 525), float(A[5] or (2.5 if GEO == "draft2" else 13))
CLEAR = float(os.environ.get("CLEAR", 6))                 # mm a foot should rise
SIDES = dict(forward=(1, 1), backward=(-1, -1), turn=(-1, 1))[MOVE]
#               hz  mid  rear reach lift height duty hipRate liftRate arm
LOW = np.array([0.5, MID_LO + 4, 0, 6, 5, 8, 0.5, 80, 100, {"high": -200, "low": -75, "any": -200}[ARM], -15, 0.6])
HIGH = np.array([2.5, 10, 60, 28, 75, 40, 0.8, 450, 450, {"high": -95, "low": -45, "any": -45}[ARM], 15, 2.2])
if GEO == "draft2":
    LOW[0], LOW[1], LOW[9], HIGH[9], HIGH[2] = 0.7, -28, *CLAWS_UP, 40
ROBOTS = (0, 7, 11, 12, 13, 15, 21)          # the usual one, the slipperiest and grippiest floors, and those that draw most


def fix(x):
    x = np.clip(x, LOW, HIGH)
    x[3] = min(x[3], x[1] - MID_LO, MID_HI - x[1], (x[2] - x[1]) / 2, x[2] - REAR_LO, REAR_HI - x[2])     # hips inside their limits, and neighbours apart
    x[5] = min(x[5], (85 if GEO == "draft2" else 77) - x[4])
    return x


def clearance(p, knee):
    """mm a foot rises while it swings, from the angles after the speed limits (35 mm thigh, 62 mm shin)."""
    q, d = walk(p, SIDES, 3)
    a = np.radians(q[80:, 4])
    z = 37 * np.sin(a) + 67 * np.sin(a + np.radians(knee))
    return z.max() - z.min()


def score(a):
    x, knee = a
    x = fix(x)
    p = dict(zip(NAMES, x))
    if x[3] < 3 or x[5] < 5:
        return -999, x, None
    clear = clearance(p, knee)
    if clear < 4:                                                          # not worth simulating
        return -500 + clear, x, None
    r = [run(*walk(p, SIDES[::-1] if MOVE == "turn" and k % 2 else SIDES, 5), k, knee=(knee, knee), grams=GRAMS, com_x=COM) for k in ROBOTS]
    v = np.array([i["turn"] * (-1 if k % 2 else 1) if MOVE == "turn" else i["forward"] * SIDES[0] for i, k in zip(r, ROBOTS)])
    if MOVE == "turn":
        v = v * -np.sign(SIDES[0])                                          # left legs back: it turns left, counted up
    peak = max(i["peak"] for i in r)
    s = (v.mean() / 2 + v.min() / 2) * (3 if MOVE == "turn" and GEO == "draft2" else 1) - 400 * max(0, peak - LIMIT) - 1000 * max(0, 0.93 - min(i["up"] for i in r)) - 100 * max(i["belly"] for i in r)
    if ARM == "high":
        s -= 200 * max(i["claw"] for i in r)
    s -= 100 * max(0, max(i["rms"][:8].max() for i in r) - 0.45)
    if MOVE != "turn":
        s -= 1.5 * np.mean([abs(i["turn"]) for i in r])
    if GEO == "draft2":
        clear = np.mean([steps(i, p["hz"]).min() for i in r])                # the lowest foot, as simulated
    s -= (12 if GEO == "draft2" else 20) * max(0, CLEAR - clear)                                             # carpet, crumbs, a wrong trim
    return s, x, (clear, v.mean(), v.min(), peak, np.mean([i["mean"] for i in r]), min(i["up"] for i in r), max(i["rms"][4:8].max() for i in r), max(i["claw"] for i in r))


if __name__ == "__main__":
    out = HERE / f"gaits-{GEO}.json"
    with mp.get_context("spawn").Pool(16) as pool:
        for knee in KNEES:
            rng = np.random.default_rng(7)
            X = rng.uniform(LOW, HIGH, (int(os.environ.get("RANDOM", 320)), len(LOW)))
            X[:, 4] = np.clip(-knee - 90 + rng.uniform(-30, 25, len(X)), 5, 75)          # shins near upright to start with
            # earlier finds at every knee angle, with the shin kept at the same slope, are in the first round too
            old = (json.loads((HERE / "gaits-cad.json").read_text()) if GEO == "draft2" else {}) | (json.loads(out.read_text()) if out.exists() else {})
            for j, (name, g0) in enumerate(old.items()):
                x = np.array([g0.get(n, float(n == "rearHeight")) for n in NAMES])
                x[4] += float(name.split()[-1]) - knee
                X[j] = x
                if MOVE == "backward":                                             # its own best drags the feet: also start from walks that lift them
                    X[j + 40] = x + [0, 0, 0, 0, 0, 8, 0, 0, 100, 0, 5, 0.3]
            best = sorted(pool.map(score, [(x, knee) for x in X]), key=lambda r: -r[0])[:16]
            for i in range(12):
                base = np.array([best[j][1] for j in rng.integers(0, len(best), 96)])
                X = base + rng.normal(0, 1, base.shape) * (HIGH - LOW) * 0.12 * 0.86 ** i
                best = sorted(best + pool.map(score, [(x, knee) for x in X]), key=lambda r: -r[0])[:16]
            s, x, r = best[0]
            print(f"{MOVE} {ARM} {GRAMS:.0f} g com {COM:.0f} limit {LIMIT} {MID_LO:.0f} knee {knee:.0f}: {s:6.1f}", " ".join(f"{n}={v:.2f}" for n, v in zip(NAMES, x)),
                  "| foot lifts %.1f mm; %.0f (least %.0f) peak %.2f mean %.2f upright %.2f lift rms %.2f claw %.2f" % r if r else "", flush=True)
            g = json.loads(out.read_text()) if out.exists() else {}
            g[f"{MOVE} {ARM} {GRAMS:.0f} {COM:.0f} {LIMIT}{"" if CLEAR == 6 else f" foot{CLEAR:.0f}"}{"" if MID_LO == -35 else f" hip{MID_LO:.0f}"} {knee:.0f}"] = dict(zip(NAMES, map(float, x)))
            out.write_text(json.dumps(g, indent=1))
