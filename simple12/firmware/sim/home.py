"""Simulated robots go home: from 24 places, facing any way, to dock C, with the firmware's own walking code, the brain's own dock finder and pilot, and drawn pictures.
../../../.venv/bin/python home.py [runs]      Not simulated: the pad under the belly (../../check-dock.py did that), charging, rugs, glare, people."""
import json
import math
import multiprocessing as mp
import sys

import numpy as np

import look as L
import walk as W
from snappy import dock

HOW = {"both": ("w60", "both", 0), "sign": ("none", "sign", 0), "dim": ("none", "sign", 0), "marker": ("w60", "marker", 0), "blind": ("w60", "both", 1)}


VERBOSE = False


def run(a):
    how, k = a
    kind, eye, blind = HOW[how.strip('+')]
    rng = np.random.default_rng(700 + k)
    r = W.Robot(k % 24, rng.uniform(.75, 1.25), gyro=(rng.normal(0, .05), 1 + rng.normal(0, .01), .015))
    if how.endswith("+"):                                     # it has walked here before and knows its own speed and sideways drift, though from another floor
        s = np.array(json.loads((W.HERE / "build" / "straight.json").read_text())["forward 1"][str(k % 24)]["1.0"][-1]); r.L.learned(r.a, s[0] / 936, 1, s[1] / s[0])
    r.go(2); r.wait()
    dist, b, a0 = rng.uniform(500, 1500), math.radians(rng.uniform(-50, 50)), rng.uniform(-math.pi, math.pi)
    X, Y, H = r.pose[-1]; H0 = math.radians(H); start = np.array([dock.FACE - dist * math.cos(b), dist * math.sin(b)])
    def true():                                               # where it really is, in the dock's frame
        x, y, h = r.pose[-1]; t = a0 - H0; dx, dy = x - X, y - Y
        return np.array([start[0] + dx * math.cos(t) - dy * math.sin(t), start[1] + dx * math.sin(t) + dy * math.cos(t), dock.turn_to(a0 + math.radians(h) - H0, 0)])
    lens, askew, pilot, known, lined = rng.uniform(.99, 1.01), math.radians(rng.normal(0, .7)), dock.Pilot(), False, False
    looks, log = 0, []
    class Eye:
        def look(self, im, heading, at, size): return L.see(im, at, size[0] / 480, heading, eye)
    def picture(big):
        nonlocal looks
        looks += 1; P = true(); im, at, s = L.picture((P[0], P[1], P[2] + askew), kind, big, rng, "dim" in how, lens)
        return im, at, (int(480 * s), int(640 * s))
    finder = dock.Finder(Eye(), picture)
    for _ in range(80):
        P, w = true(), r.where(); near = math.radians(w[2]) if known else None
        believed = np.array([w[0], w[1], dock.turn_to(near, 0)]) if known else None
        got = believed if blind and lined else finder.look(believed)                      # blind: steps and gyroscope only, from the start of the straight way in
        if got is not None: r.told(got[0], got[1], math.degrees(got[2]), got[0] > -480); known = True
        o = pilot.next(got, believed)
        log.append(o)
        if VERBOSE: print('true', P.round(2), 'seen', None if got is None else got.round(2), 'believed', w.round(2), '->', o, 'left', pilot.attempts, flush=True)
        if o[0] == "sit":
            b4 = true(); r.L.dock(r.a); r.wait(); break
        if o[0] == "help": break
        if o[0] == "look": continue
        if o[0] == "line" and got is not None: lined = True
        if o[0] == "back": lined = False
        W.order(r, o[0], math.degrees(o[1]) if o[0] == "turn" else o[1])
    e = true(); t = r.t + looks * .7
    return dict(k=k, end="sat" if log[-1][0] == "sit" else str(log[-4:]), x=e[0], y=e[1], a=math.degrees(e[2]), t=t, tries=6 - pilot.attempts, up=r.up, peak=max(r.amps))


if __name__ == "__main__":
    W.build(); N = int(sys.argv[1]) if len(sys.argv) > 1 else 24
    with mp.get_context("spawn").Pool(W.WORKERS) as pool:
        for how, name in (("both", "marker and red outline, first day"), ("both+", "marker and red outline, once it knows its own walk"), ("sign", "red outline only, no marker, first day"), ("sign+", "red outline only, once it knows its own walk"),
                          ("dim+", "red outline only, dim room"), ("marker+", "marker only"), ("blind+", "last look at the start of the straight way in, then steps and gyroscope")):
            R = pool.map(run, [(how, k) for k in range(N)], chunksize=1); S = [r for r in R if r["end"] == "sat"]
            E = np.abs([(r["x"], r["y"] + dock.PAD_X * math.sin(math.radians(r["a"])), r["a"]) for r in S]) if S else np.full((1, 3), np.nan)
            print(f"{name}: sat down {len(S)}/{N}; within 6.5 mm along and 6 mm across {((E[:, 0] <= 6.5) & (E[:, 1] <= 6)).sum()}, 10 mm across {((E[:, 0] <= 6.5) & (E[:, 1] <= 10)).sum()}\n"
                  f"     off along/across/turned: usual {np.median(E, 0).round(1).tolist()}, 9 in 10 {np.percentile(E, 90, 0).round(1).tolist()}, worst {E.max(0).round(1).tolist()}"
                  f"; usual time {np.median([r['t'] for r in S]):.0f} s, longest {max(r['t'] for r in S):.0f}; first try {sum(r['tries'] == 1 for r in S)}; falls {sum(r['up'] < .7 for r in R)}, worst {max(r['peak'] for r in R):.2f} A", flush=True)
            for r in R:
                if r["end"] != "sat" or abs(r["x"]) > 6.5 or abs(r["y"]) > 12: print("    ", {a: (b if isinstance(b, (str, int)) else round(float(b), 1)) for a, b in r.items()})
