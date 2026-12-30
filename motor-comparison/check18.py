"""The 18-motor robot with its own movements, played by the firmware's own player: 24 varied robots at each weight and floor grip.
   ../.venv/bin/python check18.py [move ...]     GRAMS=580,620,660 GRIPS=0.4,0.6,0.9 PACE=0.7      (run ../tests/run.sh first)
   SAVED=1: the saved 18-motor 3D model's own shapes, weights and joints (saved18.py), 638 g, grip 0.4 and 0.6"""
import json
import multiprocessing as mp
import os
import sys

import numpy as np

os.environ["SPEED"] = os.environ.get("PACE", "0.7")
SAVED = os.environ.get("SAVED") == "1"
if SAVED:
    import saved18
import sim
from model import HERE, IX

sim.HOST = HERE.parent / "tests/build/host_test_one"
D = json.loads((HERE.parent / "motion/data/clips18.json").read_text())
COLS = [IX[j[:5]] for j in D["joints"]]
E, W = (np.radians(D["fixed_deg"][k]) for k in ("elbow", "wrist"))
LOCK = {"LF_J2": E, "LF_J3": W, "RF_J2": -E, "RF_J3": -W}
NAMES = [c["name"] for c in D["clips"]]
LOOP = {c["name"]: c["loop"] for c in D["clips"]}
MOVES = [m for m in NAMES if m not in ("get_up", "rest_down", "rest_up")] + ["rest", "mix"]
BASE = saved18.MASS if SAVED else 621.0


def full(q):
    out = np.zeros((len(q), 22))
    out[:, COLS] = q
    for j, a in LOCK.items():
        out[:, IX[j]] = a
    return out


def sequence(m, secs=8):
    if m == "rest":
        q, _, who = sim.play(["stand", "rest", "stand"])
        return full(q), np.arange(who.index("rest"), len(q))
    if m == "mix":
        from check_robust import MIX
        q, *_ = sim.play(MIX)
        return full(q), np.arange(len(q))
    q, playing, _ = sim.play(["stand", f"{m}:{secs}" if LOOP[m] else m, "stop", "stand", "sit"])
    return full(q), np.nonzero(playing == NAMES.index(m))[0]


def go(a):
    k, q, during, grip, grams = a
    r0 = sim.robot
    sim.robot = lambda n: (r0(n)[0] * grams / BASE, r0(n)[1], grip, r0(n)[3])
    try:
        return sim.one((LOCK, k, q, during))
    finally:
        sim.robot = r0


KEY = dict(forward="forward", backward="forward", left="turn", right="turn", side_left="left", side_right="left", up_forward="forward")
if __name__ == "__main__":
    moves = sys.argv[1:] or MOVES
    S = {m: sequence(m) for m in moves}
    F = lambda k, d: [float(x) for x in os.environ.get(k, d).split(",")]
    with mp.get_context("spawn").Pool(16) as p:
        for grams in F("GRAMS", "638" if SAVED else "580,620,660"):
            for grip in F("GRIPS", "0.4,0.6" if SAVED else "0.4,0.6,0.9"):
                R = p.map(go, [(k, *S[m], grip, grams) for m in moves for k in range(24)], chunksize=3)
                by = {m: R[i * 24:i * 24 + 24] for i, m in enumerate(moves)}
                fell = {m: sum(not r["up"] for r in v) for m, v in by.items() if any(not r["up"] for r in v)}
                print(f"\n{grams:.0f} g, grip {grip}: falls {sum(fell.values())} of {len(R)} {fell or ''}", flush=True)
                for m, v in by.items():
                    s = [r[KEY[m]] for r in v] if m in KEY else None
                    sp = "" if not s else f"{np.median(s):7.2f} rad/s (weakest {min(map(abs, s)):.2f})" if KEY[m] == "turn" else f"{np.median(s):5.0f} mm/s (weakest {min(map(abs, s)):.0f})"
                    print(f"  {m:11}{sp:30} servos {np.median([r['amps'] for r in v]) - .5:.1f} A mean, {np.median([r['amps_peak'] for r in v]) - .5:.1f} peak, {max(r['amps_peak'] for r in v) - .5:.1f} worst robot; hardest servo {np.median([r['hardest'] for r in v]):.2f}")
