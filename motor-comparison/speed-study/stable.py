"""Which sprint is more stable? Wobble, sideways pushes, edges and supplies, on robots no search has seen (600 to 631), newest prepared weight.  python stable.py"""
import json
import os
os.environ.setdefault("DESIGN", "next-model-2026-12-31-f"); os.environ["OMP_NUM_THREADS"] = "1"
from concurrent.futures import ProcessPoolExecutor

import mujoco
import numpy as np

import race
import sprint

KS = range(600, 632); real = mujoco.mj_step; push = dict(Ns=0.0, t=3.0, side=1, on=False)


def stepped(m, d):
    if push["on"]:
        b = m.body("base").id; d.xfrc_applied[b, 1] = push["side"] * push["Ns"] / .05 if push["t"] <= d.time < push["t"] + .05 else 0.0
    real(m, d)


mujoco.mj_step = stepped


def job(a):
    p, k, power, o = a; o = dict(o); Ns = o.pop("push", 0); push.update(on=Ns > 0, Ns=Ns, side=1 if k % 2 else -1, t=2.5 + (k % 8) * .11); rec = []
    r = sprint.run(np.array(p), k, power, secs=8.0, record=rec, lag=40, **o); q = np.array(rec)
    w, x, y, z = q[:, 3:7].T; roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))); pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))); s = slice(min(115, len(q) - 2), None)
    r["roll"], r["pitch"] = np.ptp(np.percentile(roll[s], [2, 98])), np.ptp(np.percentile(pitch[s], [2, 98])); r["tip"] = float(max(np.abs(roll).max(), np.abs(pitch).max())); return r


if __name__ == "__main__":
    W = dict(today=(list(race.fast.bot.G12["walk"]) + [1, 0, 0], {})) | {n: (race.saved(f)[0], race.saved(f)[2]) for n, f in (("sprint", "L3"), ("fast sprint", "L36"))}; out = {}
    C = {"flat, 3 A": ("3A", {}), "flat, 3.6 A": ("3.6A", {}), "flat, 5 A": ("5A", {}), "3 mm edge": ("3.6A", dict(edge=3)), "5 mm edge": ("3.6A", dict(edge=5)), "8 mm edge": ("3.6A", dict(edge=8)), "slippery .4": ("3.6A", dict(grip=.4))}
    C |= {f"push {n} N s": ("3.6A", dict(push=n)) for n in (.2, .4, .6)} | {"soft toes": ("3.6A", dict(toe=(30, .3))), "draws 1.5x, 3.6 A": ("3.6A", dict(hungry=1.5))}
    with ProcessPoolExecutor(8) as pool:
        for c, (pw, o) in C.items():
            for n, (p, e) in W.items():
                R = list(pool.map(job, [(p, k, pw, e | o) for k in KS])); g = lambda f: np.array([r[f] for r in R], float); up = g("up"); ok = up > .7
                v = out[f"{c} | {n}"] = dict(fell=int((~ok).sum()), v=float(np.median(g("v"))), v_worst=float(g("v").min()), roll=float(np.median(g("roll"))), pitch=float(np.median(g("pitch"))), tip=float(np.median(g("tip"))), tip_max=float(g("tip").max()), turned=float(np.median(g("drift"))), bounce=float(np.median(g("bounce"))), peak=float(np.median(g("peak"))), peak_max=float(g("peak").max()), low_v=float(g("low_v").min()), rub=int((g("rub") > 0).sum()))
                print(f"{c:20} {n:12} fell {v['fell']:2}/{len(KS)} speed {v['v']:4.0f}, slowest {v['v_worst']:4.0f} mm/s | wobble roll {v['roll']:4.1f} pitch {v['pitch']:4.1f} tip {v['tip']:4.1f}/{v['tip_max']:4.1f} deg | off course {v['turned']:4.1f} deg bounce {v['bounce']:4.1f} mm | A {v['peak']:.1f}/{v['peak_max']:.1f} low {v['low_v']:.1f} V rub {v['rub']}", flush=True)
    json.dump(out, open("stable.json", "w"), indent=1)
