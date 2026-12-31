"""The same judgement on 100 more robots nobody has used (400 to 499): standing up, crouch, 1 m or 8 s of turning.  python judge100.py walk=forward NAME ...  (DESIGN, GRAMS, BALANCE as in retest.py)"""
import json, os, sys
os.environ.setdefault("GENTLE", "1")
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import flow, judge
if __name__ == "__main__":
    A = dict(a.split("=") for a in sys.argv[1:] if "=" in a); walk = A.get("walk", "forward")
    with ProcessPoolExecutor(int(A.get("workers", 1))) as pool:
        for n in [a for a in sys.argv[1:] if "=" not in a]:
            f = flow.fast.HERE / f"peak-{n}.json"; g, st = (json.loads(f.read_text())["gait"], 2) if f.exists() else (flow.table(dict(usual=0, sprint=3, quick=2)[n], "left" if walk == "turn" else walk).tolist(), dict(usual=0, sprint=3, quick=2)[n])
            for sim in flow.SIMS:
                R = list(pool.map(judge.job, [(sim, k, ("left", "right")[k % 2] if walk == "turn" else walk, st, g, float(A.get("speed", 1)), dict(sit=True) | ({} if walk == "turn" else dict(far=1000))) for k in range(int(A.get("first", 400)), int(A.get("first", 400)) + 100)], chunksize=5)); q = lambda m: np.array([r[m] for r in R], float); p = q("peak"); v = q("turn" if walk == "turn" else "v"); t = np.sort(p)[-5:]
                print(f"{n} {walk} {sim:7} 100 more unseen: speed {np.median(v):.1f}, slowest {v.min():.1f} | peak usual {np.median(p):.2f}, 95 of 100 under {np.quantile(p, .95):.2f}, worst {p.max():.2f} A, over 3.0: {(p > 3).sum()}, five highest {t.round(2).tolist()} | clearance {np.median(q('lift')):.1f}/{q('lift').min():.1f} mm | fell {(q('up') < .7).sum()}", flush=True)
