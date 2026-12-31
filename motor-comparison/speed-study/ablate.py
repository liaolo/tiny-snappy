"""What each software helper does to a walk: python ablate.py NAME. 100 practice robots (100 to 199), project's simulation."""
import json, os, sys
os.environ["GENTLE"] = "1"
import numpy as np
import flow
g = json.load(open(flow.fast.HERE / f"peak-{sys.argv[1]}.json"))["gait"]; first = None
SPRINT = (("as found", {}), ("smoothing .3", {20: .3}), ("smoothing .6", {20: .6}), ("shared limit 1200", {21: 1200}), ("shared limit 900", {21: 900}), ("guard at 3", {22: 3}), ("guard at 2.6", {22: 2.6}), ("guard at 2.3", {22: 2.3}), ("guard at 2", {22: 2.0}))
for n, change in SPRINT if "L3" in sys.argv[1] else (("as found", {}), ("no smoothing", {20: 0}), ("no shared speed limit", {21: 0}), ("no guard", {22: 0}), ("none of them", {20: 0, 21: 0, 22: 0}), ("smoothing .6", {20: .6}), ("shared limit 500", {21: 500}), ("guard at 1.6", {22: 1.6}), ("guard at 1.4", {22: 1.4})):
    x = list(g)
    for i, v in change.items(): x[i] = v
    R = [flow.steady("project", k, "forward", 2, x) for k in range(100, 200)]; p = np.array([r["peak"] for r in R]); v = np.array([r["v"] for r in R]); first = p if first is None else first
    print(f"{n:22} {np.median(v):.2f} mm/s | peak usual {np.median(p):.3f}, 95% {np.quantile(p, .95):.3f}, worst {p.max():.3f}, over 3 A {(p > 3).sum()} | robots whose peak changed {(np.abs(p - first) > 1e-6).sum()} | pace {np.mean([r['pace'] for r in R]):.3f}", flush=True)
