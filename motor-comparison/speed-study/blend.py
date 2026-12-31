"""Between the 3 A walk and the 2.7 A walk: the whole way from sitting, 200 practice robots (100 to 199, 300 to 399), project's simulation, which is the stricter one."""
import json, os
os.environ["GENTLE"] = "1"
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import flow, judge
G = {n: np.array(json.loads((flow.fast.HERE / f"peak-{n}.json").read_text())["gait"]) for n in ("h30a", "h27a", "h27b", "h31a")}
if __name__ == "__main__":
    K = [*range(100, 200), *range(300, 400)]; out = {}
    with ProcessPoolExecutor(5) as pool:
        for a, b, t in (("h30a", "h27b", 0), ("h30a", "h27b", .15), ("h30a", "h27b", .3), ("h30a", "h27b", .5), ("h31a", "h27b", 0), ("h31a", "h27b", .25), ("h31a", "h30a", .5)):
            g = (G[a] * (1 - t) + G[b] * t).tolist(); R = list(pool.map(judge.job, [("project", k, "forward", 2, g, 1.0, dict(sit=True, far=700)) for k in K], chunksize=5)); p = np.array([r["peak"] for r in R]); v = np.array([r["v"] for r in R]); li = np.array([r["lift"] for r in R])
            print(f"{a} to {b} {t}: {np.median(v):.1f} mm/s, slowest {v.min():.1f} | peak usual {np.median(p):.2f}, 95% {np.quantile(p, .95):.2f}, worst {np.sort(p)[-4:].round(2).tolist()}, over 3: {(p > 3).sum()} | clearance {np.median(li):.1f}/{li.min():.1f}", flush=True)
            (flow.fast.HERE / f"peak-{a}-{b}-{int(t * 100)}.json").write_text(json.dumps(dict(gait=g))) if t else None
