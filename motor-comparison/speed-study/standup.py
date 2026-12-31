"""Ways to stand up and sit down, tried as plain poses in both simulations before one of them goes into the firmware copy.  python standup.py"""
from concurrent.futures import ProcessPoolExecutor
import numpy as np
import flow
S = np.array([-26, -26, 25, 25, 28, 28, 28, 28, -72, -72, 0, 0.0]); KS = range(200, 224)
def pose(m, r, arm=-160, hm=-26, hr=25): return np.array([hm, hm, hr, hr, m, m, r, r, arm, arm, 0, 0.0])
def ways():
    W = {}
    def hops(m, r, legs, up=8, T=.16):
        out = []; q = pose(m, r)
        for l in legs: p = q.copy(); p[4 + l] = min(80, p[4 + l] + up); out += [(p, T), (q.copy(), T)]
        return out
    def stages(rm, mids, rears, T=.8, last=True, after=(0, 1)):
        out = [(pose(60, rm), .5)]; m0 = 60
        for m in mids: out += [(pose(m, rm), T * (m0 - m) / 16), *hops(m, rm, (0, 1))]; m0 = m
        r0 = 60
        for r in rears: out += [(pose(m0, r), T * max(8, r0 - r) / 16), *hops(m0, r, (2, 3) + after)]; r0 = r
        return out + ([(pose(28, 28), .3)])
    def with_(seq, **kw):
        out = []
        for q, T in seq:
            q = q.copy()
            for n, v in kw.items(): q[dict(arm=slice(8, 10), hm=slice(0, 2), hr=slice(2, 4))[n]] = v
            out.append((q, T))
        return out
    base = lambda T=.8, after=(): stages(78, (28,), (28,), T=T, after=after)
    W["A as before, no last relief"] = base()
    W["A slow"] = base(1.6)
    W["A quick"] = base(.4)
    W["A arms straight up"] = with_(base(), arm=-180)
    W["A arms 120"] = with_(base(), arm=-120)
    W["A rear hips 40"] = with_(base(), hr=40)
    W["A rear hips 5"] = with_(base(), hr=5)
    W["A rear hips -10"] = with_(base(), hr=-10)
    W["A middle hips -15"] = with_(base(), hm=-15)
    return W
def job(a):
    sim, k, name = a; q = pose(60, 60); r = flow.SIMS[sim](k, q); A = []; L = []; seq = ways()[name]
    for _ in range(15): r.tick(q)
    A0 = []
    if isinstance(seq, tuple):
        _, T, hz, amp = seq
        for i in range(round((T + .5) * 50)):
            t = i * .02; u = min(1, t / T); lift = 60 - 32 * u * u * (3 - 2 * u); s = amp * np.sin(2 * np.pi * hz * t) * min(1, 4 * u, 4 * (1 - u)); p = pose(lift, lift); p[:4] += [amp * min(1, 4 * u, 4 * (1 - u)) + s, amp * min(1, 4 * u, 4 * (1 - u)) - s, s, -s]; p[:2] = np.clip(p[:2], -26, 0); A.append(r.tick(p)); L.append(r.load.copy())
    else:
        for to, T in seq:
            fr = q.copy()
            for i in range(round(T * 50)): u = (i + 1) / (T * 50); q = fr + (to - fr) * u * u * (3 - 2 * u); A.append(r.tick(q)); L.append(r.load.copy())
    n = len(A); fr = pose(28, 28) if isinstance(seq, tuple) else q; to = S
    if name != "hips out, step back":
        for i in range(70): u = (i + 1) / 70; A0.append(r.tick(fr + (to - fr) * u * u * (3 - 2 * u)))
    for i in range(25): A0.append(r.tick(to if name != "hips out, step back" else fr))
    return max(A), max(A0), float(np.max(L)), r.pose()[4], float((np.array(A + A0) > 3).sum() * .02), A0[-1]
if __name__ == "__main__":
    with ProcessPoolExecutor(3) as pool:
        for n in ways():
            for sim in flow.SIMS: R = np.array(list(pool.map(job, [(sim, k, n) for k in KS]))); print(f"{n:24} {sim:7} rising {np.median(R[:, 0]):.2f}/{R[:, 0].max():.2f} A, arms down {np.median(R[:, 1]):.2f}/{R[:, 1].max():.2f}, motor load worst {R[:, 2].max() * 100:.0f}%, over 3 A up to {R[:, 4].max():.1f} s, height {np.median(R[:, 3]):.0f}, lowest {R[:, 3].min():.0f} mm, standing still {np.median(R[:, 5]):.2f}/{R[:, 5].max():.2f} A", flush=True)
