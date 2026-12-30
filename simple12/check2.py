"""The second draft, every movement, on 24 varied robots: falls, speed, current with 0.5 A for the boards, foot lift, and the smallest gap between parts.
   GEO=draft2 ../.venv/bin/python check2.py moves [main|other|thirsty] [grams] | gaps [main|other|thirsty] | balance [main|other|thirsty]"""
import json
import multiprocessing as mp
import sys

from draft2 import *

N = 24
A = sys.argv[1:] + [None] * 3
G = json.loads((HERE / "gaits-draft2.json").read_text())
SET = A[1] or "main"          # main: feet lift about 6 mm; other: higher steps forward, and the quicker turn that slides its feet; thirsty: tuned for the thirstier servos
KEYS = dict(main=("2.3", "2.3", "2.3"), other=("2.3 foot10", "2.3", "2.3 foot1"), thirsty=("2.5", "2.3", "2.3"))[SET]
F, B, T = (G[f"{mv} high 522 2 {k} hip-26 -141"] for mv, k in zip(("forward", "backward", "turn"), KEYS))
S = dict(mid=-26, rear=25, lift=28, arm=-75)                       # as drawn, but middle hips 1 degree back and claws 8 degrees higher: at 67 they graze the floor
SIT = 85.0
L, R, CL, CR = 8, 9, 10, 11


def moves():
    up = SIT - S["lift"]
    Z = S | dict(arm=-110)                                             # claws off the floor while the body is low
    sit = stand(Z); sit[4:8] = SIT
    both = lambda a, b=-10: {L: a, R: a, CL: b, CR: b}
    M = {"forward": walk(F, (1, 1), 8), "backward": walk(B, (-1, -1), 8), "turn left": walk(T, (-1, 1), 8), "turn right": walk(T, (1, -1), 8)}
    M["stand up"] = keys(Z, [(1, {6: up, 7: up}), (1, {}), (.4, {})], sit)
    M["sit down"] = keys(Z, [(1, {4: up, 5: up}), (1, {4: up, 5: up, 6: up, 7: up}), (.4, {4: up, 5: up, 6: up, 7: up})])
    M["stand"] = keys(S, [(5, {})])
    M["claws up"] = keys(S, [(1.4, both(-175)), (1, both(-175)), (1.4, {})])
    M["wave left"] = keys(S, [(1.2, {L: -170})] + [(.4, {L: -130}), (.4, {L: -178})] * 4 + [(1.2, {})])
    M["wave right"] = keys(S, [(1.2, {R: -170})] + [(.4, {R: -130}), (.4, {R: -178})] * 4 + [(1.2, {})])
    M["pinch"] = keys(S, [(.6, both(-90))] + [(.5, both(-90, -60)), (.5, both(-90, 0))] * 4 + [(.6, {})])
    # claws up, crouch, walk, last step on the spot, straighten rear then middle legs with all feet down, hips back, claws down
    for n, g, side in (("start-stop", F, (1, 1)), ("start-turn", T, (1, -1))):
        w, s, W = stand(g), stand(S), walk(g, side, 6)[0]
        s[8:10] = g["arm"]
        m = round(50 / g["hz"])
        u = (np.arange(1, m + 1) / m)[:, None]
        W[-m:] += (w - W[-m:]) * u * u * (3 - 2 * u)
        r1, r2 = w.copy(), w.copy()
        r1[6:8], r2[4:8] = s[6:8], s[4:8]
        go = lambda a, b, sec: a + (b - a) * (lambda v: v * v * (3 - 2 * v))(np.linspace(0, 1, round(sec * 50) + 1)[1:, None])
        q = np.vstack([keys(S, [(1.4, {L: g["arm"], R: g["arm"]})])[0], go(s, w, 1), W, go(w, r1, 1), go(r1, r2, 1), go(r2, s, 1), keys(S, [(1.4, {})], s)[0]])
        d = np.ones(len(q), bool); d[:15] = False
        M[n] = limit(q, g | dict(hipRate=400, liftRate=400)), d
    return M


def one(a):
    name, (q, d), k, kw = a
    r = run(q, d, k, keep=True, **kw)
    g = {"forward": F, "backward": B, "turn left": T, "turn right": T}.get(name)
    r["foot"] = steps(r, g["hz"]).min() if g else None
    r["end"] = r["share"][4:8].max()
    r["frames"] = r["model"] = r["amps"] = None
    return r


def table(pool, M, **kw):
    got = pool.map(one, [(n, m, k, kw) for n, m in M.items() for k in range(N)], chunksize=3)
    print(f"{'':11}{'upright':>8}{'mean':>6}{'peak':>6}{'worst':>7}{'speed (range)':>25}{'foot lift, least':>18}{'on belly':>9}{'claw on floor':>14}{'lift load: usual, worst':>25}")
    for i, n in enumerate(M):
        r = got[i * N:(i + 1) * N]
        unit = "deg/s" if n.startswith("turn") else "mm/s" if n.endswith("ward") else ""
        v = [x["turn" if unit == "deg/s" else "forward"] for x in r]
        w = [x["rms"][4:8].max() for x in r]
        print(f"{n:11}{sum(x['up'] > .7 for x in r):>5}/{N}{np.mean([x['mean'] for x in r]) + BOARD_A:6.2f}{np.mean([x['peak'] for x in r]) + BOARD_A:6.2f}{max(x['peak'] for x in r) + BOARD_A:7.2f}"
              + (f"{np.mean(v):.0f} ({min(v):.0f} to {max(v):.0f}) {unit}" if unit else "").rjust(25)
              + (f"{np.mean([x['foot'] for x in r]):.1f}, {min(x['foot'] for x in r):.1f} mm" if unit else "").rjust(18)
              + f"{max(x['belly'] for x in r):9.2f}{max(x['claw'] for x in r):14.2f}{np.mean(w):18.2f}{max(w):7.2f}   level {min(x['up'] for x in r):.2f}", flush=True)


def gap(a):
    import gaps
    n, (q, d), k = a
    r = run(q, d, k, keep=True)
    q2 = gaps.angles(r["model"], r["frames"])
    best = {}
    for i in range(0, len(q2), 3 if n.endswith("ward") or n.startswith("turn") else 4):
        if i > 260:
            break
        for p, v in gaps.least(q2[i]).items():
            best[p] = min(best.get(p, (99,)), (v, i))
    return n, k, best


if __name__ == "__main__":
    M = moves()
    with mp.get_context("spawn").Pool(16) as pool:
        if A[0] == "moves":
            g = float(A[2]) if A[2] else None
            print(f"\n{SET} walks, {g or 522.3:.0f} g, centre of mass 2.5 mm forward (drawing), a servo {STALL_A} A stalled and {NOLOAD_A} A when fast. Amps include {BOARD_A} for the boards.")
            table(pool, M, grams=g)
        if A[0] == "gaps":
            robots = [0, 2, 9, 12, 21]
            print(f"\n{SET} walks: smallest gap between parts in the simulated positions of {len(robots)} varied robots (servo sag and trims of about 2 degrees included), mm")
            got = pool.map(gap, [(n, m, k) for n, m in M.items() for k in robots], chunksize=1)
            for n in M:
                all_ = {}
                for x, k, b in got:
                    if x == n:
                        for p, (v, i) in b.items():
                            all_[p] = min(all_.get(p, 99), v)
                for s in ("left", "right"):
                    z = sorted((v, " - ".join(p)) for p, v in all_.items() if s in p[0] + p[1])[:4]
                    print(f"{n:11}{s:6}", "; ".join(f"{v:.1f} {p}" for v, p in z), flush=True)
        if A[0] == "balance":
            print(f"\n{SET} walks at other balances (mm; every robot exactly there): falls of {N}, usual and worst peak A with the boards, speed")
            W = {n: M[n] for n in ("forward", "backward", "turn left", "turn right", "stand up")}
            for x, y in [(x, 0) for x in (-25, -20, -15, -12, -9, -6, -3, 0, 2.5, 5, 7.5, 10, 12.5, 15, 20)] + [(2.5, y) for y in (-12, -8, -4, 4, 8, 12)]:
                got = pool.map(one, [("", m, k, dict(com_x=x, com_y=y, exact=True)) for m in W.values() for k in range(N)], chunksize=3)
                row = []
                for i, n in enumerate(W):
                    r = got[i * N:(i + 1) * N]
                    v = np.mean([z["turn" if "turn" in n else "forward"] for z in r])
                    row.append(f"{n} {sum(z['up'] < .7 for z in r)} falls {np.mean([z['peak'] for z in r]) + BOARD_A:.1f}/{max(z['peak'] for z in r) + BOARD_A:.1f} A {v:.0f}")
                print(f"{x:5} forward {y:4} left | " + " | ".join(row), flush=True)
