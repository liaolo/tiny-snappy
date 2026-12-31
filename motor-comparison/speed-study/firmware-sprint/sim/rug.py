"""How high the feet get, and whether it gets over a rug's edge or a cable, with the firmware's own movement code. Simulation only.
../../../.venv/bin/python rug.py table | cross | search ...      env: SPEED, STYLE, WORKERS as in walk.py. Edges and cables are taken as rigid, sharp and fixed."""
import json
import math
import multiprocessing as mp
import os
import sys
import time

import numpy as np

import walk as W

C, D, mujoco = W.C, W.D, W.mujoco
AT = 100.0                                                 # where the obstacle begins, mm ahead of the robot's middle at the start
WALKS = ("forward", "backward", "left", "right")
_old = D.obstacle


def obstacle(kind):
    """edge H [A]: the floor is H mm higher from there on, a square step. cable H [A]: a round bar H mm thick lying across. A: slanted by so many degrees. behind: at its back."""
    if not kind or kind.split()[0] not in ("edge", "cable"): return _old(kind)
    back = -1 if "behind" in kind else 1
    w = kind.replace("behind", "").split(); h, a = float(w[1]) / 1000, math.radians(float(w[2])) if len(w) > 2 else 0.0
    e = f'euler="0 0 {a if back > 0 else a + math.pi:.5f}"'
    if w[0] == "edge":
        n = 0.6
        x, y = back * (AT / 1000 + n * math.cos(a)), back * n * math.sin(a)
        return "", f'<geom name="edge" type="box" size="{n} 1.5 {h / 2}" pos="{x:.5f} {y:.5f} {h / 2}" {e} contype="0" conaffinity="1"/>'
    return "", f'<geom name="edge" type="capsule" size="{h / 2} 1.2" pos="{back * AT / 1000:.5f} 0 {h / 2}" euler="{math.pi / 2:.5f} 0 0" contype="0" conaffinity="1"/>' if not a else \
        f'<geom name="edge" type="capsule" size="{h / 2}" fromto="{AT / 1000 * back - math.sin(a):.5f} {math.cos(a):.5f} {h / 2} {AT / 1000 * back + math.sin(a):.5f} {-math.cos(a):.5f} {h / 2}" contype="0" conaffinity="1"/>'


D.obstacle = obstacle


def trial(name, o):
    """option gait: numbers to try in place of the high-step walk"""
    o = dict(o); x = o.pop("gait", None)
    if x is not None: put(1, name, x)
    return o


def feet(r):
    return r.d.geom_xpos[r.ids].copy() * 1000


def walk(a):
    """walk, robot, options -> falls, peak and mean A while it walks steadily (and with start and stop), speed, foot lift: the least foot's usual top of a step."""
    name, k, o = a; o = trial(name, o)
    D.use(""); r = W.Robot(k, **o); r.log = True
    r.ids = [r.m.geom(f"leg_{l}_toe").id for l in ("lm", "rm", "lr", "rr")]
    r.play(name)
    while not r.is_(name) and r.t < 20: r.tick()
    p0 = r.pose[-1]; r.told(0, 0, p0[2])
    if name in WALKS[:2]: r.hold(1, p0[2])
    s, Z = len(r.amps), []
    hz = gait(o.get("style", W.STYLE), name)[0] * o.get("speed", W.SPEED); n = round(50 / hz)
    for i in range(max(round(6.5 * 50), 6 * n)):
        r.tick(); Z.append(feet(r)[:, 2])
        if i == 2 * n: q0, t0 = r.pose[-1], r.t
    q1, t1 = r.pose[-1], r.t; steady = r.amps[s:]
    r.stop(); r.wait()
    Z = np.array(Z[2 * n:]); Z = Z[len(Z) % n:]
    top = np.median(Z.reshape(-1, n, 4).max(1), 0) - np.percentile(Z, 20, 0)
    h = math.radians((q0[2] + q1[2]) / 2); dx, dy, T = q1[0] - q0[0], q1[1] - q0[1], t1 - t0
    turn = (q1[2] - q0[2]) / T
    v = {"forward": dx * math.cos(h) + dy * math.sin(h), "backward": -dx * math.cos(h) - dy * math.sin(h)}.get(name, 0) / T
    if name in WALKS[2:]: v = turn if name == "left" else -turn
    return dict(up=r.up, peak=max(steady), all=max(r.amps[s:]), mean=float(np.mean(steady)), over=float(np.mean(np.array(steady) > 3)), v=v, side=(-dx * math.sin(h) + dy * math.cos(h)) / T, lift=top.min(), lifts=top.tolist(), touch=r.touch)


def cross(a):
    """Walks at the obstacle until its middle is 110 mm past it (all feet over), at most `most` seconds. The gyroscope holds the heading."""
    kind, name, k, o = a
    o = trial(name, o); most = o.pop("most", 40 if o.get("style", W.STYLE) else 25)
    D.AHEAD = AT                                           # (use() keeps the models it made by kind and place)
    D.use(kind + (" behind" if name == "backward" else "")); r = W.Robot(k, **o); r.log = True
    r.play(name)
    while not r.is_(name) and r.t < 20: r.tick()
    p0 = r.pose[-1]; r.told(0, 0, p0[2]); r.hold(1, p0[2]); s, t0 = len(r.amps), r.t
    way = -1 if name == "backward" else 1
    while r.t - t0 < most and r.up > .5:
        r.tick()
        if way * r.pose[-1][0] > AT + 110: break
    return dict(up=r.up, over=way * r.pose[-1][0] > AT + 110, t=r.t - t0, peak=max(r.amps[s:]), mean=float(np.mean(r.amps[s:])), x=way * r.pose[-1][0], y=abs(r.pose[-1][1]), hot=float(np.sum(np.array(r.amps[s:]) > 3)) * .02, touch=r.touch)


FIELDS = "hz mid rear reach lift height duty hipRate liftRate arm rearLift rearHeight speed behind lean round across".split()
IX = dict(forward=0, backward=1, left=2, right=2)


def gait(style, name):
    b = (W.ct.c_float * 17)(); W.lib().get_gait(style, IX[name], b); return np.array(b)


def put(style, name, x):
    W.lib().set_gait(style, IX[name], (W.ct.c_float * 17)(*map(float, [*x, .5][:17])))


def line(name, r, turn):
    t = {}
    for x in r:
        for p in x["touch"]: t[p] = t.get(p, 0) + 1
    v = [x["v"] for x in r]
    return (f"{name:9} falls {sum(x['up'] < .7 for x in r)}/{len(r)}  speed {np.mean(v):5.1f} ({min(v):.0f} to {max(v):.0f}) {'deg/s' if turn else 'mm/s'}  least foot lifts usual {np.mean([x['lift'] for x in r]):4.1f} worst {min(x['lift'] for x in r):4.1f} mm  "
            f"peak A usual {np.mean([x['peak'] for x in r]):.2f} worst {max(x['peak'] for x in r):.2f} (with start and stop {np.mean([x['all'] for x in r]):.2f}/{max(x['all'] for x in r):.2f})  mean {np.mean([x['mean'] for x in r]):.2f}  over 3 A {sum(x['peak'] > 3 for x in r)} robots, {np.mean([x['over'] for x in r]):.2%} of the time  touching: " + (", ".join(f"{p} in {n}" for p, n in t.items()) or "toes only"))


if __name__ == "__main__":
    W.build(); mode = sys.argv[1]
    print(f"{C.GRAMS:.1f} g with 25 g of wires, balance {C.COM[0]:.2f} mm forward claws down; speed {W.SPEED:.0%}, set {W.STYLE}", flush=True)
    t0 = time.time()
    with mp.get_context("spawn").Pool(W.WORKERS) as pool:
        if mode == "table":
            K = range(24)
            got = pool.map(walk, [(n, k, {}) for n in WALKS for k in K], chunksize=2)
            for i, n in enumerate(WALKS): print(line(n, got[i * 24:i * 24 + 24], i > 1), flush=True)
        if mode == "unseen":                               # robots, floors and servos that no walk was tuned on or chosen by.  unseen WALKS [gait.json]
            F = int(os.environ.get("FROM", 72)); o0 = dict(style=W.STYLE) | (dict(gait=json.load(open(sys.argv[3]))["gait"]) if len(sys.argv) > 3 else {})
            for name in sys.argv[2].split(","):
                for what, o in ((f"robots {F}-{F + 47}", {}), ("grip x 0.6", dict(grip=.6)), ("grip x 1.4", dict(grip=1.4)), ("servos x 0.85", dict(strength=.85)), ("servos x 1.15", dict(strength=1.15))):
                    print(f"{what:14}" + line(name, pool.map(walk, [(name, k, o0 | o) for k in (range(F, F + 48) if not o else range(F, F + 24))], chunksize=1), name in WALKS[2:]), flush=True)
                if name in WALKS[2:]: continue
                for kind in ("edge 3", "edge 4", "edge 5", "edge 4 25", "cable 3", "cable 5", "cable 5 25"):
                    r = pool.map(cross, [(kind, name, k, o0) for k in range(F, F + 24)], chunksize=1)
                    print(f"  {kind:12} over it {sum(x['over'] for x in r)}/24, falls {sum(x['up'] < .7 for x in r)}, time {np.median([x['t'] for x in r]):.0f} s, peak {np.mean([x['peak'] for x in r]):.2f}/{max(x['peak'] for x in r):.2f} A, over 3 A in {sum(x['peak'] > 3 for x in r)}, for {np.median([x['hot'] for x in r]):.2f}/{max(x['hot'] for x in r):.2f} s of the way", flush=True)
        if mode == "cross":
            for name in sys.argv[2].split(","):
                for kind in sys.argv[3].split(","):
                    r = pool.map(cross, [(kind, name, k, {}) for k in range(24)], chunksize=1)
                    print(f"{name:9}{kind:12} over it {sum(x['over'] for x in r)}/24, falls {sum(x['up'] < .7 for x in r)}, time {np.median([x['t'] for x in r]):.0f} s, peak {np.mean([x['peak'] for x in r]):.2f}/{max(x['peak'] for x in r):.2f} A", flush=True)
    print(f"({time.time() - t0:.0f} s)")
