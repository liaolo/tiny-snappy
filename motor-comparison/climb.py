"""Ledges, ramps and rug edges with the recorded forward walk, 24 varied robots each; also how high the feet lift.
   ../.venv/bin/python climb.py [version]"""
import multiprocessing as mp
import sys

import mujoco
import numpy as np

from sim import SERVO_STALL_NM, adr, begin, build, free, play, robot
from model import IX
from versions import CANDIDATES, locked

FAR = 3.0


def box(x0, x1, top, soft=False, angle=0.0):
    """A slab from x0 to x1 (along the ramp when tilted about its near top edge), top surface at height `top` at x0."""
    a = np.radians(angle)
    h, t = (x1 - x0) / 2, 0.5                           # thick: feet sink through thin slabs in MuJoCo
    cx, cz = x0 + h * np.cos(a) + t * np.sin(a), top + h * np.sin(a) - t * np.cos(a)
    b = dict(size=f"{h} 1.5 {t}", pos=f"{cx} 0 {cz}", euler=f"0 {-a} 0", contype="1", conaffinity="1", condim="3")
    if soft:                                           # feet sink in a few mm
        b |= dict(solref="0.05 1", solimp="0.3 0.95 0.006", priority="1")
    return b


def world(kind, size, x):
    if kind == "flat":
        return [box(-1, FAR, 0)], x + .3
    if kind == "ledge":                                # up, 40 cm along, down again
        return [box(-1, FAR, 0), box(x, x + .4, size / 1000)], x + .4
    if kind == "up":
        return [box(-1, x, 0), box(x, x + 2, 0, angle=size)], x + .3
    if kind == "down":
        return [box(-1, x, 0), box(x, x + 2, 0, angle=-size)], x + .3
    return [box(-1, FAR, 0), box(x, x + 2, size / 1000, soft=True)], x


def go(job):
    name, kind, size, k, q = job
    lock = locked(CANDIDATES[name])
    kg, strength, grip, trim = robot(k)
    x0 = 0.19                                          # just ahead of the claws at the start
    ground, edge = world(kind, size, x0)
    m = build(lock, mass=kg, stall=SERVO_STALL_NM * strength, grip=grip, ground=ground)
    d = mujoco.MjData(m)
    use = [IX[j] for j in free(m)]
    qq = q[:, use] + trim[use]
    begin(m, d, qq[0])
    n = round(.02 / m.opt.timestep)
    up, done = 1, None
    for i, row in enumerate(qq):
        d.ctrl[:] = row
        mujoco.mj_step(m, d, n)
        w, x, y, z = d.qpos[3:7]
        up = min(up, 1 - 2 * (x * x + y * y))
        if up < .6:
            break
        if done is None and d.qpos[0] > edge + .2:     # the hindmost foot is past it too
            done = i * .02
            break
    return done is not None and up >= .6, done, float(d.qpos[0]), float(up)


def lift(name, q):
    """Highest point of each foot tip over the floor while it swings, flat floor, robot 0."""
    lock = locked(CANDIDATES[name])
    m = build(lock)
    d = mujoco.MjData(m)
    use = [IX[j] for j in free(m)]
    begin(m, d, q[0, use])
    n = round(.02 / m.opt.timestep)
    B = {}
    for g in range(m.ngeom):
        nm = m.body(m.geom_bodyid[g]).name
        if m.geom_contype[g] and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and ("calf" in nm or "palm" in nm or "finger" in nm or "shin" in nm or "tibia" in nm):
            j = m.geom_dataid[g]
            B.setdefault(nm, []).append((g, m.mesh_vert[m.mesh_vertadr[j]:m.mesh_vertadr[j] + m.mesh_vertnum[j]]))
    Z = {b: [] for b in B}
    for row in q[:, use]:
        d.ctrl[:] = row
        mujoco.mj_step(m, d, n)
        for b, gs in B.items():
            Z[b].append(min((d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)[:, 2].min() for g, v in gs))
    half = len(q) // 2
    print("foot lift mm (highest in the walk):", {b: round(max(z[half:]) * 1000, 1) for b, z in Z.items()})


if __name__ == "__main__":
    name = sys.argv[1] if len(sys.argv) > 1 else "22"
    q, _, _ = play(["stand", "forward:32"])
    if name != "22":
        from arms import aim
        q = aim(q, CANDIDATES[name]["free"], CANDIDATES[name]["fixed"])
    lift(name, q)
    T = [("flat", 0)] + [("ledge", h) for h in (2, 4, 6, 8, 10, 15)] + [("up", a) for a in (3, 5, 10, 15)] + [("down", a) for a in (5, 10, 15)] + [("rug", h) for h in (5, 10)]
    with mp.get_context("spawn").Pool(16) as p:
        R = p.map(go, [(name, k, s, i, q) for k, s in T for i in range(24)], chunksize=2)
    for i, (k, s) in enumerate(T):
        r = R[i * 24:i * 24 + 24]
        t = [x[1] for x in r if x[0]]
        print(f"{k:6}{s:3}  made it {sum(x[0] for x in r)}/24  fell {sum(x[3] < .6 for x in r)}  median time {np.median(t) if t else 0:.0f} s, stuck at x {np.median([x[2] for x in r if not x[0]] or [0]):.2f} m", flush=True)
