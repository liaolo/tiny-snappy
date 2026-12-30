"""24 varied robots for each version and movement.   ../.venv/bin/python sim.py [version ...] -> prints; main table in results.json"""
import json
import multiprocessing as mp
import os
import subprocess
import sys

import mujoco
import numpy as np

from model import HERE, IX, JOINTS, SERVO_NOLOAD, SERVO_STALL_NM, build
from versions import CANDIDATES, locked

os.environ.setdefault("SPEED", "0.7")
from check_robust import ELECTRONICS_A, IDLE_A, NOLOAD_A, STALL_A, orders, robot  # noqa: E402

HOST = HERE.parent / "tests/build/host_test"
CLIPS = json.loads((HERE.parent / "motion/data/clips.json").read_text())["clips"]
MOVES = ["rise", "sit", "forward", "backward", "left", "right", "side_left", "side_right", "claws_up", "claws_down", "up_forward", "dance", "swing", "wave", "salute"]
LOOP = {c["name"]: c["loop"] for c in CLIPS}


def play(args):
    rows = [l.split() for l in subprocess.run([HOST, *args], capture_output=True, text=True, check=True).stdout.splitlines()]
    return np.array([[float(x) for x in r[2:]] for r in rows]), np.array([int(r[1]) for r in rows]), [r[0] for r in rows]


def begin(m, d, q0):
    d.qpos[:7] = [0, 0, 0.2, 1, 0, 0, 0]
    d.qpos[adr(m)] = d.ctrl[:] = q0
    mujoco.mj_forward(m, d)
    low = 9
    for g in range(m.ngeom):
        if m.geom_contype[g] and m.geom_bodyid[g] != 0:                   # the robot, not the ground (plane, ledge or ramp)
            if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                i = m.geom_dataid[g]
                v = m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i] + m.mesh_vertnum[i]]
                low = min(low, (d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)[:, 2].min())
            else:
                low = min(low, d.geom_xpos[g][2] - m.geom_rbound[g])
    d.qpos[2] -= low - 0.0005
    mujoco.mj_step(m, d, 250)


def free(m):
    return [m.actuator(i).name[:5] for i in range(m.nu)]


def adr(m):
    return [m.jnt_qposadr[m.joint(j + "_joint").id] for j in free(m)]


def one(job):
    lock, k, q, during = job
    if q is None:
        return None
    kg, strength, grip, trim = robot(k)
    stall = SERVO_STALL_NM * strength
    m = build(lock, mass=kg, stall=stall, grip=grip)
    d = mujoco.MjData(m)
    use = [IX[j] for j in free(m)]
    dof = [m.jnt_dofadr[m.joint(j + "_joint").id] for j in free(m)]
    q, trim = q[:, use], trim[use]
    begin(m, d, q[0] + trim)
    n = round(0.02 / m.opt.timestep)
    up, amps, share, pose, belly = [], [], [], [], []
    base = m.body("base_link").id
    for row in q:
        d.ctrl[:] = row + trim
        a, s, b = 0, 0, 0
        for _ in range(n):
            mujoco.mj_step(m, d)
            t = np.abs(d.actuator_force) / stall
            a += (IDLE_A + STALL_A * t + NOLOAD_A * np.minimum(np.abs(d.qvel[dof]) / SERVO_NOLOAD, 1)).sum() / n
            s = np.maximum(s, t)
        for c in range(d.ncon):
            g = d.contact[c].geom
            b |= 0 in [m.geom_type[x] for x in g] and base in [m.geom_bodyid[x] for x in g]
        w, x, y, z = d.qpos[3:7]
        up.append(1 - 2 * (x * x + y * y)), amps.append(a + ELECTRONICS_A), share.append(s), belly.append(b)
        pose.append([*d.qpos[:2], np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))])
    up, share, pose = np.array(up), np.array(share)[during], np.array(pose)
    amps = np.convolve(amps, np.ones(5) / 5, "same")[during]
    a, b = during[len(during) // 4], during[-1]
    T, h, yaw = (b - a) * 0.02, pose[a, 2], np.unwrap(pose[:, 2])
    step = pose[b, :2] - pose[a, :2]
    return dict(up=bool(up.min() > 0.7), peak=float(share.max()), hardest=float(share.mean(0).max()), amps=float(amps.mean()), amps_peak=float(amps.max()),
                belly=float(np.mean(np.array(belly)[during])), forward=float(step @ [np.cos(h), np.sin(h)] / T * 1000),
                left=float(step @ [-np.sin(h), np.cos(h)] / T * 1000), turn=float((yaw[b] - yaw[a]) / T), grams=float(sum(m.body_mass) * 1000 / kg))


def sequence(v, move):
    from arms import aim
    if v["legs"] == 2:
        import gait8
        return gait8.sequence(v, move)
    q, playing, _ = play(orders(dict(name=move, loop=LOOP[move])))
    if v["fixed"]:
        q = aim(q, v["free"], v["fixed"])
    return q, np.nonzero(playing == [c["name"] for c in CLIPS].index(move))[0]


def _seq(a):
    return sequence(*a)


def main(names, moves, robots, save):
    pairs = [(n, mv) for n in names for mv in moves]
    with mp.get_context("spawn").Pool(16) as pool:
        seqs = pool.map(_seq, [(CANDIDATES[n], mv) for n, mv in pairs], chunksize=1)
        jobs = [(locked(CANDIDATES[n]), k, q, dur) for (n, mv), (q, dur) in zip(pairs, seqs) for k in range(robots)]
        got = pool.map(one, jobs, chunksize=2)
    out = {}
    for i, (n, mv) in enumerate(pairs):
        r = got[i * robots:(i + 1) * robots]
        if r[0] is None:
            out.setdefault(n, {})[mv] = None
            continue
        o = out.setdefault(n, {})[mv] = dict(stayed_up=sum(x["up"] for x in r), of=robots, peak=round(r[0]["peak"], 2), hardest=round(r[0]["hardest"], 2),
                                            amps=round(r[0]["amps"], 1), amps_peak=round(r[0]["amps_peak"], 1), amps_worst=round(max(x["amps_peak"] for x in r), 1),
                                            forward=round(r[0]["forward"]), left=round(r[0]["left"]), turn=round(r[0]["turn"], 2), belly=round(r[0]["belly"], 2), grams=round(r[0]["grams"]))
        print(f"{n:14}{mv:11}", " ".join(f"{k}={x}" for k, x in o.items()), flush=True)
    if save:
        (HERE / "results.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    a = sys.argv[1:]
    main([x for x in a if x in CANDIDATES] or list(CANDIDATES), [x for x in a if x in MOVES] or MOVES, int(os.environ.get("ROBOTS", 24)), "save" in a)
