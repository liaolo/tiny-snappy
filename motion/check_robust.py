"""Every movement on 24 varied robots, at the CAD's weight and at a heavier one: does it stay up, how hard do the servos
work, and about how much current do they draw? Estimates all: nothing here was measured on a robot.

    .venv/bin/python motion/check_robust.py [clip ...]     -> motion/data/robust_report.json (all clips only)
    MASSES=0.674,0.7  ROBOTS=24  SPEED=0.7  SPREAD_MASS=0.85,1.2  SEED=1000 (another set of robots)
"mix" is one long routine that changes from movement to movement without waiting.
"""
import json
import multiprocessing as mp
import os
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from check_sim import HOST, lowest, small_model  # noqa: E402
from config import JOINTS, SERVO_NOLOAD, SERVO_STALL_NM  # noqa: E402

os.environ.setdefault("SPEED", "0.7")                    # the firmware's default pace
MASSES = [float(x) for x in os.environ.get("MASSES", "0.674,0.7").split(",")]
ROBOTS = int(os.environ.get("ROBOTS", 24))
LIGHT, HEAVY = (float(x) for x in os.environ.get("SPREAD_MASS", "0.85,1.2").split(","))
# Amps at 5 V: one MG90S standing free, turning free, stalled (listings), and all the electronics together
IDLE_A, NOLOAD_A, STALL_A, ELECTRONICS_A = 0.010, 0.12, 0.75, 0.5
CLIPS = json.loads((HERE / "data/clips.json").read_text())["clips"]


MIX = ["stand", "forward:3", "left:2", "backward:2", "right:2.5", "side_left:2", "side_right:2.3", "salute:2", "claws_up", "dance:4", "up_forward:4",
       "swing:3", "dance:2", "wave", "up_forward:3", "forward:3", "claws_up:3", "stand", "sit"]


def orders(c):
    if c["name"] == "mix":
        return MIX
    return ["stand", f"{c['name']}:8" if c["loop"] else c["name"], "stop", "stand", "sit"]


def robot(k):
    """Robot 0 is as designed; the others differ in weight, servo strength, floor and trims (2 degrees out)."""
    r = np.random.default_rng(int(os.environ.get("SEED", 1000)) + k)
    if k == 0:
        return 1.0, 1.0, 0.8, np.zeros(22)
    return r.uniform(LIGHT, HEAVY), r.uniform(0.7, 1.15), r.uniform(0.5, 1.0), r.normal(0, np.radians(2), 22)


def one(job):
    ci, mass, k, q, playing = job
    kg, strength, grip, trim = robot(k)
    stall = SERVO_STALL_NM * strength
    m = small_model(mass=mass * kg, stall=stall)
    m.geom_friction[:, 0] = grip
    d = mujoco.MjData(m)
    adr, act = [m.jnt_qposadr[m.joint(j).id] for j in JOINTS], [m.actuator(j).id for j in JOINTS]
    dof = [m.jnt_dofadr[m.joint(j).id] for j in JOINTS]
    base = next(j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE)
    a0 = m.jnt_qposadr[base]
    d.qpos[a0:a0 + 7] = [0, 0, 0.2, 1, 0, 0, 0]
    d.qpos[adr] = d.ctrl[act] = q[0] + trim
    mujoco.mj_forward(m, d)
    d.qpos[a0 + 2] -= min(lowest(m, d, g) for g in range(m.ngeom)
                          if m.geom_contype[g] and m.geom_type[g] != mujoco.mjtGeom.mjGEOM_PLANE) - 0.0005
    n = round(0.02 / m.opt.timestep)
    mujoco.mj_step(m, d, nstep=25 * n)
    up, amps, share, height = [], [], [], []
    for row in q:
        d.ctrl[act] = row + trim
        a = s = 0
        for _ in range(n):
            mujoco.mj_step(m, d)
            t = np.abs(d.actuator_force[act]) / stall
            a += (IDLE_A + STALL_A * t + NOLOAD_A * np.minimum(np.abs(d.qvel[dof]) / SERVO_NOLOAD, 1)).sum() / n
            s = np.maximum(s, t)
        x, y = d.qpos[a0 + 4:a0 + 6]
        up.append(1 - 2 * (x * x + y * y)), amps.append(a + ELECTRONICS_A), share.append(s), height.append(d.qpos[a0 + 2])
    up, amps, share = np.array(up), np.array(amps), np.array(share)
    during = np.nonzero(playing == ci)[0] if ci >= 0 else np.arange(len(q))
    a = np.convolve(amps, np.ones(5) / 5, "same")[during]          # 0.1 s
    s = share[during]
    top = int(s.mean(0).argmax())
    k0 = during[0]
    return dict(up=bool(up.min() > 0.7), fell_at=None if up.min() > 0.7 else round((int((up <= 0.7).argmax()) - int(k0)) * 0.02, 1),
                lowest=float(up.min()), peak=float(s.max()), hardest=JOINTS[top][:5], hardest_mean=float(s[:, top].mean()),
                amps=float(a.mean()), amps_peak=float(a.max()), amps_all=float(np.convolve(amps, np.ones(5) / 5, "same").max()),
                kg=mass * kg, strength=strength, grip=grip)


def main(only):
    todo, plays = [c for c in CLIPS + [dict(name="mix")] if c["name"] != "get_up" and (not only or c["name"] in only)], {}
    for c in todo:
        rows = [l.split() for l in subprocess.run([HOST, *orders(c)], capture_output=True, text=True, check=True).stdout.splitlines()]
        plays[c["name"]] = np.array([[float(x) for x in r[2:]] for r in rows]), np.array([int(r[1]) for r in rows])
    index = {c["name"]: i for i, c in enumerate(CLIPS)} | {"mix": -1}
    jobs = [(index[c["name"]], mass, k, *plays[c["name"]]) for c in todo for mass in MASSES for k in range(ROBOTS)]
    with mp.get_context("spawn").Pool(int(os.environ.get("CORES", max(1, mp.cpu_count() - 3)))) as pool:
        got = pool.map(one, jobs, chunksize=1)
    report = {}
    for c in todo:
        for mass in MASSES:
            r = [g for g, j in zip(got, jobs) if j[0] == index[c["name"]] and j[1] == mass]
            report.setdefault(c["name"], {})[f"{mass * 1000:.0f} g"] = e = dict(
                stayed_up=sum(x["up"] for x in r), of=len(r), as_designed=r[0]["up"],
                peak_torque_share=round(r[0]["peak"], 2), hardest_joint=r[0]["hardest"], its_mean_share=round(r[0]["hardest_mean"], 2),
                amps_mean=round(r[0]["amps"], 1), amps_peak=round(r[0]["amps_peak"], 1), amps_peak_worst_robot=round(max(x["amps_peak"] for x in r), 1),
                fell=[(round(x["kg"], 2), round(x["strength"], 2), round(x["grip"], 2), x["fell_at"]) for x in r if not x["up"]])
            print(f"{c['name']:11}{mass:.3f}", {k: v for k, v in e.items()}, flush=True)
    if not only:
        (HERE / "data/robust_report.json").write_text(json.dumps(report, indent=1))


if __name__ == "__main__":
    main(sys.argv[1:])
