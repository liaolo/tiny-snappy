"""Does the small robot stay up and go where Snappy goes? The firmware's own player (tests/host_test) drives Snappy's
MuJoCo model shrunk to SCALE, at the small robot's weight, with 9 g servos for joints. No feedback: what the servos are
told is all they get, as on the robot. Friction, weight and servo strength are estimates, so this is a guide.

    .venv/bin/python motion/check_sim.py [clip ...]        -> motion/data/sim_report.json
"""
import json
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from config import JOINTS, MASS_KG, SCALE, SERVO_NOLOAD, SERVO_STALL_NM  # noqa: E402

MJCF = HERE.parent / ".work/snappy/robots/crab-hd1910-hang/out/mjcf/crab_hd1910.xml"
HOST = HERE.parent / "tests/build/host_test"


def small_model(scale=SCALE, mass=MASS_KG, stall=SERVO_STALL_NM):
    root = ET.parse(MJCF).getroot()
    root.find("compiler").set("meshdir", str(MJCF.parent))
    k = mass / sum(float(i.get("mass")) for i in root.iter("inertial"))
    mul = lambda e, a, f: e.get(a) and e.set(a, " ".join(repr(float(x) * f) for x in e.get(a).split()))
    for e in root.iter():
        if e.tag == "mesh":
            mul(e, "scale", scale)
        elif e.tag in ("body", "geom", "site", "inertial", "joint", "freejoint", "camera", "light"):
            mul(e, "pos", scale)
            mul(e, "fromto", scale)
            if e.tag in ("geom", "site") and e.get("type") != "mesh":
                mul(e, "size", scale)
        if e.tag == "inertial":
            mul(e, "mass", k)
            mul(e, "diaginertia", k * scale ** 2)
            mul(e, "fullinertia", k * scale ** 2)
    servo = root.find("default/default[@class='hd1910']")
    # a hobby servo: full torque a few degrees off its target, falling to none at its no-load speed
    servo.find("joint").attrib.update(damping=str(stall / SERVO_NOLOAD), armature="0.0001", frictionloss="0.008")
    servo.find("position").attrib.update(kp=str(stall / 0.09), kv="0.01", forcerange=f"{-stall} {stall}")
    for key in root.findall("keyframe"):
        root.remove(key)
    if root.find("worldbody/geom[@type='plane']") is None:
        ET.SubElement(root.find("worldbody"), "geom", type="plane", size="5 5 0.1", friction="0.8 0.02 0.001", condim="3")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def run(m, orders):
    lines = subprocess.run([HOST, *orders], capture_output=True, text=True, check=True).stdout.split("\n")[:-1]
    rows = [l.split() for l in lines]
    q = np.array([[float(x) for x in r[2:]] for r in rows])
    d = mujoco.MjData(m)
    adr = [m.jnt_qposadr[m.joint(j).id] for j in JOINTS]
    act = [m.actuator(j).id for j in JOINTS]
    base = next(j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE)
    a0 = m.jnt_qposadr[base]
    mujoco.mj_resetData(m, d)
    d.qpos[a0:a0 + 7] = [0, 0, 0.2, 1, 0, 0, 0]
    d.qpos[adr] = q[0]
    mujoco.mj_forward(m, d)
    low = min(lowest(m, d, g) for g in range(m.ngeom) if m.geom_contype[g] and m.geom_type[g] != mujoco.mjtGeom.mjGEOM_PLANE)
    d.qpos[a0 + 2] -= low - 0.0005
    d.ctrl[act] = q[0]
    n = round(0.02 / m.opt.timestep)
    mujoco.mj_step(m, d, nstep=25 * n)
    out, dt = [], m.opt.timestep
    for r in q:
        d.ctrl[act] = r
        air = 0
        for _ in range(n):
            mujoco.mj_step(m, d)
            air += d.ncon == 0
        w, x, y, z = d.qpos[a0 + 3:a0 + 7]
        lag = np.abs(d.qpos[adr] - r).max()
        out.append([*d.qpos[a0:a0 + 3], 1 - 2 * (x * x + y * y), np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
                    lag, np.abs(d.actuator_force[act]).max(), air * dt])
    return [r[0] for r in rows], [int(r[1]) for r in rows], np.array(out)


def lowest(m, d, g):
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
        i = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i] + m.mesh_vertnum[i]]
        return (d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)[:, 2].min()
    return d.geom_xpos[g][2] - m.geom_rbound[g]


def main(only):
    m = small_model()
    clips = json.loads((HERE / "data/clips.json").read_text())["clips"]
    print(f"{sum(m.body_mass):.2f} kg")
    report = {}
    for c in clips:
        name = c["name"]
        if name in ("rise", "sit", "get_up") or (only and name not in only):
            continue
        orders = ["stand", f"{name}:9" if c["loop"] else name, "stop", "sit"]
        who, playing, o = run(m, orders)
        who, playing = np.array(who), np.array(playing)
        ix = [x["name"] for x in clips].index(name)
        k = np.nonzero(playing == ix)[0]
        if not len(k):
            continue
        up = o[:, 3]
        r = dict(stayed_up=bool(up.min() > 0.7),
                 lowest_up_axis=round(float(up.min()), 2), worst_lag_deg=round(float(np.degrees(o[k, 5].max()))),
                 peak_torque_share=round(float(o[k, 6].max() / SERVO_STALL_NM), 2),
                 share_at_full_torque=round(float((o[k, 6] > 0.98 * SERVO_STALL_NM).mean()), 2))
        if c["loop"]:
            a, b = k[len(k) // 4], k[-1]
            T = (b - a) * 0.02
            yaw = np.unwrap(o[:, 4])
            step = o[b, :2] - o[a, :2]
            h = o[a, 4]
            r.update(forward_mm_s=round(float(step @ [np.cos(h), np.sin(h)]) / T * 1000), left_mm_s=round(float(step @ [-np.sin(h), np.cos(h)]) / T * 1000),
                     turn_rad_s=round(float((yaw[b] - yaw[a]) / T), 2))
        else:
            r["highest_base_mm"] = round(float(o[k, 2].max()) * 1000)
            r["off_the_ground_s"] = round(float(o[k, 7].sum()), 2)
        report[name] = r
        print(name, r, flush=True)
    speed = os.environ.get("SPEED", "1.0")
    if not only:
        (HERE / f"data/sim_report_speed_{speed}.json").write_text(json.dumps(report, indent=1))


if __name__ == "__main__":
    main(sys.argv[1:])
