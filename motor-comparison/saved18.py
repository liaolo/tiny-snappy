"""The saved 18-motor 3D model (version 1798477698-24e0) in the simulation: its own meshes, weights and joints, in place of the
22-motor meshes that model.py reads. Import it before sim.py, or run it to compare it with the 3D model's own figures."""
import json
import os

import mujoco
import numpy as np

import base64
from pathlib import Path

import model
from model import IX, PLATE_Z, SCALE

SAVED = Path(os.environ.get("SAVED18", Path(__file__).resolve().parent / "part-data/b18.json"))
PRINTED, WIRES = 202.5, 18.0             # grams: the 3D model's own figure for the printed parts; wires, solder and glue (12 to 18, not in it)
SOLID = ("plate", "coxa", "shoulder", "forearm", "toe", "palm_tip", "finger_tip")    # printed at 100 %
ARM = {"shoulder": ("shoulder", "yaw_horn", "roll_servo"),
       # one solid part from the elbow to the palm. Its first two links need a part each, or model.py leaves their joints free
       "upper_arm": ("roll_horn",), "forearm": ("claw_nut",), "palm": ("forearm", "claw_servo", "palm_lid", "palm_tip", "palm_grip"),
       "finger": ("finger", "claw_horn", "claw_pivot", "finger_tip", "finger_grip")}
LEG = dict(model.LEG, calf=model.LEG["calf"] + ("toe_grip",))
FIXED = {"LF_J2": -25, "LF_J3": -40, "RF_J2": 25, "RF_J3": 40}


def load():
    b = json.loads(SAVED.read_text())
    names = [x[0] for x in b["plan"]["bodies"] if x[1] is not None]
    parts = {}
    for n, x in zip(names, b["bodies"]):
        s = b["shapes"][x["shape"]]
        v = np.frombuffer(base64.b64decode(s["positions"]), "<f4").reshape(-1, 3).astype(float)
        t = np.frombuffer(base64.b64decode(s["indices"]), "<u4").reshape(-1, 3).astype(int)
        M = np.array(x["matrix"], float).reshape(4, 4).T
        v = v @ M[:3, :3].T + M[:3, 3]
        parts[n] = dict(v=np.stack([-v[:, 1], v[:, 0], v[:, 2] - PLATE_Z], 1) / 1000, t=t, color=x["color"], g=x["grams"], printed=x["material"] in ("ABS", "Hot glue"))
    parts = {n: p for n, p in parts.items() if p["g"] > 0}
    full = lambda n: n.split(".")[-1] in SOLID
    a = sum(p["g"] for n, p in parts.items() if p["printed"] and full(n))
    c = sum(p["g"] for n, p in parts.items() if p["printed"] and not full(n))
    for n, p in parts.items():
        if p["printed"] and not full(n):
            p["g"] *= (PRINTED - a) / c
    lo, hi = np.array([-.03, -.03, .012]), np.array([.03, .03, .022])         # the wires, as a block between the servo boards
    box = np.array([[(lo, hi)[i >> k & 1][k] for k in range(3)] for i in range(8)])
    import trimesh
    h = trimesh.convex.convex_hull(box)
    parts["wires"] = dict(v=np.array(h.vertices), t=np.array(h.faces), color="#888888", g=WIRES, printed=False)
    home = {j["name"]: j["value"] for j in b["joints"]}
    q = np.zeros(22)
    for j, i in IX.items():
        s, l, k = j[0].lower(), j[1].lower(), int(j[4])
        if j in FIXED:
            q[i] = np.radians(FIXED[j])
            continue
        n = {0: f"yaw_{s}f", 1: f"arm_{s}.roll", 4: f"arm_{s}.claw"}[k] if l == "f" else (f"yaw_{s}{l}", f"leg_{s}{l}.lift", f"leg_{s}{l}.knee")[k]
        q[i] = np.radians(home[n]) * (-1 if s == "r" and k else 1)
    return parts, q, b


model.ARM, model.LEG = ARM, LEG
P, Q, RAW = load()
model._PARTS = (P, Q)
model._HOME = model._home()
MASS = sum(p["g"] for p in P.values())
model.servo_part = lambda j: "none"      # there is no elbow and no wrist servo to take out

if __name__ == "__main__":
    m = model.build({j: np.radians(a) for j, a in FIXED.items()})
    d = mujoco.MjData(m)
    for j, i in IX.items():
        if j not in FIXED:
            d.qpos[m.jnt_qposadr[m.joint(j + "_joint").id]] = Q[i]
    mujoco.mj_forward(m, d)
    b0 = m.body("base_link").id
    R, p0 = d.xmat[b0].reshape(3, 3), d.xpos[b0]
    print([m.body(i).name + f" {m.body_mass[i] * 1000:.1f}" for i in range(1, m.nbody)])
    c = R.T @ (d.subtree_com[b0] - p0) * 1000
    print(f"mass {m.body_mass.sum() * 1000:.1f} g; centre of mass {c[0]:.1f} mm forward, {c[1]:.1f} left, {c[2] + PLATE_Z:.1f} above the floor")
    worst = 0
    for j in RAW["joints"]:                      # each joint's axis: 3D model against simulation, mm and degrees
        o, a = (np.array(x, float) for x in j["axis"])
        o, a = np.array([-o[1], o[0], o[2] - PLATE_Z]), np.array([-a[1], a[0], a[2]])
        n = j["name"]
        s = n.split(".")[0][-1].upper() if n.startswith("arm") else None
        k = f"{n[4:].upper()}_J0" if n.startswith("yaw") else f"{s}F_J{dict(roll=1, claw=4)[n.split('.')[1]]}" if s else \
            f"{n[4:6].upper()}_J{dict(lift=1, knee=2)[n.split('.')[1]]}"
        i = m.joint(k + "_joint").id
        w, x = R.T @ d.xaxis[i], (R.T @ (d.xanchor[i] - p0)) * 1000
        off = np.linalg.norm(np.cross(x - o, a))
        ang = np.degrees(np.arccos(min(1, abs(w @ a))))
        worst = max(worst, off)
        lim = np.degrees(m.jnt_range[i])
        print(f"  {k}: axis {off:.2f} mm, {ang:.2f} deg apart; 3D model's range {j['limits']}, now {j['value']}")
    print(f"axes at most {worst:.2f} mm apart")
