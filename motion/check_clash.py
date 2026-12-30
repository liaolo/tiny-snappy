"""Do neighbouring limbs touch in any movement? The tiny limbs are chunkier than Snappy's (a 9 g servo is long along its
shaft), so Snappy's own clearances don't carry over. Limbs are boxes of the tiny CAD's outside sizes on the scaled
skeleton; the angles are the firmware player's own, changes of posture included.

    .venv/bin/python motion/check_clash.py       -> motion/data/clash_report.json (gaps in mm; negative = overlap)
"""
import itertools
import json
import sys
from pathlib import Path

import fcl
import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from check_sim import HOST, small_model  # noqa: E402,F401
from config import JOINTS  # noqa: E402

import subprocess  # noqa: E402

W, H = 36, 17.5                   # a limb with two servos in it: across its joint (yokes included), and deep
# per joint: boxes along the link that joint turns: (from mm, to mm, across the joint axis mm, deep mm)
LEG = {"J1": [(-6, 41, W, H)], "J2": [(-6, 32, W, 14), (32, 68, 10, 12)]}
ARM = {"J2": [(-6, 41, W, H)], "J3": [(-6, 24, W, H), (24, 74, 16, 16)], "J4": [(0, 50, 16, 12)]}


def gap_meter():
    """A function: 22 joint angles -> (the smallest gap between two limbs in mm, which)."""
    m = small_model()
    d = mujoco.MjData(m)
    adr = [m.jnt_qposadr[m.joint(j).id] for j in JOINTS]
    d.qpos[3] = 1
    d.qpos[adr] = json.loads((HERE / "raw/robot.json").read_text())["home"]
    mujoco.mj_forward(m, d)
    foot = {}
    for g in range(m.ngeom):
        name = m.body(m.geom_bodyid[g]).name
        if m.geom_contype[g] and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and "calf" in name:
            foot[name[:2]] = m.geom_pos[g].copy()
    parts = []
    for side in "LR":
        for limb, spec in (("M", LEG), ("R", LEG), ("F", ARM)):
            for j, boxes in spec.items():
                jid = m.joint(f"{side}{limb}_{j}_joint").id
                body = m.jnt_bodyid[jid]
                nxt = [b for b in range(m.nbody) if m.body_parentid[b] == body]
                along = m.body_pos[nxt[0]] if nxt else foot.get(side + limb)
                if along is None:                        # the finger lies along the palm when shut
                    along = np.array([0, 0, 0]) + m.body_pos[body]
                x = along / np.linalg.norm(along)
                y = m.jnt_axis[jid]
                x = x - y * (x @ y)
                x /= np.linalg.norm(x)
                R = np.stack([x, y, np.cross(x, y)], 1)
                # Snappy's link frames sit at one side of the limb; the limb's middle is in the plane of its yaw axis (a
                # leg) or of its roll axis (an arm)
                root = m.joint(f"{side}{limb}_{'J1' if limb == 'F' else 'J0'}_joint").id
                off = (d.xanchor[root] - d.xpos[body]) @ (d.xmat[body].reshape(3, 3) @ y) * 1000 if j != "J4" else 0.0
                for a, b, w, h in boxes:
                    parts.append((side + limb, f"{side}{limb}_{j}", body, R, x * (a + b) / 2 + y * off, fcl.Box(b - a, w, h)))
    pairs = [(p, q) for p, q in itertools.combinations(parts, 2) if p[0] != q[0]]

    def gap(q):
        d.qpos[:3], d.qpos[3:7], d.qpos[adr] = 0, [1, 0, 0, 0], q
        mujoco.mj_kinematics(m, d)
        T = {}
        for p in parts:
            B = d.xmat[p[2]].reshape(3, 3)
            T[id(p)] = fcl.CollisionObject(p[5], fcl.Transform(B @ p[3], d.xpos[p[2]] * 1000 + B @ p[4]))
        best = (999.0, "")
        for p, r in pairs:
            a, b = T[id(p)], T[id(r)]
            if np.linalg.norm(a.getTranslation() - b.getTranslation()) > 100:
                continue
            res = fcl.DistanceResult()
            v = fcl.distance(a, b, fcl.DistanceRequest(), res)
            if v <= 0:
                c = fcl.CollisionResult()
                fcl.collide(a, b, fcl.CollisionRequest(num_max_contacts=10, enable_contact=True), c)
                v = -max([k.penetration_depth for k in c.contacts], default=0)
            best = min(best, (float(v), f"{p[1]} / {r[1]}"))
        return best
    return gap


def main():
    gap = gap_meter()
    clips = json.loads((HERE / "data/clips.json").read_text())["clips"]
    report = {"standing": gap(np.array(json.loads((HERE / "data/clips.json").read_text())["poses"]["STANDING"]))}
    for c in clips:
        orders = [f"{c['name']}:4" if c["loop"] else c["name"]]
        if c["posture"][0] != "ANY" and c["name"] not in ("rise",):
            orders = ["stand", *orders]
        rows = [l.split() for l in subprocess.run([HOST, *orders], capture_output=True, text=True).stdout.splitlines()]
        rows = [r for r in rows if r[0] == c["name"]]
        report[c["name"]] = min(gap(np.array(r[2:], float)) for r in rows[::2])
    for k, v in report.items():
        print(f"{k:11s} {v[0]:6.1f} mm  {v[1]}")
    (HERE / "data/clash_report.json").write_text(json.dumps({k: dict(gap_mm=round(v[0], 1), between=v[1]) for k, v in report.items()}, indent=1))


if __name__ == "__main__":
    main()
