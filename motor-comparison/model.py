"""The robot for this comparison: Snappy's joints and contact shapes at 0.70 (as in motion/check_sim.py), with the weights and
the looks of the real 3D model's parts, and with some joints locked and their servos' weight taken out.
Reads a copy of the 3D model's meshes (MESHES) and the project's motion/ folder; changes neither."""
import base64
import json
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "motion"))
sys.dont_write_bytecode = True
from check_sim import MJCF  # noqa: E402
from config import JOINTS, SCALE, SERVO_NOLOAD, SERVO_STALL_NM  # noqa: E402

MESHES = Path(os.environ.get("MESHES", Path(__file__).resolve().parent / "part-data/built.json"))
IX = {j[:5]: i for i, j in enumerate(JOINTS)}
AS_PRINTED = 675.0                       # grams, the 3D model's own figure: printed parts are not solid
PLATE_Z = 66.4                           # mm: the 3D model's bottom plate is Snappy's base_link

LEG = {"hip": ("coxa", "yaw_servo", "lift_horn", "lift_pivot"), "thigh": ("tray", "lift_servo", "knee_servo", "nut_a", "nut_b", "lid"),
       "calf": ("calf", "knee_horn", "knee_pivot", "toe")}
ARM = {"shoulder": ("shoulder", "yaw_horn", "roll_servo"), "upper_arm": ("upper", "roll_horn", "elbow_horn", "elbow_pivot"),
       "forearm": ("tray", "elbow_servo", "wrist_servo", "nut_a", "nut_b", "lid"),
       "palm": ("palm", "wrist_horn", "wrist_pivot", "claw_servo", "claw_nut", "palm_lid", "palm_tip"),
       "finger": ("finger", "claw_horn", "claw_pivot", "finger_tip")}
SERVO_PART = {"M_J0": "yaw_servo", "M_J1": "lift_servo", "M_J2": "knee_servo", "F_J1": "roll_servo", "F_J2": "elbow_servo",
              "F_J3": "wrist_servo", "F_J4": "claw_servo"}


def servo_part(j):
    """'LM_J2' -> the 3D model's part name of the servo that turns it."""
    s, l, k = j[0].lower(), j[1], j[2:5]
    if l == "F":
        return f"arm_servo_{s}" if k == "_J0" else f"arm_{s}." + SERVO_PART["F" + k]
    return f"leg_{s}{l.lower()}." + SERVO_PART["M" + k]


def link_of(part):
    if "." not in part:
        return "base_link"
    limb, p = part.split(".")
    a = limb.split("_")[1].upper()
    table, pre = (ARM, a + "F") if limb.startswith("arm") else (LEG, a)
    return f"{pre}_{next(k for k, v in table.items() if p in v)}_link"


def load_parts():
    b = json.loads(MESHES.read_text())
    names = [x[0] for x in b["plan"]["bodies"] if x[1] is not None]
    parts = {}
    for n, x in zip(names, b["bodies"]):
        s = b["shapes"][x["shape"]]
        v = np.frombuffer(base64.b64decode(s["positions"]), "<f4").reshape(-1, 3).astype(float)
        t = np.frombuffer(base64.b64decode(s["indices"]), "<u4").reshape(-1, 3).astype(int)
        M = np.array(x["matrix"], float).reshape(4, 4).T
        v = v @ M[:3, :3].T + M[:3, 3]
        v = np.stack([-v[:, 1], v[:, 0], v[:, 2] - PLATE_Z], 1) / 1000      # its axes -> Snappy's, metres, from the plate
        parts[n] = dict(v=v, t=t, color=x["color"], g=x["grams"], printed=x["material"] in ("PETG", "TPU"))
    solid = sum(p["g"] for p in parts.values() if p["printed"])
    bought = sum(p["g"] for p in parts.values() if not p["printed"])
    for p in parts.values():
        p["g"] *= (AS_PRINTED - bought) / solid if p["printed"] else 1
    home = {j["name"]: j["value"] for j in b["joints"]}
    q = np.zeros(22)
    for j, i in IX.items():
        s, l, k = j[0].lower(), j[1].lower(), int(j[4])
        n = ([f"yaw_{s}f"] + [f"arm_{s}.{w}" for w in ("roll", "elbow", "wrist", "claw")])[k] if l == "f" else \
            (f"yaw_{s}{l}", f"leg_{s}{l}.lift", f"leg_{s}{l}.knee")[k]
        sign = -1 if s == "r" and k else 1                                  # as in the CAD agent's replay.py
        q[i] = np.radians(home[n]) * sign
    return parts, q


def rot(axis, a):
    q = np.zeros(4)
    mujoco.mju_axisAngle2Quat(q, np.asarray(axis, float), a)
    return q


def build(locked=(), mass=1.0, stall=SERVO_STALL_NM, grip=0.8, looks=False, size=(640, 540), ground=None):
    """locked: {joint like 'LF_J3': angle in rad}. Returns the model; its .joint names are the free ones."""
    locked = dict(locked)
    parts, q_home = _PARTS
    root = ET.parse(MJCF).getroot()
    root.find("compiler").set("meshdir", str(MJCF.parent))
    mul = lambda e, a, f: e.get(a) and e.set(a, " ".join(repr(float(x) * f) for x in e.get(a).split()))
    for e in root.iter():
        if e.tag == "mesh":
            mul(e, "scale", SCALE)
        elif e.tag in ("body", "geom", "site", "inertial", "joint", "freejoint", "camera", "light"):
            mul(e, "pos", SCALE), mul(e, "fromto", SCALE)
            if e.tag in ("geom", "site") and e.get("type") != "mesh":
                mul(e, "size", SCALE)
    servo = root.find("default/default[@class='hd1910']")
    servo.find("joint").attrib.update(damping=str(stall / SERVO_NOLOAD), armature="0.0001", frictionloss="0.008")
    servo.find("position").attrib.update(kp=str(stall / 0.09), kv="0.01", forcerange=f"{-stall} {stall}")
    for key in root.findall("keyframe"):
        root.remove(key)
    if root.find("worldbody/geom[@type='plane']") is None:
        ET.SubElement(root.find("worldbody"), "geom", name="ground", type="plane", size="5 5 0.1", friction="0.8 0.02 0.001", condim="3")
    # the real parts, by link, in each link's own frame
    gone = {servo_part(j) for j in locked}
    by = {}
    for n, p in parts.items():
        if n not in gone:
            by.setdefault(link_of(n), []).append(n)
    asset = root.find("asset")
    for body in root.iter("body"):
        name = body.get("name")
        if name not in by:
            continue
        P, R = _HOME[name]
        ms = []
        for n in by[name]:
            v = (parts[n]["v"] - P) @ R
            tm = trimesh.Trimesh(v, parts[n]["t"])
            tm.density = parts[n]["g"] / 1000 / tm.volume
            ms.append(tm.mass_properties)
            if looks:
                k = n.replace(".", "_")
                ET.SubElement(asset, "mesh", name="v_" + k, vertex=" ".join(f"{x:.6f}" for x in v.ravel()), face=" ".join(map(str, parts[n]["t"].ravel())),
                              smoothnormal="false", inertia="shell")
                rgb = [int(parts[n]["color"][i:i + 2], 16) / 255 for i in (1, 3, 5)]
                ET.SubElement(body, "geom", name="v_" + k, type="mesh", mesh="v_" + k, contype="0", conaffinity="0", group="1", mass="0",
                              rgba=" ".join(f"{c:.3f}" for c in rgb) + " 1", **({"material": "eye"} if n.startswith("eye") else {"material": "part"}))
        M = sum(m["mass"] for m in ms)
        com = sum(m["mass"] * np.array(m["center_mass"]) for m in ms) / M
        I = np.zeros((3, 3))
        for m in ms:
            r = np.array(m["center_mass"]) - com
            I += m["inertia"] + m["mass"] * (r @ r * np.eye(3) - np.outer(r, r))
        I += np.eye(3) * 1e-8
        el = body.find("inertial")
        el.attrib.clear()
        el.attrib.update(pos=" ".join(map(repr, com.tolist())), mass=repr(float(M * mass)),
                         fullinertia=" ".join(repr(float(x * mass)) for x in (I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2])))
        # a locked joint: the link is fixed to the one before it, at that angle
        for jn in body.findall("joint"):
            if jn.get("name")[:5] in locked:
                axis = [float(x) for x in jn.get("axis").split()]
                body.set("quat", " ".join(map(repr, rot(axis, locked[jn.get("name")[:5]]).tolist())))
                body.remove(jn)
    act = root.find("actuator")
    for a in list(act):
        if (a.get("joint") or "")[:5] in locked:
            act.remove(a)
    for tag in ("contact", "sensor", "tendon", "equality"):
        for sec in root.findall(tag):
            for a in list(sec):
                if (a.get("joint") or a.get("actuator") or "")[:5] in locked:
                    sec.remove(a)
    if looks:
        for g in root.iter("geom"):
            if not (g.get("name") or "").startswith("v_") and g.get("type") != "plane":
                g.set("group", "3")
        look(root, asset, size)
    if ground:                                        # boxes to climb instead of the flat floor, which moves out of the way
        w = root.find("worldbody")
        for g in w.findall("geom[@type='plane']"):
            g.set("pos", "0 0 -3")
        for b in ground:
            ET.SubElement(w, "geom", type="box", **b)
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    if not looks:
        m.geom_friction[:, 0] = grip
    return m


def look(root, asset, size):
    ET.SubElement(asset, "material", name="part", specular="0.25", shininess="0.35", reflectance="0")
    ET.SubElement(asset, "material", name="eye", specular="0", emission="1")
    ET.SubElement(asset, "material", name="floor", rgba="1 1 0.985 1", specular="0", shininess="0", reflectance="0.0")
    ET.SubElement(asset, "texture", type="skybox", builtin="flat", rgb1="0.95 0.95 0.94", rgb2="0.95 0.95 0.94", width="32", height="32")
    for l in list(root.iter("light")):
        for b in root.iter("body"):
            if l in list(b):
                b.remove(l)
        if l in list(root.find("worldbody")):
            root.find("worldbody").remove(l)
    w = root.find("worldbody")
    w.find("geom[@type='plane']").set("material", "floor")
    w.find("geom[@type='plane']").set("size", "40 40 0.1")
    v = root.find("visual")
    if v is None:
        v = ET.SubElement(root, "visual")
    for c in list(v):
        v.remove(c)
    ET.SubElement(v, "global", offwidth=str(size[0]), offheight=str(size[1]))
    ET.SubElement(v, "quality", shadowsize="8192", offsamples="8")
    ET.SubElement(v, "headlight", ambient="0.50 0.50 0.50", diffuse="0.32 0.32 0.32", specular="0.05 0.05 0.05")
    ET.SubElement(v, "map", znear="0.01", zfar="30", shadowclip="0.6", shadowscale="0.6")
    ET.SubElement(w, "light", name="key", directional="true", pos="0.1 -0.1 1.2", dir="-0.12 0.10 -1", diffuse="0.30 0.30 0.30", specular="0.2 0.2 0.2", castshadow="true")


def _home():
    """Where each link's frame is with every joint at the 3D model's own angles."""
    r = ET.parse(MJCF if MJCF.exists() else Path(__file__).resolve().parent / "part-data/crab_hd1910-frames.xml").getroot()          # the small file has the same frames
    r.find("compiler").set("meshdir", str(MJCF.parent))
    m = mujoco.MjModel.from_xml_string(ET.tostring(r, encoding="unicode"))
    d = mujoco.MjData(m)
    for j, q in zip(JOINTS, _PARTS[1]):
        d.qpos[m.jnt_qposadr[m.joint(j).id]] = q
    mujoco.mj_forward(m, d)
    b0 = m.body("base_link").id
    P0, R0 = d.xpos[b0].copy(), d.xmat[b0].reshape(3, 3).copy()
    return {m.body(i).name: ((R0.T @ (d.xpos[i] - P0)) * SCALE, R0.T @ d.xmat[i].reshape(3, 3)) for i in range(1, m.nbody)}


_PARTS = load_parts()
_HOME = _home()
