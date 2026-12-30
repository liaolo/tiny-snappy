"""The CAD agent's second look draft of the 12-servo robot, every part of it: its shapes, places, printed weights and joint axes (draft2.json,
exported 29 December 2026). Use it instead of robot12: the same movements and the same measuring, on this body.
com_x: centre of mass of the whole robot, claws down, mm in front of the body's middle (the drawing: 2.5); com_y the same to the left."""
import base64
import json

import robot12
from robot12 import *

DRAFT = json.loads((HERE / "draft2.json").read_text())
MIDDLE_Y, WIRES_G, KNEE = -10.0, 25.0, -141.0                     # the drawing's y of the middle; wires and screws, not in the drawing
HOME = np.array([-27, -27, 25, 25, 28, 28, 28, 28, -67, -67, 0, 0.0])
CLAWS_UP = (-180.0, -160.0)                                       # where the arms are held while it walks
robot12.SIGN = SIGN = np.array([1, -1, 1, -1, 1, 1, 1, 1, 1, -1, 1, 1.0])
robot12.GEO = GEO = "draft2"
robot12.MID_LO = MID_LO = float(robot12.os.environ.get("MID_LO", -26))       # the drawing allows 30; the claw arm is 1.8 mm away there, 3.5 at 26
MID_HI, REAR_LO, REAR_HI = 14, -15, 45
LO[:] = [MID_LO, MID_LO, -15, -15, -10, -10, -10, -10, -180, -180, -90, -90]
HI[:] = [14, 14, 45, 45, 85, 85, 85, 85, -20, -20, 0, 0]
CADNAME = ["yaw_lm", "yaw_rm", "yaw_lr", "yaw_rr"] + [f"leg_{l}.lift" for l in ("lm", "rm", "lr", "rr")] + ["arm_l.roll", "arm_r.roll", "arm_l.claw", "arm_r.claw"]


def link_of(part):
    limb, _, p = part.partition(".")
    if limb.startswith("leg_"):
        return limb[4:].upper() + ("_hip_link" if p in ("coxa", "yaw_servo", "lift_horn") else "_thigh_link")
    if limb.startswith("arm_") and p not in ("shoulder", "roll_servo"):
        return limb[4].upper() + ("F_finger_link" if p in ("finger", "claw_horn", "finger_tip") else "F_forearm_link")
    return "base_link"


def parts():
    """name -> (vertices in mm, triangles, grams, colour): x forward, y left, z up from the floor, 0 at the middle of the body."""
    out = {}
    for b in DRAFT["bodies"]:
        s = DRAFT["shapes"][b["shape"]]
        v = np.frombuffer(base64.b64decode(s["positions"]), "<f4").reshape(-1, 3).astype(float)
        t = np.frombuffer(base64.b64decode(s["indices"]), "<u4").reshape(-1, 3).astype(int)
        A = np.array(b["matrix"], float).reshape(4, 4).T
        v = v @ A[:3, :3].T + A[:3, 3]
        out[b["id"].split("#")[1]] = (np.stack([MIDDLE_Y - v[:, 1], v[:, 0], v[:, 2]], 1), t, b["grams"], b["color"])
    return out


PARTS = parts()
AXES = {}
for j in DRAFT["joints"]:
    if j["name"] in CADNAME:
        o, a = np.array(j["axis"][0]), np.array(j["axis"][1])
        AXES[JOINTS[CADNAME.index(j["name"])]] = (np.array([MIDDLE_Y - o[1], o[0], o[2]]), np.array([-a[1], a[0], a[2]]), j["value"])
CHILD = {j: {"J0": j[:2] + "_hip_link", "J1": j[:2] + "_thigh_link" if j[1] != "F" else j[:2] + "_forearm_link", "J4": j[:2] + "_finger_link"}[j[3:]] for j in JOINTS}
FLOOR = ("toe", "limb", "coxa", "yaw_servo", "forearm", "finger", "palm_tip", "finger_tip", "plate")          # what can touch the floor


def mass_of(names):
    """grams, centre of mass (mm), inertia about it (g mm2)."""
    M, c, I = 0, np.zeros(3), np.zeros((3, 3))
    for n in names:
        if n == "wires":
            m, com, i = WIRES_G, np.array([0, 0, 75.0]), np.diag([25 * 800.0] * 3)
        else:
            v, t, m, _ = PARTS[n]
            a, b_, d = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]
            q = np.einsum("ij,ij->i", a, np.cross(b_, d)) / 6
            com = ((a + b_ + d) / 4 * q[:, None]).sum(0) / q.sum()
            s = a + b_ + d
            S = sum(np.einsum("i,ij,ik->jk", q, x - 0, x) for x in (a, b_, d)) / 20 + np.einsum("i,ij,ik->jk", q, s, s) / 20
            S = S / q.sum() * m - m * np.outer(com, com)
            i = np.trace(S) * np.eye(3) - S
        r = np.zeros(3) if M == 0 else com - c
        c2 = (M * c + m * com) / (M + m)
        I = I + i + (M * m / (M + m)) * (r @ r * np.eye(3) - np.outer(r, r))
        M, c = M + m, c2
    return M, c, I


def xml(looks=False):
    links = {}
    for n in PARTS:
        links.setdefault(link_of(n), []).append(n)
    links["base_link"].append("wires")
    f = lambda v, k=1000: " ".join(f"{x / k:.9g}" for x in np.ravel(v))
    assets, act = "", ""

    def body(link, origin, joint=None):
        """A joint of 0 is the drawing's own 0, not the pose it was drawn in: ref does that."""
        nonlocal assets, act
        o = AXES[joint][0] if joint else np.zeros(3)
        M, c, I = mass_of(links[link])
        s = f'<body name="{link}" pos="{f(o - origin)}"><inertial pos="{f(c - o)}" mass="{M / 1000:.9g}" fullinertia="{f([I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]], 1e9)}"/>'
        if joint:
            s += f'<joint name="{joint}_joint" axis="{f(AXES[joint][1], 1)}" ref="{np.radians(AXES[joint][2]):.9g}"/>'
            act += f'<position name="{joint}_joint" joint="{joint}_joint" kp="1" kv="0.01" forcerange="-1 1"/>'
        else:
            s += "<freejoint/>"
        for n in links[link]:
            if n == "wires" or not (looks or n.split(".")[-1] in FLOOR):
                continue
            v, t, _, col = PARTS[n]
            k, touch = n.replace(".", "_"), n.split(".")[-1] in FLOOR
            assets += f'<mesh name="{k}" vertex="{f(v - o)}" face="{" ".join(map(str, t.ravel()))}" inertia="shell" maxhullvert="48"/>'
            rgb = " ".join(f"{int(col[i:i + 2], 16) / 255:.3f}" for i in (1, 3, 5))
            s += f'<geom name="{k}" type="mesh" mesh="{k}" contype="{int(touch)}" conaffinity="0" mass="0" rgba="{rgb} 1"/>'
        for j in JOINTS:
            up = {"J0": "base_link", "J1": j[:2] + "_hip_link" if j[1] != "F" else "base_link", "J4": j[:2] + "_forearm_link"}[j[3:]]
            if up == link:
                s += body(CHILD[j], o, j)
        return s + "</body>"
    robot = body("base_link", np.zeros(3))
    return f"""<mujoco><compiler angle="radian"/><option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/><visual><global offwidth="1600" offheight="1200"/><headlight ambient=".5 .5 .5"/></visual>
 <default><joint armature="0.0001" frictionloss="0.008"/><geom condim="3" friction="0.8 0.005 0.0001"/></default><asset>{assets}</asset>
 <worldbody><light pos="0.3 -0.3 1" dir="-.3 .3 -1"/><geom name="floor" type="plane" size="9 9 .1" contype="0" conaffinity="1" rgba=".9 .9 .88 1"/>{robot}</worldbody><actuator>{act}</actuator></mujoco>"""


_d2 = {}


def robot(grams=None, knee=None, com_x=2.5, com_y=0.0, k=0, exact=False):          # exact: no variation of the balance between robots
    if not _d2:
        m = mujoco.MjModel.from_xml_string(xml())
        _d2.update(m=m, mass=m.body_mass.copy(), inertia=m.body_inertia.copy(), ipos=m.body_ipos.copy())
    m = _d2["m"]
    kg, strength, grip, trim, dx = varied(k)
    dx = 0 if exact else dx
    b = m.body("base_link").id
    m.body_mass[:], m.body_inertia[:], m.body_ipos[:] = _d2["mass"], _d2["inertia"], _d2["ipos"]
    if grams:                                                                          # more or less weight goes into the body
        m.body_mass[b] += grams / 1000 - m.body_mass.sum()
    m.body_mass[:] *= kg
    m.body_inertia[:] *= kg
    d = mujoco.MjData(m)
    mujoco.mj_setConst(m, d)
    d.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]
    for j, a in zip(JOINTS, np.radians(HOME * SIGN)):
        d.qpos[m.jnt_qposadr[m.joint(j + "_joint").id]] = a
    mujoco.mj_forward(m, d)
    now = d.subtree_com[b]
    if com_x is not None:
        m.body_ipos[b][:2] += (np.array([com_x + dx, com_y]) / 1000 - now[:2]) * m.body_mass.sum() / m.body_mass[b]
    stall = STALL_NM * strength
    m.actuator_gainprm[:, 0], m.actuator_biasprm[:, 1], m.actuator_forcerange[:] = stall / 0.09, -stall / 0.09, [-stall, stall]
    m.dof_damping[6:] = stall / NOLOAD
    m.geom_friction[:, 0] = grip
    mujoco.mj_setConst(m, mujoco.MjData(m))
    return m, stall, trim


robot12.robot = robot

if __name__ == "__main__":
    np.set_printoptions(precision=1, suppress=True)
    m, *_ = robot(com_x=None)
    d = mujoco.MjData(m)
    d.qpos[3] = 1
    for arms in (-67, -178):
        for j, a in zip(JOINTS, np.radians(np.where(np.isin(np.arange(12), (8, 9)), arms, HOME) * SIGN)):
            d.qpos[m.jnt_qposadr[m.joint(j + "_joint").id]] = a
        mujoco.mj_forward(m, d)
        print(f"{m.body_mass.sum() * 1000:.1f} g; claws {arms}: centre of mass", d.subtree_com[1] * 1000, "toes", *[d.geom(f"leg_{l}_toe").xpos * 1000 for l in ("lm", "rm", "lr", "rr")])
    for l in (25, 28, 40, 60, 70, 77, 85):
        r = run(*keys(dict(mid=-27, rear=25, lift=l, arm=-120), [(1.5, {})]), keep=True)
        print("thighs", l, "height", r["frames"][-1][2] * 1000, "belly", r["belly"], "lift load", r["share"][4:8].round(2), "A %.2f" % (r["mean"] + BOARD_A))
