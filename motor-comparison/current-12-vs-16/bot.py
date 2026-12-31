"""The 12-motor robot (simple12/next-model-2026-12-30-b) and a 16-motor concept with knees, in MuJoCo. Simulation only, nothing was built or measured.
Shapes, joints and printed weights: the CAD tool's export of each (model-data/). Physics, varied robots and the current estimate: as in ../../simple12.
Order of joints: hips LM RM LR RR, lifts, arms L R, claws L R, knees LM RM LR RR (16 only). Degrees, the same numbers left and right:
hip + = foot back, lift + = thigh up, arm -72 low .. -180 up, knee 0 = as the one-piece leg is bent, + = straighter."""
import base64
import json
import math
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
STALL_NM, NOLOAD = 1.8 * 0.0980665, np.radians(60) / 0.10            # MG90S at 5 V
IDLE_A, NOLOAD_A, STALL_A, EXTRA_A = 0.010, 0.12, 0.75, 0.75         # per servo; EXTRA_A: camera board, sound, Wi-Fi and screen
WIRES_G, WALL_G, LEGS = 25.0, 3.5, ("lm", "rm", "lr", "rr")          # wires in the middle; the coming board wall
FLOOR = ("toe", "limb", "shin", "coxa", "yaw_servo", "knee_servo", "forearm", "finger", "palm_tip", "finger_tip", "palm_edge", "finger_edge", "plate", "belly_block", "lower_hull", "tail_door")
LO = np.array([-26, -26, -15, -15, -10, -10, -10, -10, -180, -180, -48, -48, 0, 0, 0, 0.0])
HI = np.array([14, 14, 45, 45, 85, 85, 80, 80, -20, -20, 0, 0, 75, 75, 75, 75.0])
STAND = np.array([-26, -26, 25, 25, 28, 28, 28, 28, -72, -72, 0, 0, 0, 0, 0, 0.0])
_base = {}


def names(n):
    return [f"yaw_{l}" for l in LEGS] + [f"leg_{l}.lift" for l in LEGS] + ["arm_l.roll", "arm_r.roll", "arm_l.claw", "arm_r.claw"] + ([f"leg_{l}.knee" for l in LEGS] if n == 16 else [])


SIGN = np.array([1, -1, 1, -1, 1, 1, 1, 1, 1, -1, 1, 1, 1, 1, 1, 1.0])


def link_of(part, n):
    limb, _, p = part.partition(".")
    if limb.startswith("leg_"):
        l = limb[4:]
        if p in ("coxa", "yaw_servo", "lift_horn"): return f"{l}_hip"
        if n == 16 and p in ("shin", "knee_servo", "toe"): return f"{l}_shin"
        return f"{l}_thigh"
    if limb.startswith("arm_") and p not in ("shoulder", "roll_servo"):
        return limb[4] + ("_finger" if p in ("finger", "claw_horn", "finger_tip", "finger_edge") else "_forearm")
    return "base"


def load(n):
    D = json.loads((HERE / f"model-data/robot{n}.json").read_text()); G = json.loads((HERE / f"model-data/grams{n}.json").read_text()); P = {}
    for b in D["bodies"]:
        s, k = D["shapes"][b["shape"]], b["id"].split("#")[1]
        v = np.frombuffer(base64.b64decode(s["positions"]), "<f4").reshape(-1, 3).astype(float); t = np.frombuffer(base64.b64decode(s["indices"]), "<u4").reshape(-1, 3).astype(int)
        A = np.array(b["matrix"], float).reshape(4, 4).T; v = v @ A[:3, :3].T + A[:3, 3]
        P[k] = (np.stack([-10 - v[:, 1], v[:, 0], v[:, 2]], 1), t, G.get(k, 0.0), b["color"])
    J = {}
    for j in D["joints"]:
        o, a = np.array(j["axis"][0]), np.array(j["axis"][1]); J[j["name"]] = (np.array([-10 - o[1], o[0], o[2]]), np.array([-a[1], a[0], a[2]]), j["value"])
    return P, J


def inertia(P, ns):
    M, c, I = 0, np.zeros(3), np.zeros((3, 3))
    for n in ns:
        if n == "wires": m, com, i = WIRES_G, np.array([0, 0, 75.0]), np.diag([25 * 800.0] * 3)
        elif n == "wall": m, com, i = WALL_G, np.array([-15, 0, 85.0]), np.diag([WALL_G * 300.0] * 3)
        else:
            v, t, m, _ = P[n]
            if m < 1e-6: continue
            a, b, d = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]; q = np.einsum("ij,ij->i", a, np.cross(b, d)) / 6
            com = ((a + b + d) / 4 * q[:, None]).sum(0) / q.sum(); s = a + b + d
            S = (sum(np.einsum("i,ij,ik->jk", q, x, x) for x in (a, b, d)) + np.einsum("i,ij,ik->jk", q, s, s)) / 20 / q.sum() * m - m * np.outer(com, com)
            i = np.trace(S) * np.eye(3) - S
        r = com - c if M else np.zeros(3); c2 = (M * c + m * com) / (M + m)
        I = I + i + (M * m / (M + m)) * (r @ r * np.eye(3) - np.outer(r, r)); M, c = M + m, c2
    return M, c, I


def robot_xml(n, pre="", y0=0.0, looks=False):
    """-> meshes, body, actuators. pre: a name in front of everything, for two robots in one scene."""
    P, J = load(n); links = {}
    for p in P: links.setdefault(link_of(p, n), []).append(p)
    links["base"] += ["wires", "wall"]
    f = lambda v, k=1000: " ".join(f"{x / k:.9g}" for x in np.ravel(v)); assets = act = ""
    tree = {"base": [(f"{l}_hip", f"yaw_{l}") for l in LEGS] + [(f"{s}_forearm", f"arm_{s}.roll") for s in "lr"]}
    for l in LEGS:
        tree[f"{l}_hip"] = [(f"{l}_thigh", f"leg_{l}.lift")]
        if n == 16: tree[f"{l}_thigh"] = [(f"{l}_shin", f"leg_{l}.knee")]
    for s in "lr": tree[f"{s}_forearm"] = [(f"{s}_finger", f"arm_{s}.claw")]

    def body(link, origin, joint=None):
        nonlocal assets, act
        o = J[joint][0] if joint else np.zeros(3); M, c, I = inertia(P, links[link])
        at = f(o - origin) if joint else f"0 {y0:.4f} 0"
        s = f'<body name="{pre}{link}" pos="{at}"><inertial pos="{f(c - o)}" mass="{M / 1000:.9g}" fullinertia="{f([I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]], 1e9)}"/>'
        if joint:
            s += f'<joint name="{pre}{joint}" axis="{f(J[joint][1], 1)}" ref="{np.radians(J[joint][2]):.9g}"/>'
            act += f'<position name="{pre}{joint}" joint="{pre}{joint}" kp="1" kv="0.01" forcerange="-1 1"/>'
        else: s += f'<freejoint name="{pre}root"/>'
        for p in links[link]:
            touch = p.split(".")[-1] in FLOOR
            if p not in P or not (looks or touch): continue
            v, t, _, col = P[p]; k = pre + p
            assets += f'<mesh name="{k}" vertex="{f(v - o)}" face="{" ".join(map(str, t.ravel()))}" inertia="shell" maxhullvert="48"/>'
            rgb = " ".join(f"{int(col[i:i + 2], 16) / 255:.3f}" for i in (1, 3, 5))
            s += f'<geom name="{k}" type="mesh" mesh="{k}" contype="{int(touch)}" conaffinity="0" mass="0" rgba="{rgb} 1"/>'
        for child, j in tree.get(link, []): s += body(child, o, j)
        return s + "</body>"
    b = body("base", np.zeros(3))
    return assets, b, act


def edge_xml(h, at, y0=0.0, width=1.5, rgba=".78 .70 .55 1", name="edge", long=0.6):
    return f'<geom name="{name}" type="box" size="{long} {width} {h / 2000}" pos="{at / 1000 + long:.5f} {y0} {h / 2000}" contype="0" conaffinity="1" rgba="{rgba}"/>' if h else ""


HEAD = '<option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"/><default><joint armature="0.0001" frictionloss="0.008"/><geom condim="3" friction="0.8 0.005 0.0001"/></default>'


def varied(k):
    """Robot 0 as designed; the others vary in weight, servo strength, floor grip, trims, and where the weight sits (mm forward). The same for both versions."""
    if k == 0: return 1.0, 1.0, 0.8, np.zeros(16), 0.0
    r = np.random.default_rng(3000 + k)
    a = r.uniform(0.97, 1.03), r.uniform(0.7, 1.15), r.uniform(0.35, 1.1), r.normal(0, 2, 12), r.uniform(-4, 4)
    return *a[:3], np.r_[a[3], r.normal(0, 2, 4)], a[4]


def model(n, k=0, edge=0, at=100.0):
    key = (n, edge, at)
    if key not in _base:
        a, b, c = robot_xml(n)
        m = mujoco.MjModel.from_xml_string(f'<mujoco><compiler angle="radian"/>{HEAD}<asset>{a}</asset><worldbody><geom name="floor" type="plane" size="9 9 .1" contype="0" conaffinity="1"/>{edge_xml(edge, at)}{b}</worldbody><actuator>{c}</actuator></mujoco>')
        _base[key] = (m, m.body_mass.copy(), m.body_inertia.copy(), m.body_ipos.copy())
    m, M, I, X = _base[key]; kg, strength, grip, trim, dx = varied(k)
    m.body_mass[:], m.body_inertia[:], m.body_ipos[:] = M * kg, I * kg, X
    b = m.body("base").id; m.body_ipos[b][0] += dx / 1000 * m.body_mass.sum() / m.body_mass[b]
    stall = STALL_NM * strength
    m.actuator_gainprm[:, 0], m.actuator_biasprm[:, 1], m.actuator_forcerange[:] = stall / 0.09, -stall / 0.09, [-stall, stall]
    m.dof_damping[6:] = stall / NOLOAD; m.geom_friction[:, 0] = grip
    mujoco.mj_setConst(m, mujoco.MjData(m))
    return m, stall, trim


class Bot:
    def __init__(self, n, k=0, edge=0, at=100.0, m=None, pre="", d=None, stall=None, trim=None):
        self.n, self.N = n, 12 if n == 12 else 16
        if m is None: m, stall, trim = model(n, k, edge, at); d = mujoco.MjData(m)
        self.m, self.d, self.stall, self.trim = m, d, stall, trim[:self.N]
        J = [pre + j for j in names(n)]
        self.act = np.array([m.actuator(j).id for j in J]); self.q = np.array([m.jnt_qposadr[m.joint(j).id] for j in J]); self.dof = np.array([m.jnt_dofadr[m.joint(j).id] for j in J])
        self.root = m.jnt_qposadr[m.joint(pre + "root").id]; self.toe = [m.geom(f"{pre}leg_{l}.toe").id for l in LEGS]
        ids = [g for g in range(m.ngeom) if m.geom_contype[g] and m.geom(g).name.startswith(pre)]
        self.touching = [g for g in ids if m.body_rootid[m.geom_bodyid[g]] == m.body(pre + "base").id]
        self.out = STAND.copy(); self.phase = self.go = 0.0

    def low(self):
        m, d, z = self.m, self.d, 9
        for g in self.touching:
            i = m.geom_dataid[g]; v = m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i] + m.mesh_vertnum[i]]
            z = min(z, (d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)[:, 2].min())
        return z

    def place(self, q, x=0, y=0):
        """Puts it on the floor in this pose."""
        self.out = q.copy(); d = self.d; d.qpos[self.root:self.root + 7] = [x, y, .2, 1, 0, 0, 0]
        d.qpos[self.q] = d.ctrl[self.act] = self.rad(q); mujoco.mj_forward(self.m, d); d.qpos[self.root + 2] -= self.low() - .0005; mujoco.mj_forward(self.m, d)

    def rad(self, q): return np.radians((q[:self.N] + self.trim) * SIGN[:self.N])
    def command(self, q): self.d.ctrl[self.act] = self.rad(q)

    def amps(self):
        t = np.abs(self.d.actuator_force[self.act]) / self.stall
        return (IDLE_A + STALL_A * t + NOLOAD_A * np.minimum(np.abs(self.d.qvel[self.dof]) / NOLOAD, 1)).sum() + EXTRA_A, t

    def pose(self):
        r = self.root; w, x, y, z = self.d.qpos[r + 3:r + 7]
        return self.d.qpos[r] * 1000, self.d.qpos[r + 1] * 1000, math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))), 1 - 2 * (x * x + y * y), self.d.qpos[r + 2] * 1000


# ---- walking: the firmware's own way (motion.h), and for 16 motors the same plus what the knees do
P12 = "hz mid rear reach lift height duty hipRate liftRate arm rearLift rearHeight behind lean round across".split()
KNEE = "knee kneeRear kneeSwing kneeRearSwing kneeBow".split()        # bent this much more open than drawn; rear legs' share on top; while a foot is up; rear legs' share; in the middle of the push


def middle(p):
    q = np.zeros(16); q[:2], q[2:4] = p[1], p[2]; q[4:6], q[6:8] = p[4], p[4] + p[10]; q[8:10] = p[9]
    if len(p) > 16: q[12:14], q[14:16] = p[16], p[16] + p[17]
    return q


def step(b, p, w, steer=0.0, end=False, dt=.02):
    """One tick of a walk. w: 1 forward, 2 backward, 3 left, 4 right."""
    b.go = min(1, max(0, b.go + (-1 if end else 1) * dt * p[0])); g = b.go * b.go * (3 - 2 * b.go); b.phase = (b.phase + dt * p[0]) % 1
    q = middle(p); duty, behind, lean, rnd, across = p[6], p[12], p[13], p[14], p[15]
    off = (0, across, behind, across + behind if w < 3 else 1 + across - behind); mirror = int(w == 4 and across != .5); up_ = [0] * 4
    for l in range(4):
        left = l % 2 == 0; way = 1 if w == 1 else -1 if w == 2 else -1 if (w == 3) == left else 1
        if w < 3:
            s = steer * (-1 if w == 2 else 1); way *= 1 - max(s, 0) if left else 1 + min(s, 0)
        ph = (b.phase + off[l ^ mirror]) % 1
        if ph < duty: along, up = 1 - 2 * ph / duty, 0.0
        else: u = math.pi * (ph - duty) / (1 - duty); along, up = -math.cos(u), max(math.sin(u), 0) ** rnd
        q[l] -= g * p[3] * along * way; q[4 + l] += g * p[5] * up * (1 if l < 2 else p[11])
        wide, off_ = (1 - duty) / 2 + .08, abs(ph - (1 + duty) / 2); far = min(off_, 1 - off_)
        if far < wide: q[7 - l] += g * lean * .5 * (1 + math.cos(math.pi * far / wide))
        if len(p) > 16: q[12 + l] += g * (p[18] * up * (1 if l < 2 else p[19]) + p[20] * (1 - along * along))
    return limit(b, q, p[7], p[8], dt)


FASTEST = 400                                        # degrees a second that an order may move


def limit(b, q, hip=400, lift=400, dt=.02):
    """Speeds, end stops and the joint rules of the 3D model, for both versions."""
    most = np.r_[np.full(4, min(hip, FASTEST)), np.full(4, min(lift, FASTEST)), np.full(4, 200), np.full(4, 400)] * dt; hi = HI.copy(); lo = LO.copy(); o = b.out
    if b.n == 16: hi[6:8] = 68                      # the rear thighs of the knee version would hit the body above this
    if o[2:4].min() < -4: hi[:2] = 0
    if o[:2].max() > 0: lo[2:4] = -4
    for i in (2, 3):
        if o[i] > 27: hi[i + 4] = 55
        if o[i + 4] > 55: hi[i] = 27
    b.out = o + np.clip(np.clip(q, lo, hi) - o, -most, most); b.command(b.out)
    return b.out


def run(n, p, w=1, k=0, secs=7.0, edge=0, at=100.0, most=30.0, hold=True):
    """Stands ready, walks, and measures. With an edge: until the middle is 115 mm past it, or for `most` seconds."""
    b = Bot(n, k, edge, at); m, d = b.m, b.d; b.place(middle(p)); per = 10
    for _ in range(20):
        b.command(b.out)
        for _ in range(per): mujoco.mj_step(m, d)
    A, T, Z, X, load, up, turned, last, touch = [], [], [], [], np.zeros(b.N), 1.0, 0.0, b.pose()[2], {}
    steps_ = round((most if edge else max(secs, 7 / p[0])) / .02); two = round(100 / p[0])
    for i in range(steps_):
        x, y, h, u, z = b.pose(); turned += (h - last + 180) % 360 - 180; last = h; up = min(up, u)
        step(b, p, w, float(np.clip(-turned * .12, -.9, .9)) if w < 3 and hold else 0.0)
        a, t = 0.0, np.zeros(b.N)
        for _ in range(per):
            mujoco.mj_step(m, d); a_, t_ = b.amps(); a += a_ / per; t += t_ / per
        A.append(a); load = np.maximum(load, t); T.append(t); Z.append(d.geom_xpos[b.toe][:, 2] * 1000); X.append((x, y, turned))
        for c in range(d.ncon):
            g = max(d.contact[c].geom)
            if g not in b.toe: touch[m.geom(g).name] = touch.get(m.geom(g).name, 0) + 1
        if edge and (x > at + 115 or u < .5): break
        if u < .5: break
    A, Z, X = np.array(A), np.array(Z), np.array(X); r = dict(up=up, peak=A.max(), mean=A.mean(), touch=touch, load=float(load.max()), T=float(np.sqrt((np.array(T) ** 2).mean(0)).max()))
    if edge: return r | dict(over=bool(X[-1][0] > at + 113), x=X[-1][0], t=len(A) * .02, hot=float((A > 3).sum() * .02))
    if len(X) <= two + 10: return r | dict(v=0.0, turn=0.0, side=99.0, lift=0.0, over3=0.0)
    e = X[two]; f = X[-1]; s = (len(X) - 1 - two) * .02; hz = round(50 / p[0]); z = Z[two:]; z = z[len(z) % hz:]
    lifts = np.median(z.reshape(-1, hz, 4).max(1), 0) - np.percentile(z, 20, 0)
    return r | dict(v=(f[0] - e[0]) / s * (-1 if w == 2 else 1), side=abs(f[1] - e[1]) / s, turn=(f[2] - e[2]) / s * (-1 if w == 4 else 1), lift=float(lifts.min()), over3=float((A > 3).mean()))


G12 = dict(walk=[0.9433, -14.205, 9.398, 11.378, 41.281, 16.657, .5015, 436.2, 241.1, -178.16, 11.524, .7444, .5, 0, 1, .5],
           turn=[1.0138, -19.53, 6.697, 5.908, 21.771, 16.654, .5605, 85.8, 400, -167.53, 10.489, 1.1917, .5, 0, 1, .5],
           step=[.35, -9.382, 11.48, 16.62, 37.5, 22.08, .8578, 129.3, 120, -172.6, 20, .6, .3223, 15.18, .35, .5])

if __name__ == "__main__":
    import time
    for n in (12, 16):
        m, *_ = model(n); b = Bot(n); b.place(STAND); d = b.d
        print(n, "motors: %.1f g with wires and wall" % (m.body_mass.sum() * 1000), "centre of mass", (d.subtree_com[1] * 1000 - np.array([b.pose()[0], b.pose()[1], 0])).round(2), "toes", (d.geom_xpos[b.toe] * 1000).round(1).tolist())
        if n == 16:
            for kn in (0, 30):
                q = STAND.copy(); q[12:] = kn; b.place(q); print("knee", kn, "toes", (d.geom_xpos[b.toe] * 1000 - d.qpos[:3] * 1000).round(1).tolist())
        for g, w in (("walk", 1), ("turn", 3), ("step", 1)):
            p = np.array(G12[g] + ([0, 0, 0, 1, 0] if n == 16 else [])); t = time.time(); r = run(n, p, w); print(g, {a: (round(float(v), 2) if not isinstance(v, dict) else v) for a, v in r.items()}, f"{time.time() - t:.1f} s")
        for e in (5, 10): r = run(n, np.array(G12["step"] + ([0, 0, 0, 1, 0] if n == 16 else [])), 1, 0, edge=e); print("edge", e, r["over"], round(r["x"]), round(r["peak"], 2))
