"""12 servos in Snappy's shape: a feasibility model, nothing built. Joints, leg lengths and contact shapes are the saved 18-servo 3D model's
(../motor-comparison/saved18.py) with the knees, arm turns, elbows and wrists fixed. Degrees, counted as on the left side:
  hip  + = foot further back;  lift + = thigh up;  knee: 0 = straight leg, -141 = the 18-servo stance;  arm: lift, claw.
Order: hips LM RM LR RR, lifts LM RM LR RR, arms L R, claws L R.
Current: an estimate, as in ../simple/firmware/sim/robot.py (idle 10 mA, stalled 0.75 A, fast 0.12 A more per servo), electronics not included."""
import os
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "motor-comparison"))
import saved18  # noqa: E402,F401
import model    # noqa: E402

STALL_NM, NOLOAD = 1.8 * 0.0980665, np.radians(60) / 0.10
IDLE_A, NOLOAD_A, STALL_A = 0.010, float(os.environ.get("MOVING_A", 0.12)), float(os.environ.get("STALL_A", 0.75))
BOARD_A, SERVO_G = 0.5, 13.4
LEGS = ["LM", "RM", "LR", "RR"]
JOINTS = [l + "_J0" for l in LEGS] + [l + "_J1" for l in LEGS] + ["LF_J1", "RF_J1", "LF_J4", "RF_J4"]
SIGN = np.array([1, -1, 1, -1, 1, -1, 1, -1, 1, 1, 1, -1.0])
# GEO=old: the 18-servo model's legs and arm turn of 50 degrees, with com_x the weight of the body alone. GEO=cad (default): the CAD agent's
# look draft of 29 December ("CAD 12:" lines), with com_x the centre of mass of the whole robot. mm, x forward, y left.
GEO = os.environ.get("GEO", "cad")
CAD = dict(mid=(12, 37.6), rear=(-38, 30.8), lift_out=42.5, thigh=37, shin=68, arm=(52.2, 39.9))
ARM_TURN = -50.0 if GEO == "old" else -35.8
MID_LO = float(os.environ.get("MID_LO", -35 if GEO == "old" else -30))                  # how far forward the middle hips may point
REAR_LO = -7 if GEO == "old" else -15
MID_HI, REAR_HI = (24, 76) if GEO == "old" else (14, 60)
LO = np.array([MID_LO, MID_LO, REAR_LO, REAR_LO, -15, -15, -15, -15, -200, -200, -90, -90.0])
HI = np.array([MID_HI, MID_HI, REAR_HI, REAR_HI, 77, 77, 77, 77, -20, -20, 0, 0.0])
_m, _first = None, {}


def varied(k):
    """Robot 0 as designed; the others vary in weight, servo strength, floor grip, trims, and where the weight sits (mm forward)."""
    if k == 0:
        return 1.0, 1.0, 0.8, np.zeros(12), 0.0
    r = np.random.default_rng(3000 + k)
    return r.uniform(0.97, 1.03), r.uniform(0.7, 1.15), r.uniform(0.35, 1.1), r.normal(0, 2, 12), r.uniform(-4, 4)


def reshape(m):
    for l in LEGS:
        g, (x, y) = (1 if l[0] == "L" else -1), CAD["mid" if l[1] == "M" else "rear"]
        m.body_pos[m.body(l + "_hip_link").id][:2] = np.array([x, g * y]) / 1000
        m.body_pos[m.body(l + "_thigh_link").id][1] = g * CAD["lift_out"] / 1000
        m.body_pos[m.body(l + "_calf_link").id][1] = g * CAD["thigh"] / 1000
        m.geom_pos[m.geom(l + "_foot").id][1] += g * (CAD["shin"] - 65.5) / 1000          # the old toe's end is 65.5 from the knee
    d = mujoco.MjData(m)
    d.qpos[3] = 1
    mujoco.mj_forward(m, d)
    for s, g in (("L", 1), ("R", -1)):
        off = (np.array(CAD["arm"]) * [1, g] / 1000 - d.xanchor[m.joint(s + "F_J1_joint").id][:2])
        m.body_pos[m.body(s + "F_shoulder_link").id][:2] += off


def base_model():
    global _m
    if _m is None:
        lock = dict(saved18.FIXED) | {"LF_J0": ARM_TURN, "RF_J0": -ARM_TURN} | {f"{l}_J2": -141 * (1 if l[0] == "L" else -1) for l in LEGS}
        _m = model.build({j: np.radians(a) for j, a in lock.items()})
        if GEO != "old":
            reshape(_m)
        _first.update(i=_m.body_inertia.copy(), m=_m.body_mass.copy(), c=_m.body_ipos.copy())
    return _m


def robot(grams=525, knee=(-125, -125), com_x=5.0 if GEO == "old" else 13.0, k=0, turn=ARM_TURN):
    """com_x: where the weight of the body alone (bank, boards, shell) sits, mm in front of the body's middle."""
    m = base_model()
    kg, strength, grip, trim, dx = varied(k)
    plastic = np.interp(grams, [450, 500, 550], [0.75, 0.9, 1.0])
    # what each link has: (servos, printed grams), after the 18-servo parts, the knee's servo and its tray taken out
    link = {"hip": (1, 9.8), "thigh": (1, 6.0), "calf": (0, 6.5), "shoulder": (1, 7.0), "upper_arm": (0, 0.2), "forearm": (0, 0.4), "palm": (1, 17.2), "finger": (0, 5.6)}
    total = 0
    for i in range(1, m.nbody):
        n = m.body(i).name
        if n == "base_link":
            b = i
            continue
        s, p = link[n[3:].removesuffix("_link")]
        g = (s * SERVO_G + p * plastic) / 1000
        m.body_mass[i] = g * kg
        total += g
    m.body_mass[b] = (grams / 1000 - total) * kg
    m.body_inertia[:] = _first["i"] * (m.body_mass / np.maximum(_first["m"], 1e-9))[:, None]
    m.body_ipos[b] = _first["c"][b]
    m.body_ipos[b][0] = (com_x + dx) / 1000
    for l in LEGS:
        a = np.radians(knee[l[1] == "R"]) * (1 if l[0] == "L" else -1)
        m.body_quat[m.body(l + "_calf_link").id] = model.rot([1, 0, 0], a)
    for s in "LR":
        m.body_quat[m.body(s + "F_shoulder_link").id] = model.rot([0, 0, 1], np.radians(turn) * (1 if s == "L" else -1))
    if GEO != "old":                                       # put the body's weight where the whole robot's centre of mass comes out right
        d = mujoco.MjData(m)
        mujoco.mj_setConst(m, d)
        d.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]
        for j, a in zip(JOINTS, np.radians(np.array([-18, -18, 14, 14, 40, 40, 40, 40, -67, -67, 0, 0]) * SIGN)):
            d.qpos[m.jnt_qposadr[m.joint(j + "_joint").id]] = a
        mujoco.mj_forward(m, d)
        want = (com_x + dx) / 1000 - d.subtree_com[b][0]
        m.body_ipos[b][0] += want * m.body_mass.sum() / m.body_mass[b]
    stall = STALL_NM * strength
    m.actuator_gainprm[:, 0], m.actuator_biasprm[:, 1], m.actuator_forcerange[:] = stall / 0.09, -stall / 0.09, [-stall, stall]
    m.dof_damping[6:] = stall / NOLOAD
    m.geom_friction[:, 0] = grip
    mujoco.mj_setConst(m, mujoco.MjData(m))
    return m, stall, trim


def run(q, during, k=0, keep=False, **kw):
    """q: rows of 12 angles, 50 a second."""
    m, stall, trim = robot(k=k, **kw)
    act = [m.actuator(i).name[:5] for i in range(m.nu)]
    order = np.array([JOINTS.index(a) for a in act])
    qadr = [m.jnt_qposadr[m.joint(a + "_joint").id] for a in act]
    dof = [m.jnt_dofadr[m.joint(a + "_joint").id] for a in act]
    ctrl = np.radians((q + trim) * SIGN)[:, order]
    d = mujoco.MjData(m)
    d.qpos[:7] = [0, 0, 0.2, 1, 0, 0, 0]
    d.qpos[qadr] = d.ctrl[:] = ctrl[0]
    mujoco.mj_forward(m, d)
    low = 9
    for g in range(m.ngeom):
        if m.geom_contype[g] and m.geom_bodyid[g]:
            i = m.geom_dataid[g]
            v = m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i] + m.mesh_vertnum[i]]
            low = min(low, (d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)[:, 2].min())
    d.qpos[2] -= low - 0.0005
    mujoco.mj_step(m, d, round(0.3 / m.opt.timestep))
    n = round(0.02 / m.opt.timestep)
    base = {i for i in range(1, m.nbody) if m.body(i).name == "base_link" or m.body(i).name.endswith("_hip_link")}      # what it lies on
    claws = {m.body(s + "F_finger_link").id for s in "LR"}
    up, amps, rms, share, pose, belly, claw, frames, toes = [], [], [], [], [], [], [], [], []
    toe = [i for l in ("lm", "rm", "lr", "rr") for i in range(m.ngeom) if m.geom(i).name == f"leg_{l}_toe"]
    for row in ctrl:
        d.ctrl[:] = row
        a, s2, s = 0, 0, 0
        for _ in range(n):
            mujoco.mj_step(m, d)
            t = np.abs(d.actuator_force) / stall
            a += (IDLE_A + STALL_A * t + NOLOAD_A * np.minimum(np.abs(d.qvel[dof]) / NOLOAD, 1)).sum() / n
            s2, s = s2 + t * t / n, s + t / n
        hit = {b for c in range(d.ncon) for b in m.geom_bodyid[d.contact[c].geom] if 0 in m.geom_bodyid[d.contact[c].geom]}
        w, x, y, z = d.qpos[3:7]
        up.append(1 - 2 * (x * x + y * y)); amps.append(a); rms.append(s2); share.append(s); belly.append(bool(base & hit)); claw.append(bool(claws & hit))
        pose.append([*d.qpos[:3], np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))])
        toes.append(d.geom_xpos[toe][:, 2] * 1000)
        if keep: frames.append(d.qpos.copy())
    up, amps, rms, share, pose, belly, claw = map(np.array, (up, amps, rms, share, pose, belly, claw))
    i = np.nonzero(during)[0]
    a, b = i[len(i) // 4], i[-1]
    T, yaw = (b - a) * 0.02, np.unwrap(pose[:, 3])
    step, h = pose[b, :2] - pose[a, :2], yaw[a]
    toes = np.array(toes)[a:b]
    back = np.argsort(order)                                                 # to JOINTS' order
    out = dict(up=float(up.min()), mean=float(amps[i].mean()), peak=float(amps[i].max()), belly=float(belly[i].mean()), claw=float(claw[i].mean()),
               forward=float(step @ [np.cos(h), np.sin(h)] / T * 1000), left=float(step @ [-np.sin(h), np.cos(h)] / T * 1000), turn=float(np.degrees(yaw[b] - yaw[a]) / T),
               share=share[i].mean(0)[back], rms=np.sqrt(rms[i].mean(0))[back], nm=share[i].mean(0)[back] * stall, height=float(pose[i, 2].min()), grams=float(m.body_mass.sum() * 1000), toes=toes)
    return out | (dict(frames=np.array(frames), model=m, amps=amps) if keep else {})


# ---- movements, as in ../simple/firmware/tiny-snappy-simple/motion.h
NAMES = ["hz", "mid", "rear", "reach", "lift", "height", "duty", "hipRate", "liftRate", "arm", "rearLift", "rearHeight"]          # the last two: thigh angle added to the rear legs, and how much higher they step
SIT_LIFT = 77.0


def stand(p):
    return np.array([p["mid"]] * 2 + [p["rear"]] * 2 + [p["lift"]] * 2 + [p["lift"] + p.get("rearLift", 0)] * 2 + [p["arm"]] * 2 + [-10] * 2, float)


def steps(r, hz):
    """How high each foot really gets in the simulation, mm: the middle value of its steps' tops, above where it stands."""
    z, n = r["toes"], round(50 / hz)
    z = z[len(z) % n:]
    return np.median(z.reshape(-1, n, z.shape[1]).max(1), 0) - np.percentile(z, 20, 0)


def limit(q, p):
    q = np.clip(q, LO, HI)
    rate = np.array([p["hipRate"]] * 4 + [p["liftRate"]] * 4 + [200] * 4) * 0.02
    for i in range(1, len(q)):
        q[i] = q[i - 1] + np.clip(q[i] - q[i - 1], -rate, rate)
    return q


def walk(p, sides=(1, 1), seconds=6, speed=1.0, start=None):
    """start: the pose it stands in; the walk's own middle pose comes in with the first step and goes with the last. None: it stands in that one."""
    n0, n = 30, round(seconds * 50)
    q = np.tile(stand(p) if start is None else start, (n0 + n, 1))
    hz = p["hz"] * speed
    for i in range(n):
        t = i * 0.02
        g = min(1, t * hz, 1 if start is None else (n * 0.02 - t) * hz)
        g = g * g * (3 - 2 * g)
        q[n0 + i] += g * (stand(p) - q[n0 + i])
        for l, off in enumerate((0, .5, .5, 0)):
            ph = (t * hz + off) % 1
            if ph < p["duty"]:
                along, up = 1 - 2 * ph / p["duty"], 0
            else:
                u = np.pi * (ph - p["duty"]) / (1 - p["duty"])
                along, up = -np.cos(u), np.sin(u)
            q[n0 + i, l] -= g * p["reach"] * along * sides[l % 2]
            q[n0 + i, 4 + l] += g * p["height"] * up * (p.get("rearHeight", 1) if l > 1 else 1)
    d = np.zeros(n0 + n, bool); d[n0:] = True
    return limit(q, p), d


def keys(p, rows, start=None):
    """rows: (seconds, change to the standing pose as {joint: degrees})."""
    s = stand(p)
    q = [np.tile(s if start is None else start, (15, 1))]
    for sec, ch in rows:
        to, a, n = s.copy(), q[-1][-1], round(sec * 50)
        for j, v in ch.items():
            to[j] = v if j >= 8 else s[j] + v
        u = np.linspace(0, 1, n + 1)[1:, None]
        q.append(a + (to - a) * u * u * (3 - 2 * u))
    q = np.vstack(q)
    d = np.zeros(len(q), bool); d[15:] = True
    return limit(q, p | dict(hipRate=400, liftRate=400)), d
