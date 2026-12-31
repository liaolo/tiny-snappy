"""The 12-motor robot with a sprint walk, and what may help it: middle and rear legs with their own swing and timing, foot moved evenly in space,
balance by the motion chip, springs on the lifts, springy toes. Same honest servo as fast.py. Numbers of a walk are in NAMES' order."""
import math

import mujoco
import numpy as np

import fast
from fast import POWER, bot, curve

NAMES = bot.P12 + ["rearReach", "rearLate", "even"]            # rear swing as a share of the middle one; rear legs later by this part of a stride; 1 = the foot's forward speed is even, 0 = the hip's is
FEEL = ["roll", "pitch", "damp"]                                # degrees of lift per degree of tilt, and per 100 deg/s
SPRING = ["springMid", "springRear", "restMid", "restRear"]    # N mm per degree; the lift angle at which the spring lets go (lower = more preload)
LO_, HI_ = np.radians(bot.LO), np.radians(bot.HI)


def step(b, p, w, tilt=(0, 0, 0, 0), feel=(0, 0, 0), steer=0.0, dt=.02):
    b.go = min(1, b.go + dt * min(p[0], 2)); g = b.go * b.go * (3 - 2 * b.go); b.phase = (b.phase + dt * p[0]) % 1
    q = bot.middle(p[:16]); duty, behind, lean, rnd, across = p[6], p[12], p[13], p[14], p[15]; off = (0, across, behind + p[17], across + behind + p[17])
    for l in range(4):
        left = l % 2 == 0; way = 1 - max(steer, 0) if left else 1 + min(steer, 0); ph = (b.phase + off[l]) % 1; reach = p[3] * (1 if l < 2 else p[16])
        if ph < duty: along, up = 1 - 2 * ph / duty, 0.0
        else: u = math.pi * (ph - duty) / (1 - duty); along, up = -math.cos(u), max(math.sin(u), 0) ** rnd
        if p[18] > 0:                                          # hip angle that moves the toe evenly forward: the leg stands sideways at 'side' degrees from straight out
            s0 = q[l]; a, c = math.sin(math.radians(s0 - reach)), math.sin(math.radians(s0 + reach)); even = math.degrees(math.asin(np.clip((a + c) / 2 - along * (c - a) / 2, -1, 1))) - s0
            swing = (1 - p[18]) * -along * reach + p[18] * even
        else: swing = -along * reach
        q[l] += g * swing * way; q[4 + l] += g * p[5] * up * (1 if l < 2 else p[11])
        wide, o = (1 - duty) / 2 + .08, abs(ph - (1 + duty) / 2); far = min(o, 1 - o)
        if far < wide: q[7 - l] += g * lean * .5 * (1 + math.cos(math.pi * far / wide))
        if ph < duty and any(feel):                            # standing legs push the low side up: lift down = body up
            sx, sy = (1 if l < 2 else -1), (1 if left else -1); roll, pitch, wr, wp = tilt
            q[4 + l] += float(np.clip(sy * (feel[0] * roll + feel[2] * wr / 100) - sx * (feel[1] * pitch + feel[2] * wp / 100), -12, 12))
    return bot.limit(b, q, p[7], p[8], dt)


def tilts(d, r=0):
    w, x, y, z = d.qpos[r + 3:r + 7]; gx, gy = np.degrees(d.qvel[r + 3:r + 5])
    return np.array([math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))), math.degrees(math.asin(np.clip(2 * (w * y - z * x), -1, 1))), gx, gy])


_give = {}


def giving(k, edge=0):
    """The same robot with a second hinge beside each lift motor, for a servo saver."""
    plain, base = bot.robot_xml, bot._base

    def xml(*a, **q):
        A, B, C = plain(*a, **q)
        for l in bot.LEGS: i = B.index(f'<joint name="leg_{l}.lift"'); j = B.index("/>", i) + 2; B = B[:j] + f'<joint name="{l}.give" {B[i:j].split(" ", 2)[2].split(" ref=")[0]} frictionloss="0" armature="0.000002" damping="0.002"/>' + B[j:]
        return A, B, C
    try: bot.robot_xml, bot._base = xml, _give; return bot.model(12, k, edge)
    finally: bot.robot_xml, bot._base = plain, base


def run(p, k=0, power="3A", secs=6.0, feel=None, spring=None, grip=None, toe=None, rotor=2.5e-4, lag=30, play=1.0, dx=0.0, record=None, sense_ms=40, chip=True, line_=None, hungry=1.0, far=0, crab=0.0, saver=None, fine=1, edge=0, stiff=False):
    """spring: SPRING's four numbers. toe: (N/mm, damping ratio) of a springy toe. The rest as in fast.run.
    line_: None steers by heading only; 'guess' also by the sideways place it works out from heading and steps; 'seen' by its true sideways place (a camera and a marker).
    far: stop after this many mm from standing and report the time. crab: degrees it aims off, to undo a sideways slide measured on an earlier run."""
    P = POWER[power]; m, _, trim = giving(k, edge) if saver else bot.model(12, k, edge); m.opt.timestep = .002 / fine; kg, strength, g, trim, _ = fast.spread(k, grip); m.geom_friction[:, 0] = g; m.dof_armature[6:] = rotor
    if saver: gv = np.array([m.jnt_dofadr[m.joint(f"{l}.give").id] for l in bot.LEGS]); gq = np.array([m.jnt_qposadr[m.joint(f"{l}.give").id] for l in bot.LEGS]); m.dof_armature[gv] = 2e-6; m.dof_damping[gv] = .002; m.dof_frictionloss[gv] = 0
    if dx: b0 = m.body("base").id; m.body_ipos[b0][0] += dx / 1000 * m.body_mass.sum() / m.body_mass[b0]
    toes = [m.geom(f"leg_{l}.toe").id for l in bot.LEGS]
    m.geom_solref[:] = [.004, 1] if stiff else [.02, 1]; m.geom_solimp[:, :3] = [.9, .95, .001]
    if toe: m.geom_solref[toes] = [-toe[0] * 1000 / .16, -2 * toe[1] * math.sqrt(toe[0] * 1000 / .16)]; m.geom_priority[toes] = 1; m.geom_friction[toes, 0] *= 1.2; m.geom_solimp[toes, :3] = [.95, .95, .001]
    else: m.geom_priority[toes] = 0
    d = mujoco.MjData(m); b = bot.Bot(12, m=m, d=d, stall=1.0, trim=trim); b.place(bot.middle(p[:16])); q0, dof, act = b.q, b.dof, b.act
    jl = [m.joint(f"leg_{l}.lift").id for l in bot.LEGS]; m.jnt_stiffness[:] = 0; m.dof_frictionloss[6:] = .008
    if saver: m.dof_frictionloss[gv] = 0
    if spring is not None:
        for i, j in enumerate(jl): s, rest = spring[i // 2], spring[2 + i // 2]; m.jnt_stiffness[j] = s / 1000 * 57.296; m.qpos_spring[m.jnt_qposadr[j]] = math.radians(rest); m.dof_frictionloss[m.jnt_dofadr[j]] = .008 + .1 * s / 1000 * max(0, 40 - rest)
    r = np.random.default_rng(900 + k); lagS = lag / 1000 * (1 if k == 0 else r.uniform(.7, 1.5)); zone = math.radians(fast.DEAD + play / 2) * (1 if k == 0 else r.uniform(.6, 1.6)); bias = r.normal(0, .7, 2) if k else np.zeros(2)
    kinds = [P.hips] * 4 + [P.lifts] * 4 + ["MG90S"] * 4; stallA = np.array([fast.STALL_A[q] for q in kinds]) * hungry; bot.FASTEST = 400 if P.hips != "DS919MG" else 600; m.dof_armature[dof] = rotor * np.array([fast.INERTIA[q] for q in kinds])
    for q, part, who in ((P.hips, "hip", 0), (P.lifts, "thigh", 0)): m.body_mass[[m.body(f"{l}_{part}").id for l in bot.LEGS]] += (fast.GRAMS[q] - 13.4) / 1000; cur = {q: None for q in set(kinds)}
    line = [b.rad(b.out)] * (round(lagS / .002 * fine) + 1); volt = P.volts; amps = .75; A, T, X, Z, guess, shaft, given, up, turned, last, rub, low_v = [], [], [], [], 0.0, 0.0, 0.0, 1.0, 0.0, b.pose()[2], set(), 9; seen = [np.zeros(4)] * (round(sense_ms / 20) + 1)
    total = round(((60 if far else max(secs, 4 / p[0])) + .3) / .02); wrong = r.normal(0, .05) if k else 0.0; line_far = None
    for i in range(total):
        x, y, h, u, z = b.pose(); turned += (h - last + 180) % 360 - 180; last = h; up = min(up, u); X.append((x, y, turned, z)); Z.append(d.geom_xpos[b.toe][:, 2] * 1000)
        guess += .02 * b.go * 2 * p[0] * p[3] * 1.05 * math.sin(math.radians(turned)); aim = crab if line_ is None else crab + float(np.clip(-.35 * (guess if line_ == 'guess' else y), -15, 15))
        if feel is not None: t4 = tilts(d); t4[:2] += bias + r.normal(0, .2, 2); t4[2:] += r.normal(0, 1, 2); seen.append(t4); tilt = seen.pop(0)
        if i >= 15: step(b, p, 1, tilt if feel is not None else (0, 0, 0, 0), feel if feel is not None else (0, 0, 0), float(np.clip((aim - turned - wrong * i * .02) * .12, -.9, .9)) if chip else 0.0)
        now = b.rad(b.out); a_, t_ = 0.0, np.zeros(12)
        if record is not None: record.append(d.qpos.copy())
        for s in range(10 * fine):
            line.append(now); e = line.pop(0) - d.qpos[q0]; e = np.sign(e) * np.maximum(np.abs(e) - zone, 0)
            if s % (5 * fine) == 0:
                volt += .4 * (max(3.2, P.volts - fast.OHM * amps - max(0, amps - P.amps)) - volt); low_v = min(low_v, volt); S = np.array([curve(q, volt) for q in kinds]); st = S[:, 0] * strength
                m.actuator_gainprm[act, 0], m.actuator_biasprm[act, 1] = st / .09, -st / .09; m.actuator_forcerange[act, 0], m.actuator_forcerange[act, 1] = -st, st; m.dof_damping[dof] = st / S[:, 1]
            d.ctrl[act] = d.qpos[q0] + e
            if saver: gx = d.qpos[gq]; d.qfrc_applied[gv] = -np.tanh(gx / .006) * saver[0] - saver[1] * gx; given = max(given, float(np.abs(gx).max()))
            mujoco.mj_step(m, d); shaft = max(shaft, float(np.abs(m.dof_armature[dof[4:8]] * d.qacc[dof[4:8]] - d.actuator_force[act[4:8]] + m.dof_damping[dof[4:8]] * d.qvel[dof[4:8]]).max()) if i > 40 else 0); t = np.abs(d.actuator_force[act]) / st; t_ += t / 10 / fine
            amps = float((bot.IDLE_A + stallA * strength * volt / 5 * t + bot.NOLOAD_A * np.minimum(np.abs(d.qvel[dof]) / S[:, 1], 1)).sum() + .75); a_ += amps / 10 / fine
        A.append(a_); T.append(t_)
        for c in range(d.ncon):
            q = max(d.contact[c].geom)
            if q not in b.toe: rub.add(m.geom(q).name)
        if u < .5: break
        if far and b.pose()[0] >= far: line_far = (i - 14) * .02; total = len(X); break
    m.jnt_stiffness[:] = 0; m.dof_frictionloss[6:] = .008; m.geom_solref[:] = [.02, 1]; m.geom_priority[toes] = 0
    if len(X) < total: return dict(shaft=shaft / fast.KG, given=0., time=99., off=0., peak100=max(A), lift=0., v=0., side=99., drift=99., up=up, peak=max(A), mean=float(np.mean(A)), load=1., hot=1., hips=1., lifts=1., rub=len(rub), low_v=low_v, over=1., over3=1., over36=1., bounce=99.)
    hz = max(4, round(50 / p[0])); z = np.array(Z)[115:]; z = z[len(z) % hz:]; lift = float((np.median(z.reshape(-1, hz, 4).max(1), 0) - np.percentile(z, 20, 0)).min())
    X, A, T = np.array(X), np.array(A), np.array(T); i0 = 115; s = (len(X) - 1 - i0) * .02; e, f = X[i0], X[-1]; rms = np.sqrt((T[i0:] ** 2).mean(0))
    B5 = np.convolve(A, np.ones(5) / 5, 'valid').max()
    return dict(shaft=shaft / fast.KG, given=math.degrees(given), time=line_far or 99., off=float(X[-1, 1] - X[0, 1]), peak100=float(B5), lift=lift, v=(f[0] - e[0]) / s, side=abs(f[1] - e[1]) / s, drift=float(np.abs(X[i0:, 2] - X[i0, 2]).max()), up=up, peak=float(A.max()), mean=float(A[i0:].mean()), load=float(T[i0:].max()), hot=float(rms.max()),
                hips=float(rms[:4].max()), lifts=float(rms[4:8].max()), rub=len(rub), low_v=low_v, over=float((A > P.amps).mean()), over3=float((A > 3).mean()), over36=float((A > 3.6).mean()), bounce=float(np.ptp(X[i0:, 3])))


if __name__ == "__main__":
    import json
    b = json.loads((fast.HERE / "best-12-3A.json").read_text())["p"] if (fast.HERE / "best-12-3A.json").exists() else [2.45, -11.21, 17.46, 18.89, 50.86, 15.35, .67, 393.54, 393.62, -172.08, 4.39, .6, .31, 3.86, .39, .48]
    p = np.array(b + [1, 0, 0]); show = lambda nm, r: print(nm, {a: round(float(v), 2) for a, v in r.items()})
    import time; t = time.time(); show("plain", run(p)); print(time.time() - t); show("fast.py", fast.run(12, np.array(b)))
    show("even", run(np.r_[p[:18], 1])); show("feel", run(p, feel=(.4, .4, 1))); show("feel wrong way", run(p, feel=(-.4, -.4, -1)))
    for s in (.3, .6, 1.0): show(f"spring {s}", run(p, spring=(s, s, -20, -20)))
    show("springy toe", run(p, toe=(2.0, .3)))
