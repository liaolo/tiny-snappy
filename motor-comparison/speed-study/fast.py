"""How fast can it go? The same robots as ../current-12-vs-16/bot.py, on simple12/next-model-2026-12-31, with a more honest servo:
the order arrives late, the servo has a dead band and gear play, and the 5 V sags with the current. Simulation only."""
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "current-12-vs-16"))
import bot  # noqa: E402

import os  # noqa: E402
bot.HERE, bot.WALL_G = (HERE / 'designs' / os.environ['DESIGN'], 1e-3) if os.environ.get('DESIGN') else (HERE, 5.7)      # DESIGN: another version, prepared by retest.py
#                    # this model has its board wall; 5.7 g more in the middle for the newest weight, 649 g with wires
KG = 0.0980665
# stall kg cm and s per 60 deg at 4.8 V and at 6 V, as the makers print them; real clones are often weaker, hence strength 0.7 to 1.15 in the varied robots
MOTORS = dict(MG90S=(1.8, .10, 2.2, .08), MG92B=(3.1, .13, 3.5, .08), MG90D=(2.1, .10, 2.4, .08), DS919MG=(1.5, .07, 1.7, .06))
GRAMS = dict(MG90S=13.4, MG92B=13.8, MG90D=13.0, DS919MG=12.5)
INERTIA = dict(MG90S=1.0, MG92B=1.4, MG90D=1.0, DS919MG=.6)      # times ROTOR; the DS919MG is coreless. Guesses
STALL_A = {k: .75 * v[0] / 1.8 * .10 / v[1] for k, v in MOTORS.items()}                 # at 5 V; assumed: MG90S 0.75 A, the others by torque x speed
ROTOR = 2.5e-4                                       # kg m2 at the horn: a 1 g, 5 mm rotor behind about 280:1 gears (estimate, 1.5 to 5 is possible). It decides how quickly a leg can turn round
LAG_MS, DEAD, PLAY, OHM = 30, .6, 1.0, .10           # order to motion; degrees the servo ignores; degrees of gear play; bank cable, plugs and board


def curve(kind, volt):
    a, b, c, d = MOTORS[kind]; u = (volt - 4.8) / 1.2; return (a + (c - a) * u) * KG, math.radians(60) / (b + (d - b) * u)


class Power:
    """volts at no load, amps it gives before its voltage collapses, motor in the four lifts (and knees), motor in the four hips"""
    def __init__(self, volts=5.0, amps=3.0, lifts="MG90S", hips="MG90S"): self.volts, self.amps, self.lifts, self.hips = volts, amps, lifts, hips


POWER = {"3A": Power(), "3.6A": Power(5, 3.6), "5A": Power(5, 5), "6V": Power(6, 5), "MG92B": Power(5, 5, "MG92B"), "MG92B-3A": Power(5, 3, "MG92B"), "ideal": Power(5, 99)}
for _n, _h, _l in (("B", "DS919MG", "MG90S"), ("C", "MG90S", "MG92B"), ("D", "DS919MG", "MG92B"), ("E", "MG90D", "MG90D")):
    POWER |= {_n + "3": Power(5, 3, _l, _h), _n + "5": Power(5, 5, _l, _h), _n + "6V": Power(6, 5, _l, _h)}


def spread(k, grip=None):
    kg, strength, g, trim, dx = bot.varied(k); return kg, strength, grip * (1 if k == 0 else g / .73) if grip else g, trim, dx


def run(n, p, w=1, k=0, power="3A", secs=6.0, grip=None, honest=True, edit=None, record=None, hold=True, dx=0.0, wide=False):
    """Speed over the last part of a run, after 2 s of getting going."""
    P = POWER[power]; m, _, trim = bot.model(n, k); kg, strength, g, trim, _ = spread(k, grip); m.geom_friction[:, 0] = g
    m.dof_armature[6:] = ROTOR if honest else 1e-4
    if dx: b0 = m.body("base").id; m.body_ipos[b0][0] += dx / 1000 * m.body_mass.sum() / m.body_mass[b0]
    if edit: edit(m)
    d = mujoco.MjData(m); b = bot.Bot(n, m=m, d=d, stall=1.0, trim=trim); b.place(bot.middle(p))
    kinds = ["MG90S"] * 4 + [P.lifts] * 4 + ["MG90S"] * 4 + ([P.lifts] * 4 if n == 16 else []); lo = np.array([curve(q, 5.0) for q in kinds]); stallA = np.array([STALL_A[q] for q in kinds])
    r = np.random.default_rng(900 + k); lag = LAG_MS / 1000 * (1 if k == 0 else r.uniform(.7, 1.5)) if honest else 0.0; zone = math.radians(DEAD + PLAY / 2) * (1 if k == 0 else r.uniform(.6, 1.6)) if honest else 0.0
    if P.lifts == "MG92B": m.body_mass[[m.body(f"{l}_{'thigh'}").id for l in bot.LEGS]] += .0004
    wait = round(lag / .002); line = [b.rad(b.out)] * (wait + 1); volt = P.volts; A, T2, T, X = [], np.zeros(b.N), [], []; up, turned, last = 1.0, 0.0, b.pose()[2]; amps = .75; low_v = P.volts; q0 = b.q; dof = b.dof; act = b.act; rubbed = set()
    total = round((max(secs, 4 / p[0]) + .3) / .02)
    for i in range(total):
        x, y, h, u, z = b.pose(); turned += (h - last + 180) % 360 - 180; last = h; up = min(up, u); X.append((x, y, turned, z))
        if i >= 15: bot.step(b, p, w, float(np.clip(-turned * .12, -.9, .9)) if w < 3 and hold else 0.0)
        now = b.rad(b.out)
        if record is not None: record.append(d.qpos.copy())
        a_ = 0.0; t_ = np.zeros(b.N)
        for s in range(10):
            line.append(now); want = line.pop(0); q = d.qpos[q0]; e = want - q
            if zone: e = np.sign(e) * np.maximum(np.abs(e) - zone, 0)
            if s % 5 == 0:
                over = max(0, amps - P.amps); volt += .4 * (max(3.2, P.volts - OHM * amps - 1.0 * over) - volt) if honest else 0; low_v = min(low_v, volt)   # past its limit a bank drops quickly
                S = np.array([curve(q_, volt) for q_ in kinds]) if honest else lo; st = S[:, 0] * strength
                m.actuator_gainprm[act, 0], m.actuator_biasprm[act, 1] = st / .09, -st / .09; m.actuator_forcerange[act, 0], m.actuator_forcerange[act, 1] = -st, st; m.dof_damping[dof] = st / S[:, 1]
            d.ctrl[act] = q + e; mujoco.mj_step(m, d); t = np.abs(d.actuator_force[act]) / st; t_ += t / 10
            amps = float((bot.IDLE_A + stallA * strength * volt / 5 * t + bot.NOLOAD_A * np.minimum(np.abs(d.qvel[dof]) / S[:, 1], 1)).sum() + .75); a_ += amps / 10
        A.append(a_); T.append(t_)
        for c in range(d.ncon):
            g_ = max(d.contact[c].geom)
            if g_ not in b.toe: rubbed.add(m.geom(g_).name)
        if u < .5: break
    if len(X) < total: return dict(v=0., side=99., turn=0., drift=99., up=up, peak=max(A), mean=float(np.mean(A)), load=1., hot=1., rub=len(rubbed), low_v=low_v, over=1., bounce=99.)
    X, A, T = np.array(X), np.array(A), np.array(T); i0 = 115; s = (len(X) - 1 - i0) * .02; e, f = X[i0], X[-1]
    return dict(v=(f[0] - e[0]) / s * (-1 if w == 2 else 1), side=abs(f[1] - e[1]) / s, turn=(f[2] - e[2]) / s * (-1 if w == 4 else 1), drift=float(np.abs(X[i0:, 2] - X[i0, 2]).max()), up=up, peak=float(A.max()), mean=float(A[i0:].mean()),
                load=float(T[i0:].max()), hot=float(np.sqrt((T[i0:] ** 2).mean(0)).max()), rub=len(rubbed), low_v=low_v, over=float((A > P.amps).mean()), bounce=float(np.ptp(X[i0:, 3])))


if __name__ == "__main__":
    import time
    for n in (12, 16):
        m = bot.model(n)[0]; print(n, "motors, g:", round(m.body_mass.sum() * 1000, 1))
        p = np.array(bot.G12["walk"] + ([5, 0, 5, 1, 0] if n == 16 else []))
        for h in (False, True): t = time.time(); r = run(n, p, honest=h); print("today's walk", "honest servo" if h else "simple servo", {a: round(float(v), 2) for a, v in r.items()}, round(time.time() - t, 2), "s")
    try: p = np.array(json.loads((HERE.parent / "current-12-vs-16/walks-12-walk.json").read_text())["p"])
    except FileNotFoundError: sys.exit()
    for h in (False, True): r = run(12, p, honest=h); print("video walk 12", h, {a: round(float(v), 2) for a, v in r.items()})
