"""Suspension: how hard the lift motors' shafts are hit, in kg cm.  A none, B soft toes, C helper spring, D servo saver, E B + C.   python suspension.py shock | walk
The floor and the printed leg are taken as hard and stiff here, so the blows are on the high side; compare the columns, not the exact numbers."""
import sys
from concurrent.futures import ProcessPoolExecutor

import mujoco
import numpy as np

import fast
import race
import sprint
from fast import bot

SAVER = (.098, .35); TOE = (4.0, .3); SPRING = (.2, .2, -20, -20)     # gives above 1 kg cm, then 0.06 kg cm a degree; N/mm; N mm a degree
KINDS = dict(A={}, B=dict(toe=TOE), C=dict(spring=SPRING), D=dict(saver=SAVER), E=dict(toe=TOE, spring=SPRING)); HARD = [.004, 1]


def drop(a):
    kind, k, mm = a; o = KINDS[kind]; m, stall, trim = sprint.giving(k) if "saver" in o else bot.model(12, k); m.opt.timestep = .00025; m.dof_armature[6:] = 2.5e-4; toes = [m.geom(f"leg_{l}.toe").id for l in bot.LEGS]
    m.geom_solref[:] = HARD; m.geom_solimp[:, :3] = [.9, .95, .001]; m.geom_priority[toes] = 0; m.jnt_stiffness[:] = 0
    if "toe" in o: m.geom_solref[toes] = [-TOE[0] * 1000 / .16, -2 * TOE[1] * np.sqrt(TOE[0] * 1000 / .16)]; m.geom_solimp[toes, :3] = [.95, .95, .001]; m.geom_priority[toes] = 1
    if "saver" in o: gv = np.array([m.jnt_dofadr[m.joint(f"{l}.give").id] for l in bot.LEGS]); gq = np.array([m.jnt_qposadr[m.joint(f"{l}.give").id] for l in bot.LEGS]); m.dof_armature[gv] = 2e-6; m.dof_damping[gv] = .002; m.dof_frictionloss[gv] = 0
    if "spring" in o:
        for l in bot.LEGS: j = m.joint(f"leg_{l}.lift").id; m.jnt_stiffness[j] = SPRING[0] / 1000 * 57.296; m.qpos_spring[m.jnt_qposadr[j]] = np.radians(SPRING[2])
    d = mujoco.MjData(m); b = bot.Bot(12, m=m, d=d, stall=stall, trim=trim); q = bot.STAND.copy(); q[8:10] = -168; b.place(q); d.qpos[b.root + 2] += mm / 1000; b.command(q); L, ac = b.dof[4:8], b.act[4:8]; top = 0.0; sink = 0.0
    for _ in range(round((np.sqrt(2 * mm / 9810) + .25) / .00025)):
        if "saver" in o: x = d.qpos[gq]; d.qfrc_applied[gv] = -np.tanh(x / .006) * SAVER[0] - SAVER[1] * x
        mujoco.mj_step(m, d); top = max(top, float(np.abs(m.dof_armature[L] * d.qacc[L] - d.actuator_force[ac] + m.dof_damping[L] * d.qvel[L]).max())); sink = min(sink, min([c.dist for c in d.contact] or [0]))
    m.opt.timestep = .002; m.geom_solref[:] = [.02, 1]; m.geom_priority[toes] = 0; m.jnt_stiffness[:] = 0; return top / fast.KG, -sink * 1000


def walk(a):
    f, kind, k, e = a; p, pw, _ = race.saved(f); return sprint.run(np.array(p), k, pw, secs=5, lag=40, fine=4, edge=e, stiff=True, **KINDS[kind])


if __name__ == "__main__":
    KS = range(200, 224)
    with ProcessPoolExecutor(6) as pool:
        for mm in (30, 100):
            for kind in KINDS: r = np.array(list(pool.map(drop, [(kind, k, mm) for k in KS]))); print(f"drop {mm} mm, {kind}: lift shaft usual {np.median(r[:, 0]):.1f} worst {r[:, 0].max():.1f} kg cm, toe presses in {np.median(r[:, 1]):.1f} mm", flush=True)
        for f in ("L3", "L36"):
            for e in (0, 5):
                for kind in KINDS:
                    R = list(pool.map(walk, [(f, kind, k, e) for k in KS])); g = lambda n: np.array([r[n] for r in R])
                    print(f"{f} {'5 mm edge' if e else 'flat'} {kind}: lift shaft usual {np.median(g('shaft')):.1f} worst {g('shaft').max():.1f} kg cm | {np.median(g('v')):.0f} mm/s, A {g('mean').mean():.2f} peak {np.median(g('peak')):.1f}/{g('peak').max():.1f}, lift load {g('lifts').mean() * 100:.0f}%, clearance {np.median(g('lift')):.1f}/{g('lift').min():.1f} mm, falls {(g('up') < .7).sum()}, saver gives {g('given').max():.0f} deg", flush=True)
