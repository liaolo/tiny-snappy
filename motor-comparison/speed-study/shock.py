"""How hard is the lift motors' last gear hit? kg cm at the shaft. Here the foot stands on a real spring instead of the simulator's own soft contact:
STIFF N/mm stands for everything that gives between the gear and the floor (leg, gears, toe, floor). Nobody has measured it, so it is swept.
python shock.py drop | walk | law"""
import math
import sys
from concurrent.futures import ProcessPoolExecutor

import mujoco
import numpy as np

import flow
import sprint
from fast import KG, bot, curve
import fast

DT = 5e-5; ROTOR = 2.5e-4
KINDS = dict(none={}, cap=dict(cap=(3.0, 1.25)), capthin=dict(cap=(3.0, 1.0)), capthick=dict(cap=(3.0, 1.5)), spring=dict(spring=(.2, -20)), saver=dict(saver=(.098, .35)), capsaver=dict(cap=(3.0, 1.25), saver=(.098, .35)), capspring=dict(cap=(3.0, 1.25), spring=(.2, -20)), soft95=dict(toe=(8.7, 1.45)), firm95=dict(toe=(14.0, .9)))        # toe: N/mm and mm before it is squashed flat; 12.6 N presses soft TPU 95A in 1.45 mm and stiffer kinds .9 mm (calculated by the design study)


class Feet:
    """Spring contact under each toe. cap: (N/mm, mm): that soft for the first mm, then as stiff as the rest."""
    def __init__(self, m, d, stiff, toe=None, cap=None, saver=None, spring=None, edge=None, damp=.15, **_):
        if toe: cap = (1 / (1 / toe[0] + 1 / stiff), toe[1] * (1 + toe[0] / stiff))          # the soft toe and everything else give one after the other
        self.m, self.d, self.edge = m, d, edge; self.k, self.saver = stiff * 1000, saver; self.k1, self.x1 = (cap[0] * 1000, cap[1] / 1000) if cap else (self.k, 0.0)
        self.toes = [m.geom(f"leg_{l}.toe").id for l in bot.LEGS]; self.V = []; self.c = 2 * damp * math.sqrt(min(self.k, 1e5) * .06); self.jac = np.zeros((3, m.nv)); self.top = np.zeros(4); self.deep = 0.0; self.stick = [None] * 4; self.high = [False] * 4; self.L = np.array([m.jnt_dofadr[m.joint(f"leg_{l}.lift").id] for l in bot.LEGS])
        for g in self.toes: i = m.geom_dataid[g]; self.V.append(m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i] + m.mesh_vertnum[i]].copy()); m.geom_contype[g] = 0
        if saver: self.gv = np.array([m.jnt_dofadr[m.joint(f"{l}.give").id] for l in bot.LEGS]); self.gq = np.array([m.jnt_qposadr[m.joint(f"{l}.give").id] for l in bot.LEGS]); m.dof_armature[self.gv] = 2e-6; m.dof_damping[self.gv] = .002; m.dof_frictionloss[self.gv] = 0
        if spring:
            for l in bot.LEGS: j = m.joint(f"leg_{l}.lift").id; m.jnt_stiffness[j] = spring[0] / 1000 * 57.296; m.qpos_spring[m.jnt_qposadr[j]] = math.radians(spring[1])

    def before(self, s):
        m, d = self.m, self.d; d.qfrc_applied[:] = 0
        for i, g in enumerate(self.toes):
            if s % 20 == 0: R = d.geom_xmat[g].reshape(3, 3); w = d.geom_xpos[g] + self.V[i] @ R.T; j = int(w[:, 2].argmin()); self.stick[i] = R.T @ (w[j] - d.geom_xpos[g])
            p = d.geom_xpos[g] + d.geom_xmat[g].reshape(3, 3) @ self.stick[i]; ground = 0.0
            if self.edge and p[0] * 1000 > self.edge[0]:
                into, under = p[0] - self.edge[0] / 1000, self.edge[1] / 1000 - p[2]
                if self.high[i] or under < min(into, .0015): ground = self.edge[1] / 1000 if under > -.0005 or self.high[i] else 0.0; self.high[i] = True        # it stands on the edge
                elif under > 0:                                                         # it bumped into the side: stopped, not lifted
                    mujoco.mj_jac(m, d, self.jac, None, p, m.geom_bodyid[g]); v = self.jac @ d.qvel; f = max(0.0, self.k1 * min(into, self.x1) + self.k * max(0, into - self.x1) + self.c * v[0]); d.qfrc_applied[:] += self.jac.T @ np.array([-f, 0, 0])
            else: self.high[i] = False
            x = ground - p[2]
            if x <= 0: continue
            x = min(x, .03); mujoco.mj_jac(m, d, self.jac, None, p, m.geom_bodyid[g]); v = self.jac @ d.qvel; f = self.k1 * min(x, self.x1) + self.k * max(0, x - self.x1); f = max(0.0, f - (self.c if x > self.x1 else .3 * self.c) * v[2]); self.deep = max(self.deep, x)
            t = math.hypot(v[0], v[1]); mu = m.geom_friction[g, 0] * f * math.tanh(t / .004) / max(t, 1e-9); d.qfrc_applied[:] += self.jac.T @ np.array([-mu * v[0], -mu * v[1], f])
        if self.saver: x = d.qpos[self.gq]; d.qfrc_applied[self.gv] += -np.tanh(x / .006) * self.saver[0] - self.saver[1] * x

    def after(self, act):
        """What passes through the last gear: the leg's side of the motor's own inertia."""
        d, m = self.d, self.m; self.top = np.maximum(self.top, np.abs(m.dof_armature[self.L] * d.qacc[self.L] - d.actuator_force[act] + m.dof_damping[self.L] * d.qvel[self.L]) / KG)

    def undo(self): self.m.geom_contype[self.toes] = 1; self.m.jnt_stiffness[:] = 0


def body(k, o): m, _, trim = sprint.giving(k) if "saver" in o else bot.model(12, k); kg, st, g, trim, _ = fast.spread(k); m.dof_armature[6:] = ROTOR; m.dof_frictionloss[6:] = .008; m.jnt_stiffness[:] = 0; m.geom_solref[:] = [.004, 1]; m.geom_priority[:] = 0; m.opt.timestep = DT; return m, st, trim


def drop(a):
    """Dropped standing, claws up, leaning up to 10 degrees any way, turning a little; the servos hold."""
    kind, stiff, mm, k = a; o = KINDS[kind]; m, st, trim = body(k, o); r = np.random.default_rng(5000 + k); d = mujoco.MjData(m); q = bot.STAND.copy(); q[8:10] = -168; b = bot.Bot(12, m=m, d=d, stall=1.0, trim=trim); b.place(q)
    lean, way = math.radians(10 * math.sqrt(r.random())), r.uniform(0, 2 * math.pi); d.qpos[b.root + 3:b.root + 7] = [math.cos(lean / 2), math.sin(lean / 2) * math.cos(way), math.sin(lean / 2) * math.sin(way), 0]; mujoco.mj_forward(m, d); d.qpos[b.root + 2] += mm / 1000 - b.low(); mujoco.mj_forward(m, d); b.command(q)
    t0, w0 = curve("MG90S", 5.0); t0 *= st; m.actuator_gainprm[b.act, 0], m.actuator_biasprm[b.act, 1] = t0 / .09, -t0 / .09; m.actuator_forcerange[b.act, 0], m.actuator_forcerange[b.act, 1] = -t0, t0; m.dof_damping[b.dof] = t0 / w0; f = Feet(m, d, stiff, **o); belly = 0
    for s in range(round((math.sqrt(2 * (mm + 15) / 9810) + .2) / DT)):
        f.before(s); mujoco.mj_step(m, d); f.after(b.act[4:8]); belly = max(belly, d.ncon)
    f.undo(); m.opt.timestep = .002; return f.top.max(), f.deep * 1000, belly > 0


class Slow(flow.Own):
    """flow.Own with the spring feet and 40 small steps for each of its own."""
    def __init__(self, k, q, kind="none", stiff=30, edge=None, **o):
        real = bot.model
        try:
            if "saver" in KINDS[kind]: made = sprint.giving(k); bot.model = lambda n, k, e=0: made
            super().__init__(k, q, **o)
        finally: bot.model = real
        self.m.geom_solref[:] = [.004, 1]; self.m.opt.timestep = DT; self.f = Feet(self.m, self.d, stiff, edge=edge, **KINDS[kind]); self.s = 0; self.real = mujoco.mj_step

    def tick(self, q):
        n = round(.002 / DT)

        def many(m, d):
            for _ in range(n): self.f.before(self.s); self.real(m, d); self.f.after(self.b.act[4:8]); self.s += 1
        try: mujoco.mj_step = many; return super().tick(q)
        finally: mujoco.mj_step = self.real


def walk(a):
    name, gait, style, kind, stiff, edge, k, secs = a; made = []

    class S(Slow):
        def __init__(self, *b, **c): super().__init__(*b, kind=kind, stiff=stiff, edge=(60, edge) if edge else None, **c); made.append(self)

        def tick(self, q):
            x = super().tick(q); self.n = getattr(self, "n", 0) + 1
            if self.n == 25: self.f.top[:] = 0                    # the first half second is it settling on its feet
            return x
    flow.SIMS["slow"] = S; r = flow.steady("slow", k, "forward", style, gait, secs=secs, lag=40, bank=5.0); s = made[0]; s.f.undo(); s.m.opt.timestep = .002; return s.f.top.max(), s.f.deep * 1000, r["v"], r["peak"], r["mean"], r["lift"], r["up"], r["lifts"]


if __name__ == "__main__":
    import json
    order = lambda p: [*p[:12], 1, *p[12:], 0, 0, 0]                # motion.h keeps the speed in thirteenth place
    mode = sys.argv[1]; KS = range(200, 248)
    with ProcessPoolExecutor(1) as pool:
        if mode == "drop":
            for mm in (30, 100):
                for kind in ("none", "soft95", "firm95", "saver"):
                    for stiff in ((3, 10, 30, 100, 300) if kind in ("none", "cap", "saver") else (10, 30, 100)):
                        R = np.array(list(pool.map(drop, [(kind, stiff, mm, k) for k in KS]))); print(f"drop {mm} mm {kind:9} {stiff:3} N/mm: usual {np.median(R[:, 0]):.1f}, 9 of 10 under {np.percentile(R[:, 0], 90):.1f}, worst {R[:, 0].max():.1f} kg cm | presses in {np.median(R[:, 1]):.1f} mm | body also hits the floor {int(R[:, 2].sum())}/48", flush=True)
        if mode == "walk":
            KS = range(200, 224); names = sys.argv[2:] or ["L3", "L36"]
            for n in names:
                f = fast.HERE / f"peak-{n}.json"; g = json.loads(f.read_text())["gait"] if f.exists() else order(json.loads((fast.HERE / f"sprint-{n}.json").read_text())["p"])
                for edge in (0, 5):
                    for kind, S in (("none", (3, 10, 30, 100)), ("soft95", (10, 30, 100)), ("firm95", (10, 30, 100)), ("saver", (30,))):
                        for st in S:
                            R = np.array(list(pool.map(walk, [(n, g, flow.QUICK, kind, st, edge, k, 4.0) for k in KS])))
                            print(f"{n} {'5 mm edge' if edge else 'flat     '} {kind:9} {st:3} N/mm: shaft usual {np.median(R[:, 0]):.1f}, worst {R[:, 0].max():.1f} kg cm | {np.median(R[:, 2]):.0f} mm/s, peak {np.median(R[:, 3]):.2f}/{R[:, 3].max():.2f} A, mean {R[:, 4].mean():.2f}, clearance {np.median(R[:, 5]):.1f}/{R[:, 5].min():.1f} mm, lift load {R[:, 7].mean() * 100:.0f}%, falls {(R[:, 6] < .7).sum()}", flush=True)
