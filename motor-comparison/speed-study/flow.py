"""The compiled movement code of firmware-sprint/ drives the robot in two simulations: "own" (fast.py's servo: late, dead band, gear play, sagging bank)
and "project" (simple12's walking test, orders 40 ms late). 649 g with wires. Electronics are in every current. Simulation only.
trial(sim, robot, plan, ...): plan is a list of things to do; it returns the current every 20 ms and where it went."""
import ctypes as ct
import math
import os
import sys

os.environ.setdefault("GRAMS", "624")
import mujoco
import numpy as np

import fast
from fast import bot, curve

sys.path.insert(0, str(fast.HERE / "firmware-sprint" / "sim"))
import walk as W  # noqa: E402

if os.environ.get("FLOW_LIB"): W.LIB = W.Path(os.environ["FLOW_LIB"])       # another build of the same code, for trying a change

FIELDS = "hz mid rear reach lift height duty hipRate liftRate arm rearLift rearHeight speed behind lean round across rearReach rearLate even soft spread guard".split()
WALK = dict(forward=0, backward=1, left=2, right=2); USUAL, HIGH, QUICK, SPRINT = range(4); _lib = None; GENTLE = int(os.environ.get("GENTLE", 0))


def lib():
    global _lib
    if _lib is None: _lib = W.lib(); assert _lib.gait_size() == len(FIELDS)
    return _lib


def put(style, walk, g): lib().set_gait(style, WALK[walk], (ct.c_float * 23)(*map(float, g)))


def table(style, walk): o = (ct.c_float * 23)(); lib().get_gait(style, WALK[walk], o); return np.array(o)


class Brain:
    """One robot's firmware."""
    def __init__(self, style, speed): self.L = lib(); self.a = self.L.make(); self.L.gentle(self.a, GENTLE) if GENTLE else None; self.L.sprint_on(self.a, 1); self.L.set_speed(self.a, speed); self.L.set_style(self.a, style); self.buf = (ct.c_float * 12)(); self.L.go(self.a, 0)
    def tick(self, rate): self.L.tick(self.a, self.buf, rate, 1); return np.array(self.buf)
    def crouch(self, walk): self.L.at(self.a, walk)
    def out(self): return np.array(self.buf)
    def still(self): return bool(self.L.still(self.a))
    def playing(self): i = self.L.playing(self.a); return W.NAMES[i] if i >= 0 else None


class Own:
    def __init__(self, k, q, hungry=1.0, lag=40, play=1.0, bank=3.0, grip=None, rotor=2.5e-4, edge=0):
        P = fast.Power(5, bank); m, _, trim = bot.model(12, k, edge); kg, self.strength, g, trim, _ = fast.spread(k, grip); m.geom_friction[:, 0] = g; m.dof_armature[6:] = rotor; m.dof_frictionloss[6:] = .008; m.jnt_stiffness[:] = 0
        m.geom_solref[:] = [.02, 1]; m.geom_solimp[:, :3] = [.9, .95, .001]; m.geom_priority[:] = 0; m.opt.timestep = .002
        r = np.random.default_rng(900 + k); late = lag / 1000 * (1 if k == 0 else r.uniform(.7, 1.5)); self.zone = math.radians(fast.DEAD + play / 2) * (1 if k == 0 else r.uniform(.6, 1.6))
        self.P, self.m, self.d, self.hungry = P, m, mujoco.MjData(m), hungry; self.b = bot.Bot(12, m=m, d=self.d, stall=1.0, trim=trim); self.b.place(np.r_[q, 0, 0, 0, 0]); self.line = [self.b.rad(self.b.out)] * (round(late / .002) + 1); self.volt, self.amps, self.load = 5.0, .75, np.zeros(12); self.low = 5.0

    def tick(self, q):
        b, m, d, P = self.b, self.m, self.d, self.P; now = b.rad(np.r_[q, 0, 0, 0, 0]); a_ = 0.0; t_ = np.zeros(12)
        for s in range(10):
            self.line.append(now); e = self.line.pop(0) - d.qpos[b.q]; e = np.sign(e) * np.maximum(np.abs(e) - self.zone, 0)
            if s % 5 == 0:
                self.volt += .4 * (max(3.2, P.volts - fast.OHM * self.amps - max(0, self.amps - P.amps)) - self.volt); self.low = min(self.low, self.volt); t0, w0 = curve("MG90S", self.volt); st = t0 * self.strength; self.w0, self.st = w0, st
                m.actuator_gainprm[b.act, 0], m.actuator_biasprm[b.act, 1] = st / .09, -st / .09; m.actuator_forcerange[b.act, 0], m.actuator_forcerange[b.act, 1] = -st, st; m.dof_damping[b.dof] = st / w0
            d.ctrl[b.act] = d.qpos[b.q] + e; mujoco.mj_step(m, d); t = np.abs(d.actuator_force[b.act]) / self.st; t_ += t / 10
            self.amps = float((bot.IDLE_A + self.hungry * bot.STALL_A * self.strength * self.volt / 5 * t + bot.NOLOAD_A * np.minimum(np.abs(d.qvel[b.dof]) / self.w0, 1)).sum() + .75); a_ += self.amps / 10
        self.load = t_; return a_

    def pose(self): return self.b.pose()
    def toes(self): return self.d.geom_xpos[self.b.toe][:, 2] * 1000
    def rubs(self): return {self.m.geom(g).name for c in range(self.d.ncon) for g in [max(self.d.contact[c].geom)] if g not in self.b.toe}


class Project:
    def __init__(self, k, q, hungry=1.0, lag=40, grip=None, edge=0, **_):
        C = W.C; W.D.use(""); self.m, self.stall, self.trim = C.robot(k=k); m = self.m; self.hungry = hungry; act = [m.actuator(i).name[:5] for i in range(m.nu)]; self.order = np.array([C.JOINTS.index(a) for a in act]); self.dof = np.array([m.jnt_dofadr[m.joint(a + "_joint").id] for a in act]); self.qa = np.array([m.jnt_qposadr[m.joint(a + "_joint").id] for a in act])
        self.d = d = mujoco.MjData(m); d.qpos[:7] = [0, 0, .2, 1, 0, 0, 0]; d.qpos[self.qa] = d.ctrl[:] = self.rad(q); mujoco.mj_forward(m, d); low = 9
        for g in range(m.ngeom):
            if m.geom_contype[g] and m.geom_bodyid[g]: i = m.geom_dataid[g]; v = m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i] + m.mesh_vertnum[i]]; low = min(low, (d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)[:, 2].min())
        d.qpos[2] -= low - .0005; self.toe = [m.geom(f"leg_{l}_toe").id for l in ("lm", "rm", "lr", "rr")]; self.line = [self.rad(q)] * (round(lag / 20) + 1); self.n = round(.02 / m.opt.timestep); self.load = np.zeros(12); self.low = 5.0

    def rad(self, q): return np.radians((np.asarray(q) + self.trim) * W.C.SIGN)[self.order]

    def tick(self, q):
        m, d, C = self.m, self.d, W.C; self.line.append(self.rad(q)); d.ctrl[:] = self.line[1]; self.line.pop(0); a = 0.0; t_ = np.zeros(12)
        for _ in range(self.n): mujoco.mj_step(m, d); t = np.abs(d.actuator_force) / self.stall; t_ += t / self.n; a += (C.IDLE_A + self.hungry * C.STALL_A * t + C.NOLOAD_A * np.minimum(np.abs(d.qvel[self.dof]) / C.NOLOAD, 1)).sum() / self.n
        self.load[self.order] = t_; return a + C.EXTRA_A

    def pose(self): w, x, y, z = self.d.qpos[3:7]; return self.d.qpos[0] * 1000, self.d.qpos[1] * 1000, math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))), 1 - 2 * (x * x + y * y), self.d.qpos[2] * 1000
    def toes(self): return self.d.geom_xpos[self.toe][:, 2] * 1000
    def rubs(self): return {self.m.geom(g).name for c in range(self.d.ncon) for g in [max(self.d.contact[c].geom)] if g not in self.toe}


SIMS = dict(own=Own, project=Project)


def steady(sim, k, walk, style=QUICK, gait=None, secs=5.0, speed=1.0, far=0, sit=False, record=None, **o):
    """A walk from its crouch (or the whole way from sitting), heading held by the gyroscope as in the firmware. far: until so many mm. Everything from the first tick is in the current."""
    if gait is not None: put(style, walk, gait)
    b = Brain(style, speed)
    if not sit: b.crouch(WALK[walk] + 1 if walk != "right" else 4); b.L.hold(b.a, 0, 0)
    q = b.tick(0.0); r = SIMS[sim](k, q, **o); A, X, Z, L, rub = [], [], [], [], set(); last = r.pose()[2]; turn = 0.0; up = 1.0; rate = 0.0; since = None; pace = []
    for _ in range(15): r.tick(q)
    b.L.play(b.a, walk.encode()); hz = table(style, walk)[0] * speed; n = max(4, round(50 / hz)); need = round(max(secs, 4 / hz) * 50) if not far else 10 ** 6; t = 0
    while True:
        A.append(r.tick(b.tick(rate))); x, y, h, u, z = r.pose(); step = (h - last + 180) % 360 - 180; last = h; turn += step; rate = step / .02; up = min(up, u); X.append((x, y, turn, z)); Z.append(r.toes()); L.append(r.load.copy()); t += 1
        if t % 3 == 0: rub |= r.rubs()
        if record is not None: record.append((r.d.qpos.copy(), b.out()))
        if since is None:
            if b.playing() == walk: since = t; b.L.told(b.a, 0, 0, turn, 0); b.L.hold(b.a, 1 if WALK[walk] < 2 else 0, turn)
            elif t > 1000: break
        else: pace.append(b.L.pace(b.a))
        if u < .5 or (since and (t - since >= need or (far and math.hypot(x - X[since - 1][0], y - X[since - 1][1]) >= far) or t - since > 90 * 50)): break
    X, A, Z, L = np.array(X), np.array(A), np.array(Z), np.array(L); s0 = since or 0; up_peak = float(A[:s0].max()) if sit and s0 else 0.0; A[:s0] = A[s0:s0 + 1] if sit and s0 else A[:s0]; i = min(s0 + round(max(1.0, 1.3 / hz) * 50), len(X) - 2); T = (len(X) - 1 - i) * .02; h = math.radians(X[s0 - 1 if s0 else 0][2]); d = X[-1] - X[i]; way = -1 if walk == "backward" else 1
    zz = Z[i:]; zz = zz[len(zz) % n:]; lift = np.median(zz.reshape(-1, n, 4).max(1), 0) - np.percentile(zz, 20, 0) if len(zz) >= n else np.zeros(4); c = np.convolve(A, np.ones(5) / 5, "valid"); rms = np.sqrt((L[i:] ** 2).mean(0)); g = X[-1] - X[s0]
    return dict(v=float((d[0] * math.cos(h) + d[1] * math.sin(h)) / T * way), side=float(abs(-d[0] * math.sin(h) + d[1] * math.cos(h)) / T), turn=float(d[2] / T * (-1 if walk == "right" else 1)), peak=float(A.max()), p100=float(c.max()), mean=float(A[i:].mean()), over3=float((A[s0:] > 3).mean()), over27=float((A[s0:] > 2.7).mean()), up=float(up), lift=float(lift.min()), hips=float(rms[:4].max()), lifts=float(rms[4:8].max()), rub=sorted(rub), low=r.low, time=(len(X) - s0) * .02, off=float(abs(-g[0] * math.sin(h) + g[1] * math.cos(h))), pace=float(np.mean(pace[50:] or [1])), done=bool(up > .5 and since is not None), ready=up_peak)


if __name__ == "__main__":
    import time
    for w, st in (("forward", USUAL), ("backward", USUAL), ("left", USUAL), ("forward", SPRINT)):
        for sim in SIMS:
            for k in (0, 205): t = time.time(); r = steady(sim, k, w, st); print(w, st, sim, k, {a: round(v, 2) if isinstance(v, float) else v for a, v in r.items()}, round(time.time() - t, 2), "s", flush=True)
