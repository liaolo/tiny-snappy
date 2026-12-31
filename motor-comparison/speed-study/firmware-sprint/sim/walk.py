"""Runs the firmware's own movement code (motion.h, place.h, compiled as a library) on the 24 varied simulated robots, step by step, so that steering by the
gyroscope closes the loop.   ../../../.venv/bin/python walk.py moves | steer | straight | turns | dock | floor      Nothing here was measured on a robot."""
import ctypes as ct
import importlib.util
import json
import multiprocessing as mp
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ORIGINAL = HERE.parents[3] / "simple12"                          # this is a copy: the robot's model stays where it was
sys.path.insert(0, str(ORIGINAL))
spec = importlib.util.spec_from_file_location("check_dock", ORIGINAL / "check-dock.py")
D = importlib.util.module_from_spec(spec); sys.modules["check_dock"] = D; spec.loader.exec_module(D)
C, mujoco = D.C, D.mujoco
LIB = HERE / "build" / "lib12.dylib"
WORKERS = int(os.environ.get("WORKERS", 4))
# The design of 30 December 2026: every part's printed weight, put where the part sits (shapes as in design-dock.json). OLD_WEIGHT=1: as before
if not os.environ.get("OLD_WEIGHT"):
    for _n, _g in json.loads((HERE / os.environ.get("WEIGHTS", "weights-2026-12-30.json")).read_text()).items():
        _v, _t, _, _c = C.PARTS[_n]; C.PARTS[_n] = (_v, _t, _g, _c)
    C.draft2._d2.clear(); C.GRAMS, C.COM, *_ = C.centre(C.HOME); C.draft2._d2.clear()
# GRAMS=602 BALANCE=3.9: another weight and balance as the CAD tool gives them, claws down and without the 25 g of wires; the difference goes into the body
if os.environ.get("GRAMS"): C.GRAMS = float(os.environ["GRAMS"]) + 25
if os.environ.get("BALANCE"): C.COM[0] = float(os.environ["BALANCE"]) * (C.GRAMS - 25) / C.GRAMS


def build():
    LIB.parent.mkdir(exist_ok=True)
    src = [HERE / "lib.cpp", *(HERE.parent / "tiny-snappy-12").glob("*.h")]
    if LIB.exists() and LIB.stat().st_mtime > max(p.stat().st_mtime for p in src): return
    subprocess.run(["c++", "-std=c++17", "-Wall", "-Wextra", "-O1", "-shared", "-fPIC", "-o", str(LIB) + ".new", str(HERE / "lib.cpp")], check=True)
    os.replace(str(LIB) + ".new", LIB)                       # another run may still be using the old one


def lib():
    l = ct.CDLL(str(LIB)); f = ct.c_float
    l.make.restype = ct.c_void_p
    for n in ("drop", "stop", "dock", "left_dock", "still", "posture", "playing"): getattr(l, n).argtypes = [ct.c_void_p]
    l.play.argtypes = [ct.c_void_p, ct.c_char_p]; l.go.argtypes = l.reset.argtypes = [ct.c_void_p, ct.c_int]
    l.hold.argtypes = [ct.c_void_p, ct.c_int, f]; l.learned.argtypes = [ct.c_void_p, f, f, f]; l.told.argtypes = [ct.c_void_p, f, f, f, ct.c_int]; l.order.argtypes = [ct.c_void_p, ct.c_int, f]
    l.where.argtypes = [ct.c_void_p, ct.POINTER(f)]; l.tick.argtypes = [ct.c_void_p, ct.POINTER(f), f, ct.c_int]; l.set_steer.argtypes = [ct.c_void_p, ct.POINTER(f), f]
    l.estimate.argtypes = l.pace.argtypes = [ct.c_void_p]; l.estimate.restype = l.pace.restype = f; l.sprint_on.argtypes = l.gentle.argtypes = l.at.argtypes = [ct.c_void_p, ct.c_int]
    l.set_speed.argtypes = [ct.c_void_p, f]; l.set_style.argtypes = [ct.c_void_p, ct.c_int]; l.set_gait.argtypes = l.get_gait.argtypes = [ct.c_int, ct.c_int, ct.POINTER(f)]
    return l


SPEED, STYLE = float(os.environ.get("SPEED", 1)), int(os.environ.get("STYLE", 0))      # share of the full speed; 0 the usual walks, 1 the high steps


class Robot:
    """One simulated robot running the firmware's movement code. grip: this floor's, as a share of the robot's own."""
    def __init__(self, k=0, grip=1.0, docked=False, gyro=None, speed=SPEED, style=STYLE, strength=1.0):
        """gyro: (zero left over, degrees a second; scale; noise per root hertz), or None for a perfect one."""
        self.gyro, self.rng, self.rate, self.force = gyro or (0, 1, 0), np.random.default_rng(k + 77), 0.0, None
        self.no_gyro = False
        self.m, self.stall, self.trim = C.robot(k=k)
        m = self.m
        m.geom_friction[:, 0] *= grip
        if strength != 1:                                      # of the servos, as a share of the robot's own
            self.stall *= strength; m.actuator_gainprm[:, 0] *= strength; m.actuator_biasprm[:, 1] *= strength; m.actuator_forcerange[:] *= strength; m.dof_damping[6:] *= strength
        act = [m.actuator(i).name[:5] for i in range(m.nu)]
        self.order = np.array([C.JOINTS.index(a) for a in act])
        self.dof = [m.jnt_dofadr[m.joint(a + "_joint").id] for a in act]
        self.L = lib(); self.a = self.L.make(); self.L.set_speed(self.a, speed); self.L.set_style(self.a, style); self.buf = (ct.c_float * 12)()
        if docked: self.L.reset(self.a, 1)
        self.L.go(self.a, 0)
        q = self.angles()
        self.d = d = mujoco.MjData(m)
        d.qpos[:7] = [0, 0, .2, 1, 0, 0, 0]
        d.qpos[[m.jnt_qposadr[m.joint(a + "_joint").id] for a in act]] = d.ctrl[:] = q
        mujoco.mj_forward(m, d)
        low = 9
        for g in range(m.ngeom):
            if m.geom_contype[g] and m.geom_bodyid[g]:
                i = m.geom_dataid[g]; v = m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i] + m.mesh_vertnum[i]]
                low = min(low, (d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)[:, 2].min())
        d.qpos[2] -= low - .0005
        self.n = round(.02 / m.opt.timestep)
        self.amps, self.up, self.pose, self.touch, self.t = [], 1.0, [], {}, 0
        self.toe = {m.geom(f"leg_{l}_toe").id for l in ("lm", "rm", "lr", "rr")}
        self.log = False
        for _ in range(15): self.tick()
        self.amps, self.up = [], 1.0

    def angles(self):
        if self.force is None:
            z, sc, n = self.gyro
            self.L.tick(self.a, self.buf, (self.rate + z) * sc + self.rng.normal(0, n * 5), not self.no_gyro)          # 50 samples a second: 25 Hz wide
        else: self.L.set_steer(self.a, self.buf, self.force)
        return np.radians((np.array(self.buf) + self.trim) * C.SIGN)[self.order]

    def tick(self):
        m, d = self.m, self.d
        d.ctrl[:] = self.angles()
        a = 0
        for _ in range(self.n):
            mujoco.mj_step(m, d)
            a += (C.IDLE_A + C.STALL_A * np.abs(d.actuator_force) / self.stall + C.NOLOAD_A * np.minimum(np.abs(d.qvel[self.dof]) / C.NOLOAD, 1)).sum() / self.n
        w, x, y, z = d.qpos[3:7]
        self.up = min(self.up, 1 - 2 * (x * x + y * y))
        yaw = np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
        old = self.pose[-1][2] if self.pose else yaw
        yaw = old + (yaw - old + 180) % 360 - 180
        self.rate = (yaw - old) / .02
        self.pose.append((d.qpos[0] * 1000, d.qpos[1] * 1000, yaw)); self.amps.append(a + C.EXTRA_A); self.t += .02
        if self.log:
            for c in range(d.ncon):
                g = max(d.contact[c].geom)
                if g not in self.toe: self.touch[m.geom(g).name] = self.touch.get(m.geom(g).name, 0) + 1

    def wait(self, most=12.0):
        for _ in range(round(most * 50)):
            self.tick()
            if self.L.still(self.a): return True
        return False

    def play(self, name): self.L.play(self.a, name.encode())
    def is_(self, name): return self.L.playing(self.a) == NAMES.index(name)
    def go(self, p): self.L.go(self.a, p)
    def stop(self): self.L.stop(self.a)
    def hold(self, way, at=0.0): self.L.hold(self.a, way, at)
    def told(self, x, y, h, learn=False): self.L.told(self.a, x, y, h, int(learn))
    def where(self):
        o = (ct.c_float * 6)(); self.L.where(self.a, o); return np.array(o)


NAMES = ["forward", "backward", "left", "right", "dance", "wave", "pinch", "claws_up", "claws_down", "look_up", "look_down"]


def j_moves(a):
    name, k = a
    r = Robot(k); r.go(1); r.wait(); r.log = True; s = len(r.amps)
    if name in ("up", "down"):
        if name == "up": r = Robot(k); r.log = True; s = len(r.amps); r.go(1); r.wait()
        else: r.go(0); r.wait()
    else:
        r.play(name)
        if name in NAMES[:5]:
            for _ in range(round(7.5 * 50)): r.tick()
            r.stop(); r.wait(); r.go(1); r.wait()
        else: r.wait(); r.go(1); r.wait()
    return r.up, max(r.amps[s:]), float(np.mean(r.amps[s:])), {t: n for t, n in r.touch.items()}, len(r.amps) - s


def j_switch(a):
    """Forward, left, backward, right, sit, each from the crouch of the last."""
    k = a; r = Robot(k); r.log = True
    for n in ("forward", "left", "forward", "right", "backward", "left", "backward"):
        r.play(n)
        for _ in range(20 * 50):
            r.tick()
            if r.is_(n): break
        for _ in range(100): r.tick()
    r.go(0); ok = r.wait()
    return r.up, max(r.amps), ok, r.touch


def j_steer(a):
    name, s, k = a
    r = Robot(k); r.force = s; r.play(name)
    while not r.is_(name): r.tick()
    for _ in range(100): r.tick()
    x0 = r.pose[-1]
    for _ in range(250): r.tick()
    x1 = r.pose[-1]; h = np.radians((x0[2] + x1[2]) / 2); dx, dy = x1[0] - x0[0], x1[1] - x0[1]
    return (x1[2] - x0[2]) / 5, (dx * np.cos(h) + dy * np.sin(h)) / 5, (-dx * np.sin(h) + dy * np.cos(h)) / 5, max(r.amps[-350:]), r.up


def j_straight(a):
    """Walks with the gyroscope holding the heading, or without. What it did: mm forward, mm left, degrees, for each stretch of 25 s at one grip."""
    name, hold, grip, k = a
    r = Robot(k, grip); r.play(name)
    while not r.is_(name): r.tick()
    p0 = r.pose[-1]; out = []; r.told(0, 0, p0[2]); r.hold(hold, p0[2])
    for i in range(round(25 * 50)):
        r.tick()
        if i % 250 == 249: out.append(r.pose[-1])
    P = np.array([p0, *out]); h = np.radians(p0[2]); d = P[:, :2] - p0[:2]
    return np.c_[d @ [np.cos(h), np.sin(h)], d @ [-np.sin(h), np.cos(h)], P[:, 2] - p0[2]].tolist(), r.up, max(r.amps[150:])


def order(r, kind, v, most=60):
    """An order with an amount, as the brain gives it: turn (degrees), walk, back (mm), line (x to stop at). It ends in the crouch."""
    if not r.L.order(r.a, ("", "turn", "walk", "back", "line").index(kind), float(v)): return False
    return r.wait(most)


def turn(r, deg): return order(r, "turn", deg)


def j_turn(a):
    deg, k = a
    r = Robot(k); r.go(2); r.wait(); p0 = r.pose[-1]; r.told(0, 0, p0[2]); turn(r, deg); p = r.pose[-1]
    return p[2] - p0[2] - deg, np.hypot(p[0] - p0[0], p[1] - p0[1]), max(r.amps), r.up


def summary(name, rows):
    t = {}
    for r in rows:
        for p, n in r[3].items(): t[p] = t.get(p, 0) + 1
    print(f"{name:11} falls {sum(r[0] < .7 for r in rows)}/24, most tilted {np.degrees(np.arccos(min(r[0] for r in rows))):.0f} deg, peak usual {np.mean([r[1] for r in rows]):.2f} worst {max(r[1] for r in rows):.2f} A | touched the floor besides toes:",
          ", ".join(f"{p} in {n}" for p, n in sorted(t.items(), key=lambda z: -z[1])[:5]) or "nothing", flush=True)


if __name__ == "__main__":
    build(); mode = sys.argv[1]; K = range(24)
    with mp.get_context("spawn").Pool(WORKERS) as pool:
        if mode == "moves":
            N = ["up", "down"] + NAMES; got = pool.map(j_moves, [(n, k) for n in N for k in K], chunksize=2)
            for i, n in enumerate(N): summary(n, got[i * 24:i * 24 + 24])
            got = pool.map(j_switch, K); summary("all in turn", got); print("came to rest:", sum(r[2] for r in got), "of 24")
        if mode == "steer":
            for n in ("forward", "backward"):
                for s in (-.9, -.6, -.3, 0, .3, .6, .9):
                    v = np.array(pool.map(j_steer, [(n, s, k) for k in K]))
                    print(f"{n} steer {s:+.1f}: turns {np.median(v[:, 0]):+.1f} ({v[:, 0].min():+.1f} to {v[:, 0].max():+.1f}) deg/s, ahead {np.median(v[:, 1]):.0f} ({v[:, 1].min():.0f} to {v[:, 1].max():.0f}) mm/s, left {np.median(v[:, 2]):+.1f} ({v[:, 2].min():+.1f} to {v[:, 2].max():+.1f}) mm/s, worst {v[:, 3].max():.2f} A, falls {(v[:, 4] < .7).sum()}", flush=True)
        if mode == "straight":                    # also writes what drift.py needs
            jobs = [(n, h, g, k) for n in ("forward", "backward") for h in (0, 1) for g in (.7, 1., 1.3) for k in K]
            got = pool.map(j_straight, jobs, chunksize=2); keep = {}
            for (n, h, g, k), r in zip(jobs, got): keep.setdefault(f"{n} {h}", {}).setdefault(str(k), {})[str(g)] = r[0]
            (HERE / "build" / "straight.json").write_text(json.dumps(keep))
            for n in ("forward", "backward"):
                for h in (0, 1):
                    e = np.array([r[0][-1] for (a_, b_, g, _), r in zip(jobs, got) if (a_, b_) == (n, h)])
                    A = [r[2] for (a_, b_, *_), r in zip(jobs, got) if (a_, b_) == (n, h)]
                    print(f"{n}, 25 s, {'gyroscope steers' if h else 'nobody steers'}: ahead {np.median(e[:, 0]):.0f} ({e[:, 0].min():.0f} to {e[:, 0].max():.0f}) mm, sideways {np.median(np.abs(e[:, 1])):.0f} (worst {np.abs(e[:, 1]).max():.0f}), heading off by {np.median(np.abs(e[:, 2])):.1f} (worst {np.abs(e[:, 2]).max():.1f}) deg, worst {max(A):.2f} A, falls {sum(r[1] < .7 for (a_, b_, *_), r in zip(jobs, got) if (a_, b_) == (n, h))}", flush=True)
        if mode == "turns":
            for deg in (5, 15, 45, 90, -90):
                v = np.array(pool.map(j_turn, [(deg, k) for k in K]))
                print(f"asked {deg:+} deg: off by {np.median(np.abs(v[:, 0])):.1f}, worst {np.abs(v[:, 0]).max():.1f} deg; moved {np.median(v[:, 1]):.0f}, worst {v[:, 1].max():.0f} mm; worst {v[:, 2].max():.2f} A", flush=True)
