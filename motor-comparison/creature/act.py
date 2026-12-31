"""A little scene for the 12-motor robot, played by the physics simulation: asleep, woken by a ball, startled, curious, playful.
   ../../.venv/bin/python act.py      -> act.npz (what film.py draws) and what it asked of the motors
Physics: legs, weights, floor, ball, motor strength and play as in the walking tests. Directed by hand: which movement comes when. Not an AI, not a real robot.
The joint limits and the three rules against parts touching are those of the sprint trial's motion.h; the walks are its table."""
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent; ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "simple12/firmware/sim"))
import walk as W

C, mujoco = W.C, W.mujoco
DT, BALL = .02, .019
LO = np.array([-26, -26, -15, -15, -10, -10, -10, -10, -180, -180, -48, -48.]); HI = np.array([8, 8, 45, 45, 85, 85, 80, 80, -20, -20, 0, 0.])
src = (ROOT / "motor-comparison/speed-study/firmware-sprint/tiny-snappy-12/gait.h").read_text().split("GAITS[")[1]
F = "hz mid rear reach lift height duty hipRate liftRate arm rearLift rearHeight speed behind lean round across rearReach rearLate even soft spread guard".split()
rows = [[float(x.replace("f", "")) for x in r.split(",")] for r in re.findall(r"\{([-\d.f, ]+)\}", src)]
G = [dict(zip(F, r + [1, 0, 0, 0, 0, 0][len(r) - 17:])) for r in rows]
GAIT = {"forward": (G[0], 1), "backward": (G[1], 2), "left": (G[2], 3), "right": (G[2], 4), "sprint": (G[9], 1)}
ease = lambda u: u * u * (3 - 2 * u)


def scene_xml(d2):
    """The usual robot, plus a ball and a screen whose picture can change."""
    plain = getattr(d2, "_plain_xml", d2.xml); d2._plain_xml = plain
    p, tri = C.PARTS["window"][:2]; p = np.asarray(p, float); lie = np.hypot(1, .507)          # the window's own curved glass is the screen that lights up
    uv = np.c_[(p[:, 1] + 34) / 68, .5 - (p[:, 2] - 95.8) * lie / 28.5]
    mesh = ('<texture name="face" type="2d" builtin="flat" rgb1="0 0 0" width="1088" height="456" nchannel="3"/><material name="face" texture="face" emission="1" specular="0" shininess="0"/>'
            f'<mesh name="face" inertia="shell" vertex="{" ".join(f"{v / 1000:.6g}" for v in (p + [.25, 0, .12]).ravel())}" texcoord="{" ".join(f"{v:.5f}" for v in uv.ravel())}" face="{" ".join(map(str, np.ravel(tri)))}"/>'
            '<texture name="wood" type="2d" builtin="flat" rgb1=".80 .70 .58" width="64" height="64"/><texture name="sky" type="skybox" builtin="gradient" rgb1=".95 .90 .82" rgb2=".80 .70 .58" width="256" height="256"/><material name="floor" rgba=".80 .70 .58 1" specular=".08" shininess=".2" reflectance=".05"/>')
    ball = f'<body name="ball" pos="0 0 -1"><freejoint/><inertial pos="0 0 0" mass=".004" diaginertia="6e-7 6e-7 6e-7"/><geom name="ball" type="sphere" size="{BALL}" contype="0" conaffinity="1" friction=".7 .001 .0001" rgba=".98 .76 .16 1"/><geom name="ball2" type="ellipsoid" size="{BALL * 1.012} {BALL * 1.012} .004" contype="0" conaffinity="0" rgba=".97 .97 .95 1" mass="0"/></body>'
    s = plain(True).replace("</asset>", mesh + "</asset>").replace("<freejoint/>", '<freejoint/><geom name="face" type="mesh" mesh="face" material="face" contype="0" conaffinity="0" mass="0"/>', 1).replace("</worldbody>", ball + "</worldbody>")
    s = s.replace('rgba=".9 .9 .88 1"', 'material="floor"').replace('<light pos="0.3 -0.3 1" dir="-.3 .3 -1"/>', '<light directional="true" pos=".5 -.6 1.6" dir="-.28 .34 -.9" diffuse=".62 .58 .52" specular=".25 .25 .25"/><light directional="true" pos="1 1 1" dir="-.7 -.5 -.5" diffuse=".2 .22 .26" specular="0 0 0" castshadow="false"/>')
    s = s.replace('size="9 9 .1"', 'size="24 24 .1"')
    return s.replace('<global offwidth="1600" offheight="1200"/><headlight ambient=".5 .5 .5"/>', '<global offwidth="1920" offheight="1080" fovy="30"/><quality shadowsize="8192" offsamples="8"/><headlight ambient=".42 .42 .43" diffuse=".18 .18 .18" specular="0 0 0"/><map znear=".05" zfar="30" shadowclip=".4"/>').replace("<visual>", '<statistic extent="1"/><visual>')


class Actor:
    """What the motors are told: a pose made of a few feelings (height, nose up, lean, twist, forward), with a walk laid over it."""
    def __init__(self):
        self.p = dict(lift=60., nose=0., lean=0., twist=0., surge=0., mid=-15., rear=14., al=-66., ar=-66., cl=0., cr=0., breath=2.5, look=0., down=0.)
        self.tw, self.t, self.walk, self.go, self.end, self.ph, self.pace = {}, 0., None, 0., True, 0., 1.
        self.mood, self.blinks = "asleep", []; self.out = self.pose(); self.lag = self.out.copy(); self.most = 0.

    def to(self, s, **k):
        for n, v in k.items(): self.tw[n] = (self.t, s, self.p[n], v)

    def pose(self):
        p = self.p; b = p["breath"] * np.sin(2 * np.pi * self.t / 2.6)
        q = np.empty(12); s = np.array([1, -1, 1, -1.])
        q[:4] = np.array([p["mid"], p["mid"], p["rear"], p["rear"]]) + p["surge"] + p["twist"] * s
        q[4:8] = p["lift"] + b + p["nose"] * np.array([-1, -1, 1, 1]) + p["lean"] * s
        q[8:] = p["al"] + b * .8, p["ar"] + b * .8, p["cl"], p["cr"]
        return q

    def step(self, buf):
        self.t += DT
        for n, (t0, s, a, b) in list(self.tw.items()):
            u = min((self.t - t0) / s, 1); self.p[n] = a + (b - a) * ease(u)
            if u >= 1: del self.tw[n]
        q = self.pose(); g = None
        if self.walk:
            g, w = GAIT[self.walk]; self.go = min(max(self.go + (-1 if self.end else 1) * DT * g["hz"] * self.pace, 0), 1); k = ease(self.go)
            leg = self.steps(g, w, k); q[:8] = q[:8] * (1 - k) + leg * k
            if self.end and self.go <= 0: self.walk = g = None
        self.limit(q, g); buf[:] = self.out.tolist()

    def steps(self, g, w, k):
        mid = np.array([g["mid"], g["mid"], g["rear"], g["rear"]]); q = np.r_[mid, g["lift"], g["lift"], g["lift"] + g["rearLift"], g["lift"] + g["rearLift"]]
        off = [0, g["across"], g["behind"] + g["rearLate"], g["across"] + g["behind"] + g["rearLate"]]
        self.ph = (self.ph + DT * g["hz"] * self.pace) % 1; du = g["duty"]
        for l in range(4):
            left = l % 2 == 0; way = 1 if w == 1 else -1 if w == 2 else -1 if (w == 3) == left else 1
            ph = (self.ph + off[l]) % 1
            if ph < du: along, up = 1 - 2 * ph / du, 0
            else: u = np.pi * (ph - du) / (1 - du); along, up = -np.cos(u), max(np.sin(u), 0) ** g["round"]
            reach = g["reach"] * (1 if l < 2 else g["rearReach"]); r = np.radians
            if g["even"] <= 0: q[l] -= reach * along * way
            else:
                a, c, to = np.sin(r(mid[l] - reach)), np.sin(r(mid[l] + reach)), -along if way < 0 else along
                q[l] += -(1 - g["even"]) * to * reach + g["even"] * (np.degrees(np.arcsin(np.clip((a + c) / 2 - to * (c - a) / 2, -1, 1))) - mid[l])
            q[4 + l] += g["height"] * up * (1 if l < 2 else g["rearHeight"])
            if g["lean"]:
                wide = (1 - du) / 2 + .08; o = abs(ph - (1 + du) / 2); far = min(o, 1 - o)
                if far < wide: q[7 - l] += g["lean"] * .5 * (1 + np.cos(np.pi * far / wide))
        return q

    def limit(self, q, g):
        o, l = self.out, self.lag; hi_, lo_ = lambda j: max(o[j], l[j]), lambda j: min(o[j], l[j])
        for j in (2, 3, 0, 1, 4, 5, 6, 7, 8, 9, 10, 11):
            most = (200 if j >= 8 else min(g["hipRate" if j < 4 else "liftRate"], 400) if g else 400) * DT; lo, hi = LO[j], HI[j]
            if j in (2, 3):
                if max(hi_(0), hi_(1)) > -2: lo = -4
                if hi_(j + 4) > 55: hi = 27
            elif j < 2:
                if min(lo_(2), lo_(3)) < -4: hi = -2
            elif j in (6, 7):
                if hi_(j - 4) > 27: hi = 55
            elif j in (8, 9):
                if min(lo_(10), lo_(11)) < -1: l[j] += np.clip(o[j] - l[j], -4, 4); continue
            elif j >= 10: lo = 0 if lo_(21 - j) < -1 else -48 if lo_(j - 2) >= -140.5 else -18
            o[j] = np.clip(o[j] + np.clip(np.clip(q[j], lo, hi) - o[j], -most, most), LO[j], HI[j]); l[j] += np.clip(o[j] - l[j], -4, 4)


class Mover:
    def __init__(self, a): self.a = a
    def make(self): return 0
    def __getattr__(self, n): return lambda *a: 0
    def tick(self, a, buf, rate, gyro): self.a.step(buf)


class Show:
    def __init__(self, k=0):
        d2 = C.draft2; x = scene_xml(d2); d2.xml = lambda *_: x; d2._d2.clear()
        self.a = Actor(); old, W.lib = W.lib, lambda: Mover(self.a)
        try: self.r = W.Robot(k)
        finally: W.lib = old
        m, d = self.r.m, self.r.d; b = m.body("ball").id; j = m.body_jntadr[b]; self.bq, self.bv = m.jnt_qposadr[j], m.jnt_dofadr[j]
        m.geom_contype[m.geom("ball").id] = 1; m.body_contype[b] = 1; m.dof_damping[self.bv:self.bv + 6] = [.004] * 3 + [2e-7] * 3
        d.qpos[self.bq:self.bq + 3] = .9, .5, BALL; d.qvel[self.bv:self.bv + 6] = 0
        self.rows, self.notes, self.a.t = [], [], 0.; self.r.amps, self.r.up = [], 1.

    def ball(self): return self.r.d.qpos[self.bq:self.bq + 3] * 1000

    def seen(self):
        """The ball from his nose: mm ahead, mm to the left."""
        x, y, h = self.r.pose[-1]; h = np.radians(h); dx, dy = self.ball()[:2] - (x, y); return dx * np.cos(h) + dy * np.sin(h), -dx * np.sin(h) + dy * np.cos(h)

    def wait(self, s, until=None):
        for _ in range(round(s / DT)):
            self.r.tick(); a = self.a; self.rows.append((self.r.d.qpos.copy(), MOODS.index(a.mood), a.p["look"], a.p["down"], any(0 <= a.t - b < .13 for b in a.blinks)))
            if until and until(): return True
        return False

    def go(self, walk, s, pace=1., until=None):
        a = self.a; a.walk, a.end, a.pace, a.go, a.ph = walk, False, pace, 0., 0.; self.wait(s, until); a.end = True; self.wait(2.5, lambda: a.walk is None); print(f"{a.t:5.1f} after {walk}: ball {self.seen()}")

    def say(self, what): self.notes.append((self.a.t, what))
    def blink(self, *after): self.a.blinks += [self.a.t + x for x in after]


MOODS = ["default", "happy", "sad", "angry", "surprised", "sleepy", "focus", "asleep", "love"]


def play(k=0, roll=(-.70, -.329), near=178, press=-58, catch=165):
    s = Show(k); a, d = s.a, s.r.d
    # 1. asleep; a ball rolls in and bumps his claw
    a.p["breath"] = 4.; s.say("snore"); s.wait(1.5)
    d.qpos[s.bq:s.bq + 3] = .62, .26, BALL; d.qvel[s.bv:s.bv + 2] = roll
    hit = lambda: any({s.r.m.geom(int(g)).name for g in c.geom} & {"ball"} and not {s.r.m.geom(int(g)).name for g in c.geom} & {"floor"} for c in d.contact[:d.ncon])
    print("bump", s.wait(3.5, hit), a.t, s.seen())
    # 2. wakes, drowsy, then sees it: jumps
    s.wait(.35); a.mood = "sleepy"; s.say("huh"); a.to(.5, lift=52, breath=1.2); s.wait(.7); a.mood = "default"; s.blink(.1, .38); s.wait(.75)
    a.mood = "surprised"; s.say("eek"); a.to(.16, lift=30, nose=5, al=-174, ar=-174, breath=.4); s.wait(.35); s.go("backward", 1.5); a.to(.3, lift=38, nose=0, breath=.8); s.wait(.5); s.blink(0, .3); s.wait(.5)
    # 3. what is that? tilts one way, then the other
    a.mood = "default"; s.say("hm"); a.to(.35, lean=11, twist=4, al=-92, ar=-172, down=1.5); s.wait(.95); s.say("hm2"); a.to(.4, lean=-11, twist=-4, al=-172, ar=-92); s.blink(.5); s.wait(1.05); a.to(.3, lean=0, twist=0, al=-98, ar=-98)
    # 4. creeps up to it, low, and gives it a pat
    a.mood = "focus"; s.wait(.35); s.go("forward", 6, 1., lambda: s.seen()[0] < near); side = "ar" if s.seen()[1] < 0 else "al"
    a.to(.5, lift=48, nose=-5, surge=6, down=2.5, **{side: -116}); s.wait(.8); s.say("oo"); s.blink(.05); s.wait(.35)
    a.to(.12, surge=11, **{side: press}); s.wait(.45); print("pat", side, a.t, s.seen(), d.qvel[s.bv:s.bv + 2])
    # 5. it rolls! joy: rump wiggle, then after it
    a.mood = "surprised"; a.to(.2, lift=34, nose=3, surge=0, al=-172, ar=-172, down=0); s.say("ooh"); s.wait(.6); a.mood = "happy"; s.say("giggle"); a.to(.25, lift=44, nose=-9); s.wait(.25)
    for i in range(6): a.to(.13, twist=7 * (-1) ** i, lean=3 * (-1) ** i); s.wait(.14)
    a.to(.12, twist=0, lean=0, nose=0, al=-175, ar=-175); s.wait(.14); s.say("whee"); s.go("sprint", 4.5, 1., lambda: s.seen()[0] < catch)
    # 6. got it: a little dance, claws snapping in turn
    a.to(.3, lift=36, al=-170, ar=-95); s.wait(.3); s.say("song")
    for i in range(6):
        o = (-1) ** i; a.to(.3, lean=10 * o, twist=5 * o, lift=33, al=-172 if o > 0 else -98, ar=-98 if o > 0 else -172); s.wait(.17); a.to(.13, lift=40); s.wait(.17)
    a.to(.25, lean=0, twist=0, lift=36, al=-105, ar=-105); s.wait(.3)
    for c in ("cl", "cr", "cl"): a.to(.12, **{c: -40}); s.say("snip"); s.wait(.2); a.to(.12, **{c: 0}); s.wait(.26)
    # 7. notices you, waves, settles
    a.mood = "default"; a.to(.4, twist=8, look=2.5, nose=7, al=-100, ar=-100); s.blink(.5); s.say("hm"); s.wait(.95); a.mood = "love"; s.say("love"); a.to(.5, al=-176, look=1); s.wait(.55)
    for i in range(5): a.to(.26, al=-150 if i % 2 == 0 else -178, lean=3 * (-1) ** i); s.wait(.27)
    a.mood = "happy"; a.to(.6, al=-72, ar=-72, lift=46, lean=0, twist=6, nose=4, breath=2); s.wait(2.2)
    return s


if __name__ == "__main__":
    s = play(); r = s.r; A = np.array(r.amps)
    np.savez_compressed(HERE / "act.npz", q=np.array([x[0] for x in s.rows]), mood=[x[1] for x in s.rows], look=[x[2] for x in s.rows], down=[x[3] for x in s.rows], blink=[x[4] for x in s.rows], when=[n[0] for n in s.notes], what=[n[1] for n in s.notes], amps=A[-len(s.rows):])
    print(f"{len(s.rows) * DT:.1f} s, upright at worst {r.up:.2f}, mean {A.mean():.1f} A, peak {A.max():.1f} A")
