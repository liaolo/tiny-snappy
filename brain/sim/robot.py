"""A simulated Tiny Snappy with 12 servos, for the brain program to talk to. Needs the project's .venv (MuJoCo) and a C++ compiler.
   ../../.venv/bin/python robot.py [--dock] [--at x,y,degrees] [--number 0-23]     prints its addresses, then runs until its input closes

Real: the robot's own program (simple12/firmware/tiny-snappy-12), compiled unchanged. It answers every web request and moves every servo.
Pretended: the chip around it (shim/), the legs, floor and pictures (MuJoCo), the camera's lens, the head's addresses (head.h, rewritten here), WiFi.
Not in it: sound quality, servo heat, a weak power bank, glare and blur, the dock's raised pad. So a good result here is not a test of the real robot."""
import argparse
import ctypes as ct
import io
import json
import math
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(ROOT / "simple12/firmware/sim"), str(ROOT / "brain")]
INO = ROOT / "simple12/firmware/tiny-snappy-12"
BUILD = ROOT / ".work/brain-sim"
import walk as W                                                    # the robot's body as the walking tests use it
from snappy.dock import CAM_X, CAM_Z, FACE, FRONT, PER_RADIAN

C, mujoco = W.C, W.mujoco
TAG = [0x00, 0x14, 0x70, 0x3a, 0x14, 0x30, 0x10, 0x00]             # AprilTag 36h11 number 7, a row a number, black = 0
EDGE = np.array([(70, 29.1), (66.2, 30), (62.6, 32.8), (59.4, 37.2), (56.8, 42.9), (55, 49.8), (54.1, 57.2), (54, 61), (54, 90)]
                + [(24 + 30 * math.cos(t), 90 + 30 * math.sin(t)) for t in np.linspace(.1, math.pi / 2 - .01, 12)])       # half the red sign's width at each height


def compiled(INO=INO, BUILD=BUILD):
    """The robot's program as a library (INO: the folder it is in, for trying a changed copy; that one needs a BUILD folder of its own). Arduino puts the forward declarations in by itself; here -> functions are defined before use in the .ino."""
    lib = BUILD / "board.dylib"
    src = [HERE / "board.cpp", *(HERE / "shim").rglob("*.h"), *(p for p in INO.glob("*.h") if "secrets" not in p.name), INO / "tiny-snappy-12.ino"]
    if not lib.exists() or lib.stat().st_mtime < max(p.stat().st_mtime for p in src):
        BUILD.mkdir(parents=True, exist_ok=True)
        for p in src:
            if p.parent == INO and p.suffix == ".h" and p.name != "head.h": (BUILD / p.name).write_bytes(p.read_bytes())
        for n in ("head.h", "wifi-secrets.h"): (BUILD / n).write_bytes((HERE / "shim" / n).read_bytes())
        (BUILD / "ino.cpp").write_text("#include <Arduino.h>\n" + (INO / "tiny-snappy-12.ino").read_text())
        (BUILD / "board.cpp").write_bytes((HERE / "board.cpp").read_bytes())
        subprocess.run(["c++", "-std=c++17", "-O1", "-w", "-shared", "-fPIC", "-I", str(HERE / "shim"), "-o", str(lib) + ".new", str(BUILD / "board.cpp")], check=True, stdin=subprocess.DEVNULL)
        Path(str(lib) + ".new").replace(lib)
    L = ct.CDLL(str(lib))
    L.b_step.argtypes = [ct.c_float, ct.POINTER(ct.c_float)]
    return L


def scenery(dock, things):
    """Things to look at. None of them can be touched."""
    f = lambda *v: " ".join(f"{x / 1000:.6g}" for x in v)
    n, front, back = len(EDGE), [], []
    left, right = [(y, z) for y, z in EDGE], [(-y, z) for y, z in EDGE]
    v = [(x, y, z) for x in (FRONT, FRONT + 14) for y, z in left + right]
    t = []
    for i in range(n - 1):
        a, b, c, d = i, i + 1, n + i, n + i + 1
        t += [(a, b, c), (b, d, c)]; t += [(a + 2 * n, c + 2 * n, b + 2 * n), (b + 2 * n, c + 2 * n, d + 2 * n)]
        t += [(a, a + 2 * n, b), (b, a + 2 * n, b + 2 * n), (c, d, c + 2 * n), (d, d + 2 * n, c + 2 * n)]
    a, c = n - 1, 2 * n - 1
    t += [(a, a + 2 * n, c), (c, a + 2 * n, c + 2 * n)]
    mesh = f'<mesh name="sign" vertex="{" ".join(f(*p) for p in v)}" face="{" ".join(str(i) for q in t for i in q)}" inertia="shell"/>'
    box = lambda x, y, z, a, b, c, rgb: f'<geom type="box" pos="{f(x, y, z)}" size="{f(a, b, c)}" rgba="{rgb} 1" contype="0" conaffinity="0" mass="0"/>'
    red, black, white = ".69 .15 .14", ".1 .1 .11", ".83 .83 .81"
    s = f'<geom type="mesh" mesh="sign" rgba="{red} 1" contype="0" conaffinity="0" mass="0"/>'
    s += box(FRONT - .1, 0, 75, .3, 41.8, 41.8, white) + box(FRONT - .4, 0, 75, .4, 40.3, 40.3, black) + box(FRONT - .5, 0, 75, .7, 37.5, 37.5, white)
    for r, row in enumerate(TAG):
        for k in range(8):
            if not row >> (7 - k) & 1: s += box(FRONT - .8, 30 - 7.5 * (k + .5), 105 - 7.5 * (r + .5), .8, 3.76, 3.76, black)
    s += box(FRONT + 4, 0, 14.5, 3, 95, 14.5, black)
    x, y, h = dock
    world = f'<body name="dock" pos="{f(x, y, 0)}" euler="0 0 {math.radians(h):.6g}">{s}</body>'
    for x, y, a, b, c, rgb in things: world += box(x, y, c, a, b, c, rgb)
    return mesh, world


ROOM = [(2600, 0, 20, 3000, 3000, ".80 .78 .74"), (0, 2600, 3000, 20, 3000, ".76 .78 .80"), (0, -2600, 3000, 20, 3000, ".78 .80 .76"), (-2600, 0, 20, 3000, 3000, ".82 .80 .76"),
        (430, 40, 60, 60, 70, ".16 .35 .72"), (900, 700, 120, 120, 200, ".20 .52 .30"), (300, 1100, 200, 90, 260, ".50 .36 .22"), (-200, -900, 100, 160, 110, ".85 .70 .22")]


class _Mover:
    """Stands where walk.py expects its movement library: the servo angles come from the robot's own program instead."""
    def __init__(self, sim): self.sim = sim
    def make(self): return 0
    def __getattr__(self, name): return lambda *a: 0
    def tick(self, a, buf, rate, gyro): self.sim.on = self.sim.board.b_step(rate, buf)


class Sim(W.Robot):
    def __init__(self, k=0, dock=(0, 0, 0), things=ROOM, docked=False, looks=True, at=(0, 0, 0)):
        d2 = C.draft2
        mesh, world = scenery(dock, things)
        plain = getattr(d2, "_plain_xml", d2.xml); d2._plain_xml = plain
        d2.xml = lambda *_: (plain(looks).replace("</asset>", mesh + "</asset>").replace('<geom name="floor"', world + '<geom name="floor"').replace(".9 .9 .88 1", ".55 .47 .38 1")
                             .replace("<visual>", '<statistic extent="1"/><visual><map znear="0.003" zfar="12"/>'))
        d2._d2.clear()
        self.board, self.on, self.weak = compiled(), 0, None
        self.board.b_start(int(docked))
        self.out = ct.create_string_buffer(6000)
        old, W.lib = W.lib, lambda: _Mover(self)
        try: super().__init__(k)
        finally: W.lib = old
        self.gain, self.bias = self.m.actuator_gainprm[:, 0].copy(), self.m.actuator_biasprm[:, 1].copy()
        self.base = self.m.body("base_link").id
        self.m.geom_group[self.m.geom_bodyid == self.base] = 1        # the body is left out of the nose's own pictures: its camera hole is another model's
        d, a = self.d, math.radians(at[2])
        d.qpos[:2] = at[0] / 1000, at[1] / 1000; d.qpos[3:7] = [math.cos(a / 2), 0, 0, math.sin(a / 2)]
        self.pose = [(at[0], at[1], at[2])]; mujoco.mj_forward(self.m, d)

    def angles(self):
        q = super().angles()
        now = np.array([self.on >> int(j) & 1 for j in self.order], bool)
        if self.weak is None or (now != self.weak).any():             # a servo without pulses is limp: only its gears hold it back a little
            if hasattr(self, "gain"):
                f = np.where(now, 1, .08); self.m.actuator_gainprm[:, 0], self.m.actuator_biasprm[:, 1] = self.gain * f, self.bias * f; self.weak = now
        return q

    def ask(self, how, path, query=""):
        code = self.board.b_ask(int(how == "POST"), path.encode(), query.encode(), self.out, len(self.out))
        return code, self.out.value.decode()

    def lens(self, d=None):
        """The camera's place (mm) and its axes: ahead, left, up. CAM_X and CAM_Z are its place in the walking crouch."""
        d = d or self.d
        R = d.xmat[self.base].reshape(3, 3)
        return d.xpos[self.base] * 1000 + R @ [CAM_X, 0, LENS_Z], R


LENS_Z = CAM_Z + 4.5 - CAM_X * math.sin(math.radians(3.2))            # the body's middle sinks 4.5 mm in the crouch and its nose rises 3.2 degrees


class Camera:
    """Pictures from the nose. All of it belongs to one thread."""
    W, H = 900, 1200
    def __init__(self, m, lens=1.0):
        self.f = PER_RADIAN * lens                                    # lens: a share, how far the real one is off
        self.m, self.r = m, mujoco.Renderer(m, self.H, self.W)
        self.maps = {}
        self.half = math.tan(math.radians(57.5))                      # half the height of the flat picture that the lens is bent from
        self.opt = mujoco.MjvOption(); self.opt.geomgroup[1] = 0

    def flat(self, d, pos, R):
        self.r.update_scene(d, scene_option=self.opt)
        for c in self.r.scene.camera:
            c.pos[:], c.forward[:], c.up[:] = pos / 1000, R[:, 0], R[:, 2]
            n = c.frustum_near
            c.frustum_top, c.frustum_bottom, c.frustum_center = n * self.half, -n * self.half, 0
            c.frustum_width = 0                                       # then the picture's own shape counts
        return self.r.render()

    def frame(self, d, pos, R, big=False):
        """An upright picture through a 120 degree lens, 480 x 640 or 1200 x 1600."""
        im = self.flat(d, pos, R)
        w, h = (1200, 1600) if big else (480, 640)
        if big not in self.maps:
            x, y = np.meshgrid((np.arange(w) + .5 - w / 2) * 640 / h, (np.arange(h) + .5 - h / 2) * 640 / h)
            r = np.hypot(x, y) + 1e-9; k = np.tan(r / self.f) / r / self.half * self.H / 2
            u, v = x * k + self.W / 2 - .5, y * k + self.H / 2 - .5
            self.maps[big] = (u, v)
        u, v = self.maps[big]
        a, b = np.clip(u.astype(int), 0, self.W - 2), np.clip(v.astype(int), 0, self.H - 2); fu, fv = (u - a)[..., None], (v - b)[..., None]
        im = im.astype(np.float32)
        return ((im[b, a] * (1 - fu) + im[b, a + 1] * fu) * (1 - fv) + (im[b + 1, a] * (1 - fu) + im[b + 1, a + 1] * fu) * fv).clip(0, 255).astype(np.uint8)


class World:
    """The robot in real time, at two web addresses, as brain/snappy/robot.py expects them."""
    def __init__(self, **how):
        from snappy import fakes
        self.sim = Sim(**how)
        self.lock, self.log, self.running, self.wifi, self.big_s = threading.Lock(), [], True, True, .5
        self.t0 = time.monotonic()
        self.asked, self.photo = [], None                             # one picture at a time, made by one thread
        self.want, self.have = threading.Event(), threading.Condition()
        self.sound, self.spoken, self.listening = b"", [], False
        for f in (self.live, self.see): threading.Thread(target=f, daemon=True).start()
        self.body, self.head = fakes.serve(self.answer), fakes.serve(self.answer_head)

    def live(self):
        due = time.monotonic()
        while self.running:
            with self.lock:
                s = self.sim; s.tick()
                self.log.append((time.monotonic(), *s.pose[-1], bin(s.on).count("1"), float(np.abs(s.d.qvel[6:]).max()), s.amps[-1]))
            due += .02
            if due > time.monotonic(): time.sleep(due - time.monotonic())
            elif time.monotonic() - due > .5: due = time.monotonic()

    def see(self):
        cam, d = Camera(self.sim.m), mujoco.MjData(self.sim.m)
        while self.running:
            if not self.want.wait(.2): continue
            self.want.clear()
            with self.have: jobs, self.asked = self.asked, []
            for j in jobs:
                with self.lock: mujoco.mj_copyData(d, self.sim.m, self.sim.d)
                pos, R = self.sim.lens(d); im = cam.frame(d, pos, R, j["big"])
                with self.have: j["im"] = im; self.have.notify_all()

    def picture(self, big=False):
        j = {"big": big}
        with self.have:
            self.asked.append(j); self.want.set()
            return j["im"] if self.have.wait_for(lambda: "im" in j, 5) else None

    def gone(self, h):
        if self.wifi: return False
        time.sleep(10); h.close_connection = True                     # no answer at all, as when the WiFi is away
        return True

    def answer(self, h, how, path, q, body):
        from urllib.parse import urlencode
        if self.gone(h): return
        code, text = self.sim.ask(how, path, urlencode(q))
        if self.wifi: h.reply(code, text.encode())

    def answer_head(self, h, how, path, q, body):
        """head.h's addresses, rewritten."""
        if self.gone(h): return
        if path == "/frame":
            from PIL import Image
            im = self.picture("big" in q)
            if im is None: return h.reply(503, b"no picture")
            if "big" in q: time.sleep(self.big_s)
            b = io.BytesIO(); Image.fromarray(np.rot90(im).copy()).save(b, "JPEG", quality=80)       # the camera is mounted on its side: X-Rotate says so
            return h.reply(200, b.getvalue(), "image/jpeg", X_Rotate="90")
        if path == "/mic":
            if self.listening: return h.reply(503, b"busy")
            self.listening = True; self.sim.board.b_mic(1)
            try:
                h.send_response(200); h.end_headers(); h.close_connection = True; due = time.monotonic()
                while self.running and self.wifi:
                    block, self.sound = self.sound[:1024], self.sound[1024:]
                    h.wfile.write(block.ljust(1024, b"\0")); due += .032; time.sleep(max(0, due - time.monotonic()))
            finally: self.listening = False; self.sim.board.b_mic(0)
            return
        if path == "/speak" and how == "POST":
            self.spoken.append(len(body) / 32000); time.sleep(len(body) / 32000); return h.reply(200, b"OK")
        if path == "/hush": return h.reply(200, b"OK")
        h.reply(200, {"camera": True, "sensor": "simulated", "microphone": True, "speaker": True})


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--dock", action="store_true"); p.add_argument("--at", default="0,0,0"); p.add_argument("--number", type=int, default=0); p.add_argument("--dock-at", default="-900,-300,180")
    a = p.parse_args(); five = lambda s: tuple(float(x) for x in s.split(","))
    w = World(k=a.number, dock=five(a.dock_at), docked=a.dock, at=five(a.at) if not a.dock else five(a.dock_at))
    print(json.dumps({"body": f"127.0.0.1:{w.body.server_port}", "head": w.head.server_port}), flush=True)
    for line in sys.stdin:                                            # commands from a test: one line, one answer
        c = json.loads(line)
        if "wifi" in c: w.wifi = c["wifi"]
        if "sound" in c: w.sound += Path(c["sound"]).read_bytes()      # 16 kHz 16 bit, into its microphone
        if "since" in c: print(json.dumps([r for r in w.log if r[0] >= c["since"]]), flush=True)
        else: print(json.dumps({"now": time.monotonic(), "pose": w.sim.pose[-1], "up": w.sim.up, "servos": bin(w.sim.on).count("1")}), flush=True)
    w.running = False


if __name__ == "__main__":
    main()
