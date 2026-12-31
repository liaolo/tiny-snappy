"""How well does it get home? The brain's own homing code (snappy/dock.py) against the robot's own program, simulated legs and pictures, on a clock that runs faster than real.
   ../../.venv/bin/python home_bench.py [--seeds 12] [--from 300,600,1000] [--first 1000] [--jobs 4] [--trace] [--brain another/brain/folder] [--save file.json]
   One start of your own, in the dock's frame (x ahead is into the dock): --seeds 1 --from 340 --robot 0 --at=-340,40,0
A seed fixes everything: which of the 24 varied robots, where it starts, which way it looks, the gyroscope's and lens' errors, the pictures' noise.
"On the contacts": within 6.5 mm along and 10 mm across, as simple12/firmware/sim/home.py counts it. Not in it: the dock's raised pad, glare, motion blur, rugs."""
import argparse
import json
import math
import multiprocessing as mp
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
FRAME_S, BIG_S = .15, .8                                              # assumed: how long a small and a large picture take


def wrap(a): return (a + 180) % 360 - 180


def run(job):
    seed, dist, opt = job
    sys.path.insert(0, str(HERE)); sys.path += [str(p) for p in HERE.parents[1].glob(".venv-brain/lib/python*/site-packages")]      # OpenCV lives there
    import robot as R
    if opt.brain:
        for n in ("snappy.dock", "snappy.robot", "snappy"): sys.modules.pop(n, None)
        sys.path.insert(0, opt.brain)
    from snappy import dock
    import cv2
    rng = np.random.default_rng([seed, dist])
    k, b, look_to = int(rng.integers(24)), math.radians(rng.uniform(-40, 40)), rng.uniform(-180, 180)
    at = (-dist * math.cos(b), dist * math.sin(b), look_to)           # in the dock's own frame, which is the world's here
    if opt.at: k, at = opt.robot, tuple(float(v) for v in opt.at.split(","))
    s = R.Sim(k, dock=(0, 0, 0), at=at, looks=False)
    s.gyro = (rng.normal(0, .05), 1 + rng.normal(0, .01), .015)
    cam = R.Camera(s.m, lens=rng.uniform(.99, 1.01))
    log, trace, clock = [], [], [0.0]
    say = lambda *a: (trace.append(" ".join(map(str, a))), opt.trace and print(seed, dist, *a, flush=True))

    class Body:
        stops, state, alive_until = 0, {}, 0.0
        def stay_awake(self): self.awake = clock[0] + 12
        awake = 0.0
        def post(self, **q):
            code, text = s.ask("POST", "/api/brain", "&".join(f"{a}={v}" for a, v in q.items())); self.state = json.loads(text) if code == 200 else self.state; go(.02); return code
        def order(self, cmd, stops, **q):
            self.stay_awake(); x, y, a = s.pose[-1]
            say(f"{clock[0]:6.1f} {cmd} {q} true {x:.0f},{y:.0f},{wrap(a):.0f} walking time left {self.state['walkLeftMs']}"); log.append(cmd)
            code = self.post(cmd=cmd, **q)
            if code != 200: say("   refused", code)
        def told(self, x, y, h, learn): self.post(x=round(x, 1), y=round(y, 1), heading=round(h, 2), learn=int(learn))

    body, rest = Body(), [0.0]
    def go(t):
        for _ in range(max(1, round(t * 50))):
            s.tick(); clock[0] += .02
            if round(clock[0] * 50) % 12 == 0:                        # the heartbeat, by the same rule as robot.py's
                if body.state.get("busy") or clock[0] < body.awake: s.ask("POST", "/api/brain", "mic=0")
                body.state = json.loads(s.ask("GET", "/api/status")[1]); rest[0] += .24 * bool(body.state["resting"])

    class Head:
        def frame(self, big=False):
            go(BIG_S if big else FRAME_S)
            pos, A = s.lens(); im = cam.frame(s.d, pos, A, big).astype(np.float32)
            im = cv2.GaussianBlur(im, (0, 0), 1.4 if big else .8) + rng.normal(0, 4, im.shape)
            return cv2.imencode(".jpg", np.clip(im, 0, 255).astype(np.uint8)[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes(), 0

    s.ask("POST", "/api/ai", "allow=1"); go(.5)
    h = dock.Homing(body, Head(), clock=lambda: clock[0])
    seen, errors = [0, 0], []
    def fresh(old=h.fresh):
        old(); look_ = h.finder.look
        def watched(believed=None):
            got = look_(believed); x, y, a = s.pose[-1]; seen[got is not None] += 1
            if got is None: say(f"{clock[0]:6.1f}   look: nothing. true {x:.0f},{y:.0f},{wrap(a):.0f}")
            else:
                e = (got[0] - x, got[1] - y, wrap(math.degrees(got[2]) - a)); errors.append((math.hypot(x, y), *e))
                say(f"{clock[0]:6.1f}   look: {got[0]:.0f},{got[1]:.0f},{math.degrees(got[2]):.0f} marker {h.finder.proved}; wrong by {e[0]:.0f},{e[1]:.0f} mm {e[2]:.1f} deg")
            return got
        h.finder.look = watched
    h.fresh = fresh; fresh(lambda: None)
    def beside(old=getattr(h, "beside", None)):
        close, got = h.eye.close, []
        h.eye.close = lambda *q: got.append(close(*q)) or got[-1]
        r = old(); h.eye.close = close; x, y, a = s.pose[-1]; g = [v for v in got if v is not None]
        say(f"{clock[0]:6.1f}   sits: true {x:.1f},{y:.1f},{wrap(a):.1f}; sees " + (f"{g[0][0]:.1f},{g[0][1]:.1f},{math.degrees(g[0][2]):.1f}" if g else "nothing") + f"; beside: {r}"); return r
    if hasattr(h, "beside"): h.beside = beside                    # (an older brain has no last look)
    while not h.end and clock[0] < 2000: go(h.step())
    before = s.pose[-1]
    for _ in range(30): go(1)                                         # its servos go off, and it sinks onto the pad
    x, y, a = s.pose[-1]; a = wrap(a); across = y + dock.PAD_X * math.sin(math.radians(a))
    end = "contacts" if h.home and abs(x) <= 6.5 and abs(across) <= 10 else "beside the contacts" if h.home else h.end or "no end"
    say(f"{clock[0]:6.1f} END {end}: true {x:.1f},{y:.1f},{a:.1f}, across {across:.1f}")
    return dict(seed=seed, dist=dist, robot=k, start=[round(v) for v in at], end=end, t=round(clock[0] - 30), x=round(float(x), 1), across=round(float(across), 1), a=round(float(a), 1), tries=h.pilot.tries + 1,
                resting=round(rest[0]), nothing_seen=seen[0], looks=sum(seen), orders=len(log), up=round(s.up, 2), errors=[[round(float(v), 1) for v in e] for e in errors], trace=trace)


def table(R):
    for d in sorted({r["dist"] for r in R}):
        q = [r for r in R if r["dist"] == d]; ok = [r for r in q if r["end"] == "contacts"]; t = [r["t"] for r in ok] or [0]
        why = {}
        for r in q:
            if r["end"] != "contacts": why[r["end"]] = why.get(r["end"], 0) + 1
        print(f"from {d / 10:.0f} cm: on the contacts {len(ok)}/{len(q)}, usual {np.median(t):.0f} s, worst {max(t)} s, first try {sum(r['tries'] == 1 for r in ok)}; resting {np.median([r['resting'] for r in q]):.0f} s of it; falls {sum(r['up'] < .7 for r in q)}; else {why}")


def main():
    p = argparse.ArgumentParser(); p.add_argument("--seeds", type=int, default=12); p.add_argument("--first", type=int, default=1000); p.add_argument("--from", dest="dist", default="300,600,1000")
    p.add_argument("--jobs", type=int, default=4); p.add_argument("--trace", action="store_true"); p.add_argument("--brain"); p.add_argument("--save"); p.add_argument("--at"); p.add_argument("--robot", type=int, default=0)
    o = p.parse_args()
    sys.path.insert(0, str(HERE)); import robot; robot.compiled()
    jobs = [(s, int(d), o) for d in o.dist.split(",") for s in range(o.first, o.first + o.seeds)]
    with mp.get_context("spawn").Pool(o.jobs, maxtasksperchild=1) as pool:
        R = []
        for r in pool.imap_unordered(run, jobs, chunksize=1):
            R.append(r); print({a: b for a, b in r.items() if a not in ("errors", "trace")}, flush=True)
            if o.save: Path(o.save).write_text(json.dumps(R))
    table(R)


if __name__ == "__main__":
    main()
