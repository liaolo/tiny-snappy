"""Going home to the charging dock (12-servo robot): where the robot stands, seen in one picture of the dock, and what to do next.

It needs no service and no internet: OpenCV on this computer. The dock is found by its own red sign. The printed marker on the sign
proves that the red thing is the dock. In simulation (simple12/firmware/sim/dock.py) both work; neither has seen the real dock yet.

The dock's frame, mm and radians: the robot's middle belongs at (0, 0) facing +x, y is to its left; the marker is in the plane x = FACE. Sizes from the dock
drawing (version C). Put what you measured on the printed dock here."""
import math

import numpy as np

try:
    import cv2
except ImportError:                                           # everything but docking works without it
    cv2 = None

FACE, FRONT, DEEP = 146.8, 145.0, 14.0                        # the marker's plane, the red sign's front, and how thick the sign is
HALF, LOW, TOP, ROUND = 54.0, 62.0, 120.0, 30.0               # its upper part: half its width, from and to this height, how round its corners are
CAM_X, CAM_Z = 66.5, 64.0                                     # the lens: this far ahead of the robot's middle, this high while it stands in its walking crouch
TAG_MM, TAG_ID, TAG_Z = 60.0, 7, 75.0
PER_RADIAN = 640 / math.radians(100)                          # pixels a radian in a 480 x 640 upright picture: the seller's "120 degrees" is corner to corner
PAD_X = 15.5                                                  # the contacts are this far ahead of the robot's middle
GOOD = dict(x=5.0, y=6.0, a=math.radians(11))                 # near enough to sit down: at the contacts, and how far it may be turned


def _outline():
    """y, z of points along the upper part's edge, from low on its left over the top to low on its right, and which way is outward in a picture."""
    t = np.linspace(0, math.pi / 2, 8)
    left = [(HALF, z, -1, 0) for z in np.linspace(LOW, TOP - ROUND, 7)[:-1]] + [(HALF - ROUND + ROUND * math.cos(u), TOP - ROUND + ROUND * math.sin(u), -math.cos(u), -math.sin(u)) for u in t]
    top = [(y, TOP, 0, -1) for y in np.linspace(HALF - ROUND, ROUND - HALF, 7)[1:-1]]
    return np.array(left + top + [(-y, z, -a, b) for y, z, a, b in left[::-1]])


OUTLINE = _outline()


class Lens:
    """An equidistant wide lens in the upright picture. f: pixels a radian at 480 x 640, to be measured once (see docs: calibrate)."""
    def __init__(self, f=PER_RADIAN):
        self.f = f

    def rays(self, px, w, h):
        d = (np.asarray(px, float) - (w / 2, h / 2)) / (self.f * h / 640)
        r = np.linalg.norm(d, axis=-1, keepdims=True)
        return d * np.sinc(r / np.pi), np.cos(r[..., 0])      # right and down, ahead

    def project(self, pose, X, Y, Z, w, h):
        x, y, a = pose
        c, s = math.cos(a), math.sin(a)
        dx, dy, up = X - x - CAM_X * c, Y - y - CAM_X * s, Z - CAM_Z
        ahead, left = dx * c + dy * s, dy * c - dx * s
        side = np.hypot(left, up)
        k = self.f * h / 640 * np.arctan2(side, ahead) / np.maximum(side, 1e-9)
        return np.stack([w / 2 - left * k, h / 2 - up * k], -1)


class Eye:
    def __init__(self, lens=None):
        if cv2 is None:
            raise RuntimeError("docking needs OpenCV: pip install opencv-python-headless")
        self.lens = lens or Lens()
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod, p.minMarkerPerimeterRate = cv2.aruco.CORNER_REFINE_SUBPIX, .01
        self.find = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), p)

    def look(self, bgr, heading=None, at=(0, 0), size=None):
        """(pose, "sign+marker" | "sign" | "marker") or None. heading: what the gyroscope believes, or None. at, size: where bgr lies in the whole picture."""
        w, h = size or bgr.shape[1::-1]
        tag = self.marker(bgr, heading, at, w, h)
        sign = self.sign(bgr, heading if heading is not None else tag[2] if tag is not None else None, at, w, h)
        if sign is not None and tag is not None:
            far = math.hypot(FACE - tag[0], tag[1])
            if far < 320: return tag, "sign+marker"           # near by the marker is the surer one, from further off the sign's outline
            if math.hypot(sign[0] - tag[0], sign[1] - tag[1]) < max(25, .45 * far): return sign, "sign+marker"
        if tag is not None: return tag, "marker"
        return (sign, "sign") if sign is not None else None

    def marker(self, bgr, heading, at, w, h):
        grey = cv2.copyMakeBorder(bgr[..., 2], 8, 8, 8, 8, cv2.BORDER_REPLICATE)            # the red channel: the pattern may be black on white or black on red
        c, ids, _ = self.find.detectMarkers(grey)
        if ids is None or TAG_ID not in ids.ravel(): return None
        d, ahead = self.lens.rays(c[list(ids.ravel()).index(TAG_ID)].reshape(-1, 2) - 8 + at + (.5, .5), w, h)
        if ahead.min() < .1: return None
        q = TAG_MM / 2
        n, R, t, _ = cv2.solvePnPGeneric(np.array([[-q, q, 0], [q, q, 0], [q, -q, 0], [-q, -q, 0]], np.float32), (d / ahead[:, None]).astype(np.float32).reshape(-1, 1, 2),
                                         np.eye(3), None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        got = []
        for r, t in zip(R or (), t or ()):
            z = cv2.Rodrigues(r)[0][:, 2]; t = t.ravel()
            a = math.atan2(-z[0], -z[2])
            c, s = math.cos(a), math.sin(a)
            got.append(np.array([FACE - (t[2] * c + t[0] * s) - CAM_X * c, -(t[2] * s - t[0] * c) - CAM_X * s, a]))
        if not got: return None
        return got[0] if heading is None else min(got, key=lambda g: abs(turn_to(g[2], heading)))

    def sign(self, bgr, heading, at, w, h):
        """From the outline of the red sign's upper part: its top and its two sides. The best fit of (x, y, heading), the gyroscope's heading counting a little."""
        i = bgr.astype(int)
        red = ((i[..., 2] > 1.7 * i[..., 1]) & (i[..., 2] > 1.7 * i[..., 0]) & (i[..., 2] > 22)).astype(np.uint8)
        red = cv2.morphologyEx(red, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        best = None
        for c in sorted(cv2.findContours(red, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=cv2.contourArea)[-3:]:                 # the three largest red things
            if cv2.contourArea(c) < 60: continue
            P = c.reshape(-1, 2) + at + .5
            edge = (P[:, 0] > 2) & (P[:, 0] < w - 2) & (P[:, 1] > 2) & (P[:, 1] < h - 2)      # not where the picture cuts it off
            if edge.mean() < .5: continue
            got = self.fit(P[edge], heading, w, h)
            if got is not None and (best is None or got[1] < best[1]): best = got
        return None if best is None else best[0]

    def fit(self, P, heading, w, h):
        P = P[::max(1, len(P) // 160)]
        f = self.lens.f * h / 640
        d, ahead = self.lens.rays((P.min(0) + P.max(0)) / 2, w, h)
        b, wide = math.atan2(-d[0], ahead), max(np.ptp(P[:, 0]), 1) / f
        def res(v):
            a, z = (self.lens.project(v, X, OUTLINE[:, 0], OUTLINE[:, 1], w, h) for X in (FRONT, FRONT + DEEP))
            back = ((z - a) * OUTLINE[:, 2:]).sum(1) > 0         # the outermost of the front and the back edge
            lines = [np.where(back[:, None], z, a)]
            o, e = np.concatenate([l[:-1] for l in lines]), np.concatenate([np.diff(l, axis=0) for l in lines])
            q = P[:, None] - o
            t = np.clip((q * e).sum(-1) / np.maximum((e * e).sum(-1), 1e-9), 0, 1)
            g = q - t[..., None] * e
            k = np.hypot(g[..., 0], g[..., 1]).argmin(1); j = np.arange(len(P)); n = np.c_[-e[:, 1], e[:, 0]] / np.maximum(np.hypot(e[:, 0], e[:, 1]), 1e-9)[:, None]
            off = (g[j, k] * n[k]).sum(1)
            low = self.lens.project(v, FACE, np.zeros(1), np.array([LOW]), w, h)[0, 1]
            return off, P[:, 1] < low - 1                     # what lies lower is the foot, the cushion or the floor's reflection: not used

        guesses = [(heading, 1), (heading, .8), (heading, 1.2)] if heading is not None else [(-b - .6, 1), (-b, 1), (-b + .6, 1)]
        best, unit = None, np.array([100, 100, 1.])
        for a0, k in guesses:
            dist = k * 2 * HALF / wide
            v = np.array([FRONT - dist * math.cos(a0 + b) - CAM_X * math.cos(a0), -dist * math.sin(a0 + b) - CAM_X * math.sin(a0), a0]); lam = 1e-2
            def whole(v):
                r, use = res(v); soft = 1 / np.sqrt(1 + (r / 1.5) ** 2) * use
                pull = 0 if heading is None else (v[2] - heading) / math.radians(3) * 1.5
                return r, soft, pull, (soft * r * r).sum() + pull ** 2 + 9 * (~use).sum()     # leaving points out is no gain
            r, soft, pull, cost = whole(v)
            use = soft > 0
            for _ in range(25):
                J = np.stack([(res(v + dv)[0] - r) / 1e-3 for dv in np.diag(unit * 1e-3)], 1)
                A = (J * soft[:, None]).T @ J; g = (J * soft[:, None]).T @ r
                if heading is not None: s = 1.5 / math.radians(3); A[2, 2] += s * s; g[2] += s * pull
                step = np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-6), -g) * unit
                new = whole(v + step)
                if new[3] < cost:
                    done = cost - new[3] < 1e-4 * cost
                    v, (r, soft, pull, cost), lam = v + step, new, lam / 3
                    if done: break
                else:
                    lam *= 5
                    if lam > 1e4: break
            use = soft > 0
            if use.sum() < 12: continue
            rough = np.median(np.abs(r[use])) / (wide * f)    # share of the sign's width
            if rough < .03 + 1 / (wide * f) and FACE - v[0] > CAM_X and (best is None or cost < best[2]): best = (v, rough, cost)
        return best


class Finder:
    """Three pictures from where it stands -> where it stands, or None. picture(big) gives (image, its corner in the whole picture, size of the whole picture)
    or None; big: 1600 x 1200. The outline alone can be mistaken for its mirror image from far off, so the gyroscope's heading counts only once a look was sure:
    near the dock, or with the marker in it."""
    def __init__(self, eye, picture):
        self.eye, self.picture, self.sure, self.misses, self.proved = eye, picture, False, 0, False

    def look(self, believed=None):
        far = believed is None or math.hypot(FACE - believed[0], believed[1]) > 500
        heading = believed[2] if believed is not None and self.sure else None
        got = []
        for _ in range(3):
            p = self.picture(far or not self.sure)
            g = self.eye.look(p[0], heading, p[1], p[2]) if p is not None and p[0] is not None else None
            if g is not None: got.append(g)
        if len(got) < 2:
            self.misses += 1
            if self.misses > 2: self.sure = False
            return None
        self.misses = 0
        P = np.array([g[0] for g in got]); P[:, 2] = P[0, 2] + (P[:, 2] - P[0, 2] + np.pi) % (2 * np.pi) - np.pi
        pose = np.median(P, 0); pose[2] = turn_to(pose[2], 0)
        near = math.hypot(FACE - pose[0], pose[1])
        self.proved |= any("marker" in g[1] for g in got)     # the red thing carries the dock's own marker, so it is the dock, seen from its front
        self.sure |= near < 450 or (near < 900 and sum("marker" in g[1] for g in got) >= 2)
        return pose


def turn_to(want, have):
    return (want - have + math.pi) % (2 * math.pi) - math.pi


class Pilot:
    """One order after each look, for a robot that can't step sideways: go to a place straight in front of the dock, follow the line in, check, and sit;
    or back out and try again, a few times at most. Orders: ("look",) ("turn", radians) ("walk", mm) ("line", x to stop at) ("back", mm) ("sit",) ("help", why)"""
    START, HALFWAY, NEAR, AIM = -420.0, -200.0, -65.0, 3.0   # (sitting down moves it back about 3 mm) where the straight way in begins, and the two looks on it

    def __init__(self, attempts=5):
        self.attempts, self.blind, self.looked_round, self.tries = attempts, 0, 0, 0

    def next(self, seen, believed=None):
        """seen: the pose from a look, or None. believed: what counted steps and the gyroscope say, good enough to walk to the START, never to sit down."""
        pose = seen
        if seen is None:
            self.blind += 1
            if self.blind == 1: return ("look",)
            if believed is not None and self.blind < 5:       # it knew a moment ago: go on to the START, or face the dock from here
                x, y, a = believed
                if x > -260: return ("back", max(120.0, x - self.START)) if abs(a) < 1 else ("turn", turn_to(0, a))
                face = turn_to(math.atan2(-y, FACE - x), a)
                if math.hypot(self.START - x, y) > 60: return self.towards(x, y, a)
                if abs(face) > .1: return ("turn", face)
            self.looked_round += 1
            return ("turn", math.radians(50)) if self.looked_round <= 9 else ("help", "I can't see the dock")
        self.blind = self.looked_round = 0
        x, y, a = pose
        if x > -30:                                           # it stands on it
            side = GOOD["y"] + (0, 0, 2, 4)[min(self.tries, 3)]     # a little less strict each time: the contacts have about 13 mm of room
            fits = abs(y + PAD_X * math.sin(a)) <= side and abs(a) <= GOOD["a"]
            if fits and abs(x - self.AIM) <= GOOD["x"]: return ("sit",)
            if fits and x < self.AIM: return ("line", self.AIM)
            return self.again(x)
        room = 5 + .16 * (-x)                                 # how far beside the line it may still be: it comes nearer to it while it walks
        if abs(y) < room and abs(a + math.atan(y / 110)) < math.radians(35) and x > self.START - 250:
            return ("line", self.HALFWAY if x < self.HALFWAY - 60 else self.NEAR if x < self.NEAR - 40 else self.AIM)
        if x > -260: return self.again(x) if abs(a) < 1 else ("turn", turn_to(0, a))
        return self.towards(x, y, a)

    def towards(self, x, y, a):
        gx, gy = self.START - x, -y
        far, way = math.hypot(gx, gy), math.atan2(gy, gx)
        if far < 45: return ("turn", turn_to(0, a))
        behind = abs(turn_to(way, a)) > math.radians(110) and far < 300
        t = turn_to(way + (math.pi if behind else 0), a)
        if abs(t) > math.radians(6): return ("turn", t)
        return ("back", far) if behind else ("walk", min(far, 700))

    def again(self, x):
        self.attempts -= 1; self.tries += 1
        return ("back", max(120.0, x - self.START)) if self.attempts > 0 else ("help", "I missed the dock several times")


class Homing:
    """Brings the real robot home, one short step at a time, from the main loop. Every picture stays on this computer.

    charging: a function that says True, False or None (unknown). The robot itself can't feel whether it is charging: until something can tell (a person, or a
    plug that measures), it is None, and the person is asked to look at the power bank's lights."""
    LIMIT_S, RETRIES = 900, 2

    def __init__(self, body, head, charging=None, clock=None, eye=None):
        import time
        self.body, self.head, self.charging, self.clock = body, head, charging or (lambda: None), clock or time.monotonic
        self.stops, self.eye, self.retries = body.stops, eye or Eye(), self.RETRIES
        self.sat_at = self.end = None                         # end: one sentence for the person, when it is over
        self.home = False
        self.fresh()

    def fresh(self):
        self.pilot, self.finder, self.began, self.sent = Pilot(), Finder(self.eye, self.take), self.clock(), 0.0

    def take(self, big):
        from .robot import Lost
        try:
            data, turn = self.head.frame(big)
        except Lost:
            return None
        im = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if im is None: return None
        if turn: im = cv2.rotate(im, {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}[turn])
        return im, (0, 0), im.shape[1::-1]

    def over(self, why, home=False):
        self.end, self.home = why, home
        return 0.1

    def step(self):
        """Seconds until the next step. self.end is set when it is over."""
        s, now = self.body.state, self.clock()
        if self.stops != self.body.stops: return self.over("Stopped.")
        if not s.get("ai") or s.get("personDriving"): return self.over("You are driving, so I stopped going home.")
        if self.clock() - self.began > self.LIMIT_S: return self.over("I could not get home in time. Please carry me.")
        if s.get("busy") or now < self.sent + .5: return .1
        if s.get("onDock") and self.sat_at is None and self.retries == self.RETRIES or self.sat_at is not None: return self.sitting(s, now)
        if s.get("onDock"): return self.do("leave")           # not charging: off the pad, and once more
        if s.get("resting") or 0 <= s.get("walkLeftMs", 99999) < 3000: return 1.0          # the servos cool down; it knows its place
        p = s.get("place") or {}
        believed = np.array([p["x"], p["y"], turn_to(math.radians(p["heading"]), 0)]) if p.get("known") else None
        got = self.finder.look(believed)
        if self.stops != self.body.stops: return self.over("Stopped.")
        if got is not None: self.body.told(got[0], got[1], math.degrees(got[2]), got[0] > -480)
        o = self.pilot.next(got, believed)
        if o[0] == "look": return .3
        if o[0] == "help": return self.over(o[1] + ". Please carry me.")
        if o[0] == "sit":
            if not self.finder.proved: return self.over("I stand at something red, but I can't read the marker on it. Please check the dock.")
            self.do("dock"); self.sat_at = now
            return .5
        if o[0] == "turn": return self.do("turn", deg=round(math.degrees(o[1]), 1))
        if o[0] == "line": return self.do("line", x=round(o[1], 1))
        return self.do("go", mm=round(o[1] if o[0] == "walk" else -o[1], 1))

    def do(self, cmd, **amount):
        self.sent = self.clock()
        self.body.order(cmd, self.stops, **amount)
        return .3

    def sitting(self, s, now):
        if not s.get("onDock"):
            if now - self.sat_at < 15: return .3
            self.sat_at = None                                # it did not sit down: look again
            return .1
        self.sat_at = self.sat_at or now
        power = self.charging()
        if power is None: return self.over("I'm on the dock. Look at the power bank's lights: I can't feel whether it charges.", True)
        if power: return self.over("I'm on the dock and charging.", True)
        if now - self.sat_at < 20: return 1.0
        return self.again()

    def again(self):
        """It sits, but it does not charge: get up and come back, twice at most."""
        if self.retries <= 0: return self.over("I tried again and it still does not charge. Please check the dock.")
        self.retries -= 1; self.sat_at = None; self.fresh()
        return .1
