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
NODS = 2.5                                                    # while it sits the lens is this much further ahead of the robot's middle than while it stands
SINKS = 3.0                                                   # sitting down moves it back about this far, until its own way of sitting is known
GOOD = dict(x=4.0, y=6.0, a=math.radians(11))                 # near enough to sit down: at the contacts, and how far it may be turned


def _outline():
    """y, z of points along the upper part's edge, from low on its left over the top to low on its right, and which way is outward in a picture."""
    t = np.linspace(0, math.pi / 2, 8)
    left = [(HALF, z, -1, 0) for z in np.linspace(LOW, TOP - ROUND, 7)[:-1]] + [(HALF - ROUND + ROUND * math.cos(u), TOP - ROUND + ROUND * math.sin(u), -math.cos(u), -math.sin(u)) for u in t]
    top = [(y, TOP, 0, -1) for y in np.linspace(HALF - ROUND, ROUND - HALF, 7)[1:-1]]
    return np.array(left + top + [(-y, z, -a, b) for y, z, a, b in left[::-1]])


OUTLINE = _outline()


def facing(R):
    """The robot's heading, from how the marker is turned as the lens sees it."""
    return math.atan2(-R[0, 2], -R[2, 2])


def placed(seen, a):
    """Where the robot's middle is, when the marker is seen[0] mm ahead of the lens and seen[1] to its right, and the robot's heading is a."""
    c, s = math.cos(a), math.sin(a)
    return np.array([FACE - (seen[0] * c + seen[1] * s) - CAM_X * c, -(seen[0] * s - seen[1] * c) - CAM_X * s, a])


class Lens:
    """An equidistant wide lens in the upright picture. f: pixels a radian at 480 x 640, to be measured once (see docs: calibrate)."""
    def __init__(self, f=PER_RADIAN):
        self.f = f

    def rays(self, px, w, h):
        d = (np.asarray(px, float) - (w / 2, h / 2)) / (self.f * h / 640)
        r = np.linalg.norm(d, axis=-1, keepdims=True)
        return d * np.sinc(r / np.pi), np.cos(r[..., 0])      # right and down, ahead

    def project(self, pose, X, Y, Z, w, h):
        """pose: x, y, heading and, if known, how far the camera looks up (radians)."""
        x, y, a, tilt = (*pose, 0.0)[:4]
        c, s = math.cos(a), math.sin(a)
        dx, dy, up = X - x - CAM_X * c, Y - y - CAM_X * s, Z - CAM_Z
        ahead, left = dx * c + dy * s, dy * c - dx * s
        ahead, up = ahead * math.cos(tilt) + up * math.sin(tilt), up * math.cos(tilt) - ahead * math.sin(tilt)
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
        got = [placed(r, a) for r, a, _ in self.readings(bgr, at, w, h)]
        if not got: return None
        return got[0] if heading is None else min(got, key=lambda g: abs(turn_to(g[2], heading)))

    def readings(self, bgr, at, w, h):
        """The marker can be read in two ways, turned to the left or to the right, and from far off they look nearly the same:
        [((how far ahead of the lens it is, how far to the right), the heading that would mean, how well it fits: 1 for the better)]"""
        got = self.tag(bgr, at, w, h)
        low = min((g[2] for g in got), default=0)
        return [((float(t[2]), float(t[0])), facing(R), math.exp(-(e - low) / .15)) for R, t, e in got]

    def close(self, bgr, at, w, h):
        """The pose while it sits right in front of the marker, with its claws before the marker's corners: the pattern's squares, laid over the picture where they fit best.
        How low it sits and how far it nods is found as well."""
        n = 10
        cells = np.ones((n, n)); cells[1:-1, 1:-1] = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), TAG_ID, n - 2) > 127
        k = (np.arange(3 * n) + .5) / 3; row, col = (v.ravel() for v in np.meshgrid(k, k, indexing="ij"))
        bit = cells[row.astype(int), col.astype(int)]; cell = TAG_MM / (n - 2)
        Y, Z = (n / 2 - col) * cell, TAG_Z + (n / 2 - row) * cell
        grey = bgr[..., 2].astype(np.float32); s = h / 640
        unit = np.array([10, 10, .1, .1, 10, .1])          # x, y, heading, nod, height, lean to the side
        def off(v, im):
            p = self.lens.project(v[:4], FACE, Y, Z - v[4], w, h) - (w / 2, h / 2); c, d = math.cos(v[5]), math.sin(v[5])
            p = (p @ np.array([[c, d], [-d, c]]) + (w / 2, h / 2) - at - .5).astype(np.float32)
            got = cv2.remap(im, p[:, 0], p[:, 1], cv2.INTER_LINEAR, borderValue=-1).ravel()
            use = got >= 0
            if use.sum() < 300: return None
            low, high = np.median(got[use & (bit < .5)]), np.median(got[use & (bit > .5)])
            return np.where(use, (got - low) / max(high - low, 25) - bit, .5) if high > low else None
        best, starts, rough = None, [], cv2.GaussianBlur(grey, (0, 0), 9 * s)
        for y0 in (-14, -7, 0, 7, 14):
            for z0, a0, nod in [(z, a, t) for z in (-18, -28) for a in (-.12, 0, .12) for t in (-.12, 0, .12)]:
                v = np.array([0, y0, a0, nod, z0, 0], float)
                first = off(v, rough)
                if first is not None: starts.append((np.log1p((first / .3) ** 2).sum(), v))
        for _, v in sorted(starts, key=lambda q: q[0])[:8]:
            for blur in (9, 3):
                im = cv2.GaussianBlur(grey, (0, 0), blur * s); lam = 1e-2; r = off(v, im)
                for _ in range(15):
                    if r is None: break
                    soft = 1 / (1 + (r / .3) ** 2); J = [off(v + d, im) for d in np.diag(unit * .02)]
                    if any(j is None for j in J): break
                    J = np.stack([(j - r) / .02 for j in J], 1); A = (J * soft[:, None]).T @ J
                    new = v - np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-6), (J * soft[:, None]).T @ r) * unit; q = off(new, im)
                    cost = lambda r: np.log1p((r / .3) ** 2).sum()
                    if q is not None and cost(q) < cost(r):
                        done = cost(r) - cost(q) < 1e-3 * cost(r); v, r, lam = new, q, lam / 3
                        if done: break
                    else: lam *= 5
                if r is None: break
            if r is not None and (best is None or (np.abs(r) < .3).mean() > best[1]): best = (v, (np.abs(r) < .3).mean())
        return best[0][:3] - (NODS, 0, 0) if best is not None and best[1] > .7 else None

    def tag(self, bgr, at, w, h):
        """[(how the marker is turned, where it is, how badly that fits in pixels)], the better one first"""
        grey = cv2.copyMakeBorder(bgr[..., 2], 8, 8, 8, 8, cv2.BORDER_REPLICATE)            # the red channel: the pattern may be black on white or black on red
        c, ids, _ = self.find.detectMarkers(grey)
        if ids is None or TAG_ID not in ids.ravel(): return []
        d, ahead = self.lens.rays(c[list(ids.ravel()).index(TAG_ID)].reshape(-1, 2) - 8 + at + (.5, .5), w, h)
        if ahead.min() < .1: return []
        q = TAG_MM / 2
        n, R, t, e = cv2.solvePnPGeneric(np.array([[-q, q, 0], [q, q, 0], [q, -q, 0], [-q, -q, 0]], np.float32), (d / ahead[:, None]).astype(np.float32).reshape(-1, 1, 2),
                                         np.eye(3), None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        return [(cv2.Rodrigues(r)[0], t.ravel(), float(e) * self.lens.f * h / 640) for r, t, e in zip(R or (), t or (), np.ravel(e) if e is not None else ())]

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
            got = self.fit(P[edge], heading, w, h, edge.mean() > .98)
            if got is not None and (best is None or got[1] < best[1]): best = got
        return None if best is None else best[0][:3]

    def fit(self, P, heading, w, h, whole_sign=True):
        """Also finds the camera's tilt, which nobody knows to a degree: from 60 cm away one degree up made the dock look 45 % further off.
        Only from a whole sign: one that the picture cuts off says too little for that."""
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
        best, unit, stiff = None, np.array([100, 100, 1., 1.]), 1.5 / math.radians(2 if whole_sign else .1)
        for a0, k in guesses:
            dist = k * 2 * HALF / wide
            v = np.array([FRONT - dist * math.cos(a0 + b) - CAM_X * math.cos(a0), -dist * math.sin(a0 + b) - CAM_X * math.sin(a0), a0, 0.0]); lam = 1e-2
            def whole(v):
                r, use = res(v); soft = 1 / np.sqrt(1 + (r / 1.5) ** 2) * use
                pull = 0 if heading is None else (v[2] - heading) / math.radians(3) * 1.5
                return r, soft, pull, (soft * r * r).sum() + pull ** 2 + (stiff * v[3]) ** 2 + 9 * (~use).sum()     # leaving points out is no gain
            r, soft, pull, cost = whole(v)
            use = soft > 0
            for _ in range(25):
                J = np.stack([(res(v + dv)[0] - r) / 1e-3 for dv in np.diag(unit * 1e-3)], 1)
                A = (J * soft[:, None]).T @ J; g = (J * soft[:, None]).T @ r
                A[3, 3] += stiff ** 2; g[3] += stiff ** 2 * v[3]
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
            if abs(v[3]) > math.radians(6) or math.hypot(FACE - v[0], v[1]) - CAM_X > 1.35 * 2 * HALF / wide: continue      # not this sign at this size
            if rough < .03 + 1 / (wide * f) and FACE - v[0] > CAM_X and (best is None or cost < best[2]): best = (v, rough, cost)
        return best


class Finder:
    """Three pictures from where it stands -> where it stands, or None. picture(big) gives (image, its corner in the whole picture, size of the whole picture)
    or None; big: 1600 x 1200.

    How far the marker is, and in which direction, is right from everywhere. Which way the robot faces is not: one look from 80 cm can be 40 degrees wrong. So every
    look counts as a vote on what the gyroscope's zero is, near ones more than far ones, and wrong readings disagree among themselves as soon as it has moved."""
    def __init__(self, eye, picture):
        self.eye, self.picture, self.sure, self.misses, self.proved = eye, picture, False, 0, False
        self.votes, self.turned, self.last = [], 0.0, None    # votes: (zero, how sure in radians, weight, turned then); turned: the gyroscope's own angle, told or not

    def look(self, believed=None):
        if believed is None: self.votes, self.last = [], None                               # carried, or never told
        elif self.last is not None: self.turned += turn_to(believed[2], self.last)
        far = believed is None or math.hypot(FACE - believed[0], believed[1]) > 300
        got, seen = [], []
        for _ in range(3):
            p = self.picture(far or not self.sure)
            if p is None or p[0] is None: continue
            r = self.eye.readings(p[0], p[1], *p[2])
            if r: seen.append(r)
            else:
                g = self.eye.look(p[0], believed[2] if believed is not None and self.sure else None, p[1], p[2])
                if g is not None: got.append(g)
        self.last = believed[2] if believed is not None else None
        if len(seen) >= 2: pose = self.by_marker(seen)
        elif len(got) >= 2:                                   # no marker to read: the sign's outline
            P = np.array([g[0] for g in got]); P[:, 2] = P[0, 2] + (P[:, 2] - P[0, 2] + np.pi) % (2 * np.pi) - np.pi
            pose = np.median(P, 0); pose[2] = turn_to(pose[2], 0)
            if self.votes and math.hypot(*(pose[:2] - believed[:2])) > 30 + .15 * math.hypot(FACE - believed[0], believed[1]): return self.nothing()     # half a sign at the picture's edge
            self.sure |= math.hypot(FACE - pose[0], pose[1]) < 450
        else: return self.nothing()
        self.misses, self.last = 0, pose[2]
        return pose

    def nothing(self):
        self.misses += 1
        if self.misses > 2: self.sure = False
        return None

    def by_marker(self, seen):
        self.proved = True                                    # the red thing carries the dock's own marker, so it is the dock, seen from its front
        far = np.median([r[0][0][0] for r in seen])
        wide = math.radians(max(.7, far / 150))               # how wrong a reading's heading usually is
        for r in seen:
            for _, a, k in r: self.votes.append((a - self.turned, wide, k / len(seen), self.turned))
        self.votes = self.votes[-60:]
        zero, width, weight, then = np.array(self.votes).T
        width = np.hypot(np.hypot(width, .02 * np.abs(self.turned - then)), math.radians(.02) * np.arange(len(then))[::-1])      # the gyroscope: 2 % off, and it drifts
        off = (zero[:, None] - zero + np.pi) % (2 * np.pi) - np.pi
        best = np.argmax((weight / width * np.exp(-.5 * (off / np.hypot(width, .02)) ** 2)).sum(1))
        near = np.abs(off[best]) < 2 * width + .03
        k = (weight / width ** 2)[near]
        a = turn_to(zero[best] - (k * off[best][near]).sum() / k.sum() + self.turned, 0)
        self.sure = True
        return placed(np.median([r[0][0] for r in seen], 0), a)


def turn_to(want, have):
    return (want - have + math.pi) % (2 * math.pi) - math.pi


class Pilot:
    """One order after each look, for a robot that can't step sideways: go to a place straight in front of the dock, follow the line in, check, and sit;
    or back out, only as far as it takes, and try again. Orders: ("look",) ("turn", radians) ("walk", mm) ("line", x to stop at) ("back", mm) ("sit",) ("help", why)"""
    START, NEAR, AIM = -300.0, -90.0, 2.0                     # (sitting down moves it back about 3 mm) where the straight way in begins, and the look on it

    def __init__(self, attempts=9):
        self.attempts, self.blind, self.looked_round, self.tries = attempts, 0, 0, 0

    def next(self, seen, believed=None):
        """seen: the pose from a look, or None. believed: what counted steps and the gyroscope say, good enough to walk to the START, never to sit down."""
        pose = seen
        if seen is None:
            self.blind += 1
            if self.blind == 1: return ("look",)
            if believed is not None and self.blind < 5:       # it knew a moment ago: go on to the START, or face the dock from here
                x, y, a = believed
                if x > -200: return ("back", max(120.0, x - self.START)) if abs(a) < 1 else ("turn", turn_to(0, a))
                face = turn_to(math.atan2(-y, FACE - x), a)
                if math.hypot(self.START - x, y) > 60: return self.towards(x, y, a)
                if abs(face) > .1: return ("turn", face)
            self.looked_round += 1
            return ("turn", math.radians(50)) if self.looked_round <= 9 else ("help", "I can't see the dock")
        self.blind = self.looked_round = 0
        x, y, a = pose
        if x > -30:                                           # it stands on it
            side = GOOD["y"] + (0, 0, 1, 2)[min(self.tries, 3)]     # a little less strict each time: the contacts have about 13 mm of room
            fits = abs(y + PAD_X * math.sin(a)) <= side and abs(a) <= GOOD["a"]
            if fits and abs(x - self.AIM) <= GOOD["x"]: return ("sit",)
            if fits and x < self.AIM: return ("line", self.AIM + (0 if x < self.AIM - 15 else 6))      # a step or two: it stops a little early
            return self.again(x, x - self.AIM + 25 if fits else self.room_for(y))
        room = 5 + .16 * min(-x, 150) + .3 * max(-x - 150, 0)  # how far beside the line it may still be: it comes nearer to it while it walks
        if abs(y) < room and abs(a + min(max(math.atan(y / 110), -.44), .44)) < math.radians(35) and x > self.START - 110:
            return ("line", self.NEAR if x < self.NEAR - 40 else self.AIM)
        if x > -240: return self.again(x, x + max(self.room_for(y), 120 - x)) if abs(a) < 1 else ("turn", turn_to(0, a))
        return self.towards(x, y, a)

    def seconds(self, x):
        """How much walking the rest of the way in takes: about 24 mm a second, and 3 s to start and to stop."""
        return (self.AIM - x) / 24 + (6 if x < self.NEAR - 40 else 3 if x < -30 else 1.5)

    @staticmethod
    def room_for(y):
        """How far it must back out so that the way in brings it from y beside the line onto it."""
        return min(60 + 80 * math.log(max(abs(y), 4) / 3), 300)

    def towards(self, x, y, a):
        gx, gy = min(self.START, self.START - .6 * abs(y) if x > self.START - .6 * abs(y) else 0) - x, -y       # beside the START: slantwise backwards, not across
        far, way = math.hypot(gx, gy), math.atan2(gy, gx)
        if far < 45: return ("turn", turn_to(0, a))
        behind = abs(turn_to(way, a)) > math.radians(110) and far < 400
        t = turn_to(way + (math.pi if behind else 0), a)
        if abs(t) > math.radians(6): return ("turn", t)
        return ("back", far) if behind else ("walk", min(far, 700))

    def again(self, x, far):
        self.attempts -= 1; self.tries += 1
        return ("back", max(20.0, min(far, x - self.START + 60))) if self.attempts > 0 else ("help", "I missed the dock several times")


class Homing:
    """Brings the real robot home, one short step at a time, from the main loop. Every picture stays on this computer.

    charging: a function that says True, False or None (unknown). The robot itself can't feel whether it is charging: until something can tell (a person, or a
    plug that measures), it is None, and the person is asked to look at the power bank's lights."""
    LIMIT_S, RETRIES, WAIT_S = 900, 2, 15

    def __init__(self, body, head, charging=None, clock=None, eye=None):
        import time
        self.body, self.head, self.charging, self.clock = body, head, charging or (lambda: None), clock or time.monotonic
        self.stops, self.eye, self.retries = body.stops, eye or Eye(), self.RETRIES
        self.sat_at = self.end = None                         # end: one sentence for the person, when it is over
        self.home, self.ups, self.before, self.seat = False, 0, None, np.array([-SINKS, 0.0, 0.0])      # seat: how far sitting down moves this robot, mm
        self.leg, self.stretch, self.lean, self.nudge = None, 1.0, 0.0, 0.0    # the last way in it was sent; how far it goes for every mm it counts; and how it drifts sideways, as mm beside the line
        self.fresh()

    def fresh(self):
        self.pilot, self.finder, self.began, self.sent = Pilot(), Finder(self.eye, self.take), self.clock(), 0.0
        self.asides, self.checked, self.came = 0, False, False

    def take(self, big):
        import time
        from .robot import Lost
        self.body.alive_until = time.monotonic() + 12         # a large picture may take 8 s: that is not a program that hangs
        self.body.stay_awake()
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
        if s.get("onDock"):                                   # not charging: off the pad, and once more
            return 1.0 if s.get("resting") or s.get("walkLeftMs", 99999) < 20000 else self.do("leave")
        up = s.get("posture") not in ("sitting", "standing")
        left = s.get("walkLeftMs", 99999)
        if s.get("resting") or left < (3000 if up else 29000): return 1.0      # the servos cool down; it knows its place. Getting up uses 10 s of its 30: only when rested
        if not up and self.ups < 3:                   # the sign's size is only right from the walking crouch
            self.ups += 1; self.leg = None
            p = s.get("place") or {}                      # getting up pushes it to its left: turn the other way, unless that is where it should go
            return self.do("turn", deg=-2 if p.get("known") and (p["heading"] > 1 if p["x"] < -60 else p["y"] > -5) else 2)
        self.ups = 0
        p = s.get("place") or {}
        believed = np.array([p["x"], p["y"], turn_to(math.radians(p["heading"]), 0)]) if p.get("known") else None
        got = self.finder.look(believed)
        if self.stops != self.body.stops: return self.over("Stopped.")
        if got is not None and not self.finder.votes:         # only the sign's red shape: that says where the dock is, but not which way it faces
            aside = turn_to(math.atan2(-got[1], FACE - got[0]), got[2])
            if abs(aside) > .2 and self.asides < 4:
                self.asides += 1; self.body.told(*got[:2], math.degrees(got[2]), False)
                return self.do("turn", deg=round(math.degrees(aside), 1))
        if got is not None:
            self.before = got; got = got + self.seat + (SINKS, 0, 0)        # from here on: where it stands, as if it sat down like any other
            self.learn(*got[:2])
            self.body.told(got[0], got[1], math.degrees(got[2]), False)       # False: the robot itself doesn't learn from this. learn() below does it, and better
        self.leg = None
        o = self.pilot.next(got, believed)
        if o[0] == "line": return self.way_in(*got, o[1])
        if o[0] == "look": return .3
        if o[0] == "help": return self.over(o[1] + ". Please carry me.")
        if o[0] == "sit":
            if not self.finder.proved: return self.over("I stand at something red, but I can't read the marker on it. Please check the dock.")
            self.do("dock"); self.sat_at, self.came, self.off_at = now, True, now
            return .5
        if o[0] == "turn": return self.do("turn", deg=round(math.degrees(o[1]), 1))
        return self.do("go", mm=round(float(o[1] if o[0] == "walk" else -o[1]), 1))

    def learn(self, x, y):
        """What the last way in did, against what was asked: so the next one ends where it should."""
        if self.leg is None: return
        x0, y0, to = self.leg
        self.nudge = self.nudge + 5 if to - x0 < 25 and x - x0 < 3 else 0.0       # it did not even take a step: ask for a little more
        if to - x0 < 60: return
        self.stretch += (.3 if to - x0 > 150 else .6) * (min(max((x - x0) / (to - x0), .7), 1.3) - self.stretch)
        self.lean = min(max(self.lean + .8 * (y - y0 * math.exp((x0 - x) / 70)), -70), 70)

    def way_in(self, x, y, a, to):
        aside = min(max(1.6 * y + self.lean, -120), 120) if x < -30 else y
        left, need = self.body.state.get("walkLeftMs", 99999) / 1000, min(18.5, self.pilot.seconds(x))
        if left < need - 3: self.do("sit"); return 1.0        # it would have to sit down on its way in: rest first, then go in without a break
        if left < need:                                       # nearly enough: it gets half a second back for every second that it stands
            self.body.stay_awake(); self.sent = self.clock() + 2 * (need - left)
            return .5
        self.leg = (x, y, to)
        to = x + (to - x) / self.stretch if x < -30 else min(to + self.nudge, 24)
        # It corrects slowly and doesn't know its drift. Said to be further beside the line than it is, it comes onto it in time.
        self.body.told(x, aside, math.degrees(a), False)
        return self.do("line", x=round(float(to), 1))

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
        if power is None and self.came and not self.checked:  # it came by itself: look once more
            if s.get("servos") and now - self.sat_at < 40: self.off_at = now; return .3        # it sinks a little more when the servos go off
            if now - self.off_at < self.WAIT_S: return .5
            self.checked = True
            if self.beside() and self.stops == self.body.stops:
                if self.retries <= 0 or now - self.began > .7 * self.LIMIT_S: return self.over("I sit on the dock, but a little beside its contacts. Please push me into place.")
                began = self.began; self.again(); self.began = began
                return .1
        if power is None: return self.over("I'm on the dock. Look at the power bank's lights: I can't feel whether it charges.", True)
        if power: return self.over("I'm on the dock and charging.", True)
        if now - self.sat_at < 20: return 1.0
        return self.again()

    def beside(self):
        """Sitting down can push it aside. The marker is right in front of the lens now: does it really sit on the contacts? True: no, it sits beside them."""
        got = [self.eye.close(p[0], p[1], *p[2]) for p in (self.take(False) for _ in range(3)) if p is not None and p[0] is not None]
        got = [g for g in got if g is not None]
        if len(got) < 2: return False
        x, y, a = at = np.median(got, 0)
        if self.before is not None: self.seat[:2] += .6 * (np.clip(at - self.before, -16, 16) - self.seat)[:2]      # the next time it aims that much beside
        return abs(x) > 8 or abs(y + PAD_X * math.sin(a)) > 11            # (the look itself is 2 or 3 mm off)

    def again(self):
        """It sits, but it does not charge or sits beside the contacts: get up and come back, twice at most."""
        if self.retries <= 0: return self.over("I tried again and it still does not charge. Please check the dock.")
        self.retries -= 1; self.sat_at = None; self.fresh()
        return .1
