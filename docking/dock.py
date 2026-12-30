"""Finding a printed marker in the robot's picture and walking onto a dock in front of it. ONLY A SIMULATION USES THIS so far
(simulate.py): it isn't connected to the robot. No AI service, no internet; OpenCV on the computer.

The dock's frame: the robot's body centre belongs at (0, 0), facing +x. The marker stands at (MARKER_X, 0) and faces the robot. mm, rad."""
import math

import cv2
import numpy as np

TAG_MM, TAG_ID, MARKER_X = 80.0, 7, 235.0        # the black square's side; the claws reach about 190 mm ahead of the body's centre
CAMERA_X = 62.0                                  # the camera is this far ahead of the body's centre
SPEED = dict(forward=58, backward=45, side=46, turn=.70)    # what a normal robot does; learned anew while it goes
LINE_UP = -330.0                                 # it must be straight in front of the post from here on
CLOSE = dict(x=6, y=8, a=math.radians(4))        # good enough to sit


class Lens:
    """An equidistant wide lens: f pixels a radian. (To be measured with a printed chessboard on the real camera.)"""
    def __init__(self, f, w=640, h=480):
        self.f, self.w, self.h = f, w, h

    def ray(self, px):
        d = (np.asarray(px, float).reshape(-1, 2) - (self.w / 2, self.h / 2)) / self.f
        r = np.linalg.norm(d, axis=1, keepdims=True)
        return d * np.where(r > 1e-9, np.tan(np.minimum(r, 1.4)) / np.maximum(r, 1e-9), 1)       # x right, y down, at z = 1


class Eye:
    def __init__(self, lens):
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        p.minMarkerPerimeterRate = 0.01
        self.lens, self.find = lens, cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), p)
        s = TAG_MM / 2
        self.corners = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)

    def look(self, grey):
        """(x, y, heading) of the body in the dock's frame, or None."""
        c, ids, _ = self.find.detectMarkers(grey)
        if ids is None or TAG_ID not in ids.ravel():
            return None
        flat = self.lens.ray(c[list(ids.ravel()).index(TAG_ID)]).astype(np.float32)
        n, R, t, err = cv2.solvePnPGeneric(self.corners, flat.reshape(-1, 1, 2), np.eye(3), None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not n:
            return None
        R, t = cv2.Rodrigues(R[0])[0], t[0].ravel()
        normal = R[:, 2]                         # out of the marker, in the camera's axes (x right, z ahead)
        heading = math.atan2(-normal[0], -normal[2])
        ahead, left = t[2], -t[0]                # the marker as the camera sees it
        cx = MARKER_X - (ahead * math.cos(heading) - left * math.sin(heading))
        cy = -(ahead * math.sin(heading) + left * math.cos(heading))
        return np.array([cx - CAMERA_X * math.cos(heading), cy - CAMERA_X * math.sin(heading), heading])


class Pilot:
    """Decides one short movement after each look. Gives up, and says so, rather than wander."""
    def __init__(self, attempts=5, longest_s=600):
        self.speed, self.last, self.before = dict(SPEED), None, None
        self.attempts, self.left_s, self.blind, self.going_in, self.looks = attempts, longest_s, 0, False, []

    def next(self, seen, spent_s):
        """-> (movement, seconds), "look" (again, standing still), "sit" or "help: ..." """
        if spent_s > self.left_s:
            return "help: it takes too long"
        if seen is None:
            self.looks, self.blind = [], self.blind + 1
            if self.going_in:                    # the marker went out of sight on the way in: back out
                return self.back_out()
            if self.blind > 26:
                return "help: I can't see the marker"
            self.last = None
            return ("left", .9) if self.blind > 1 else "look"
        self.blind = 0
        self.looks.append(seen)
        far = seen[0] < -600
        if len(self.looks) < (2 if far else 5 if seen[0] > -220 else 3):  # the middle of a few looks: far off, one alone can be 10 degrees out
            return "look"
        x, y, a = np.median(self.looks, axis=0)
        self.looks = []
        self.learn(x, y, a)
        self.before = (x, y, a)
        if self.going_in:
            if abs(x) < CLOSE["x"] and abs(y) < CLOSE["y"] and abs(a) < CLOSE["a"]:
                return "sit"
            if x > 25 or abs(y) > (18 if x > -150 else 60) or abs(a) > math.radians(15):         # its legs could meet the post
                return self.back_out()
        elif x > LINE_UP + 45 and abs(a) < 1:    # too near to line up: back first
            return self.ahead(LINE_UP - x)
        elif abs(x - LINE_UP) < 45 and abs(y) < 9 and abs(a) < math.radians(4):
            self.going_in = True
        if self.going_in:
            if abs(a) > math.radians(3):
                return self.turn(-a)
            if abs(y) > (6 if x > -200 else 12):
                return self.side(-y)
            return self.ahead(min(-x, 80))
        gx, gy = LINE_UP - x, -y
        ahead, left = gx * math.cos(a) + gy * math.sin(a), -gx * math.sin(a) + gy * math.cos(a)
        want = 0.0 if math.hypot(gx, gy) < 200 else math.atan2(-y, MARKER_X - x) * .8             # face the marker, or nearly
        turn = (want - a + math.pi) % (2 * math.pi) - math.pi
        if abs(turn) > math.radians(3 if want == 0 else 10):
            return self.turn(turn)
        if abs(left) > max(8, abs(ahead) * .6):
            return self.side(left)
        return self.ahead(ahead)

    def back_out(self):
        self.attempts -= 1
        self.going_in, self.last = False, None
        return ("backward", 4.0) if self.attempts > 0 else "help: I missed the dock several times"

    def go(self, move, key, amount, most):
        s = min(most, max(.25, abs(amount) / self.speed[key]))
        self.last = (key, s)
        return move, s

    def turn(self, a): return self.go("left" if a > 0 else "right", "turn", a, 2.0)
    def side(self, y): return self.go("side_left" if y > 0 else "side_right", "side", y, 3.0)
    def ahead(self, x): return self.go("forward" if x > 0 else "backward", "forward" if x > 0 else "backward", x, 3.0 if x > 0 else 2.0)

    def learn(self, x, y, a):
        """How fast this robot really goes, from what it saw before and after."""
        if self.last and self.before and self.last[1] > .6:
            key, s = self.last
            bx, by, ba = self.before
            got = abs((a - ba + math.pi) % (2 * math.pi) - math.pi) if key == "turn" else math.hypot(x - bx, y - by)
            v = min(max(got / s, SPEED[key] * .4), SPEED[key] * 1.4)
            self.speed[key] += .5 * (v - self.speed[key])
        self.last = None
