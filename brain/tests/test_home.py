"""The 12-servo robot finds its dock and sits down on it: the real program against a pretend robot with a pretend camera that draws the dock.
Not a test of the hardware. How well the way home works with a robot that slips and sways: simple12/firmware/sim/home.py."""
import importlib.util
import math
import time
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
import test_brain
from test_brain import Rig, only_this_computer, soon                       # noqa: F401
from snappy import config, dock, fakes, tools

spec = importlib.util.spec_from_file_location("look", Path(__file__).parents[2] / "simple12/firmware/sim/look.py")
L = importlib.util.module_from_spec(spec); spec.loader.exec_module(L)


class Body12(fakes.FakeBody):
    """Follows the rules of the 12-servo firmware for the dock and for movements with an amount. Each takes a blink of time and ends a little off."""
    def __init__(self, pose, docked=False):
        self.pose, self.docked, self.known, self.rng, self.orders, self.told = np.array(pose, float), docked, docked, np.random.default_rng(1), [], 0
        self.bias = 1.05                                                 # it walks 5 % further than it thinks
        super().__init__()

    def handle(self, h, how, path, q, body):
        if path != "/api/brain": return super().handle(_More(h, self), how, path, q, body)
        now = time.monotonic(); cmd = q.get("cmd")
        if "heading" in q and self.ai and not self.docked and not self.playing:
            self.told += 1; self.known = True; self.believed = np.array([float(q["x"]), float(q["y"]), math.radians(float(q["heading"]))])
        if cmd in ("turn", "go", "line", "dock", "leave", "forward"):
            if not self.ai or now < self.person_until: return h.reply(423, {"error": "A person is in charge"})
            if self.docked and cmd != "leave": return h.reply(409, {"error": "On the dock: leave first"})
            self.heard = now; self.orders.append((cmd, {k: v for k, v in q.items() if k in ("deg", "mm", "x")}))
            b = self.believed if self.known else np.zeros(3)
            if cmd == "dock":
                self.docked = bool(np.abs(b[:2]).max() < 25); self.believed = np.zeros(3) if self.docked else b
            elif cmd == "leave": self.docked = False; self.go(-150)
            elif cmd == "turn":
                assert abs(float(q["deg"])) <= 180; self.pose[2] += math.radians(float(q["deg"]) + self.rng.normal(0, .7)); b[2] += math.radians(float(q["deg"]))
            elif cmd == "go": assert abs(float(q["mm"])) <= 1000; self.go(float(q["mm"]))
            elif cmd == "line":
                d = float(q["x"]) - b[0]
                if d > 0:                                                  # along the line, coming nearer to it
                    err = b - self.pose
                    b[:] = [b[0] + d, b[1] * math.exp(-d / 110), 0]; self.pose = b - err + [self.rng.normal(0, 1.5), self.rng.normal(0, 1), self.rng.normal(0, .02)]
            self.believed, self.playing, self.end = b, cmd, now + .02
            q = {k: v for k, v in q.items() if k != "cmd"}
        return super().handle(_More(h, self), how, path, q, body)

    believed = np.zeros(3)
    def go(self, d):
        for p, k in ((self.pose, self.bias), (self.believed, 1)): p[:2] += k * d * np.array([math.cos(p[2]), math.sin(p[2])])


class _More:
    """Adds what the 12-servo robot reports to the pretend body's answer."""
    def __init__(self, h, b): self.h, self.b = h, b
    def reply(self, code, data=b"", *a, **k):
        if isinstance(data, dict) and "ai" in data:
            x, y, t = map(float, self.b.believed)
            data |= {"posture": "ready", "onDock": self.b.docked, "gyro": True, "walkLeftMs": 30000, "place": {"known": self.b.known, "x": x, "y": y, "heading": math.degrees(t)}}
        self.h.reply(code, data, *a, **k)


class Head12(fakes.FakeHead):
    def __init__(self, body, kind="w60"):
        self.b, self.kind, self.pictures, self.rng = body, kind, [], np.random.default_rng(3); super().__init__()

    def handle(self, h, how, path, q, body):
        if path != "/frame": return super().handle(h, how, path, q, body)
        big = q.get("big") == "1"; s = 2.5 if big else 1
        self.pictures.append(big)
        im = np.empty((int(640 * s), int(480 * s), 3), np.uint8); im[:len(im) // 2] = (162, 167, 170); im[len(im) // 2:] = (100, 112, 122)
        part, (x, y), _ = L.picture(tuple(self.b.pose), self.kind, big, self.rng) if self.sees() else (None, (0, 0), 1)
        if part is not None: im[y:y + part.shape[0], x:x + part.shape[1]] = part
        h.reply(200, cv2.imencode(".jpg", cv2.rotate(im, cv2.ROTATE_90_COUNTERCLOCKWISE))[1].tobytes(), "image/jpeg", X_Rotate="90")        # as the board stands: on its side

    def sees(self):
        x, y, a = self.b.pose
        return x + dock.CAM_X < dock.FACE - 20 and abs(dock.turn_to(math.atan2(-y, dock.FACE - x), a)) < math.radians(50)


@pytest.fixture
def rig12(tmp_path, monkeypatch):
    made = []
    def make(pose, docked=False, kind="w60", place="floor", answers=()):
        load = config.load
        monkeypatch.setattr(config, "load", lambda *a: (c := load(*a), c["robot"].update(kind="simple12"))[0])
        b = Body12(pose, docked)
        monkeypatch.setattr(fakes, "FakeBody", lambda: b); monkeypatch.setattr(fakes, "FakeHead", lambda: Head12(b, kind))
        made.append(Rig(tmp_path, *answers, place=place))
        return made[-1]
    yield make
    for r in made: r.body.close()
    tools.use("simple8")


def walk_home(r, seconds=60):
    end = time.monotonic() + seconds
    while not r.mind.homing.end and time.monotonic() < end: time.sleep(min(r.mind.step(), .05))
    return r.mind.homing


@pytest.mark.parametrize("pose", [(-900, 300, .4), (-500, -350, 2.8), (-300, 40, 0)])
def test_it_finds_home(rig12, pose):
    r = rig12(pose); r.mind.go_home(); h = walk_home(r)
    assert h.home and r.fb.docked and "lights" in h.end, (h.end, r.fb.orders)
    assert abs(r.fb.pose[0]) < 9 and abs(r.fb.pose[1]) < 10 and not r.ai.seen       # on its contacts, and no picture went to the AI
    assert True in r.fh.pictures and r.fb.told > 1


def test_it_wants_to_see_the_marker(rig12):
    r = rig12((-300, 40, 0), kind="none"); r.mind.go_home(); h = walk_home(r)
    assert not h.home and not r.fb.docked and "marker" in h.end


def test_no_dock_in_sight(rig12):
    r = rig12((-900, 300, .4)); r.fh.sees = lambda: False
    r.mind.go_home(); h = walk_home(r)
    assert not h.home and "can't see the dock" in h.end and sum(o == "turn" for o, _ in r.fb.orders) == 9


def test_not_charging_is_tried_again_twice_at_most(rig12):
    r = rig12((0, 0, 0), docked=True); r.mind.charging = lambda: False
    r.mind.go_home(); real = r.mind.homing.clock; r.mind.homing.clock = lambda: real() * 20; r.mind.homing.LIMIT_S = 1e9; r.mind.homing.fresh()       # its patience runs faster here
    h = walk_home(r, 90)
    assert not h.home and "still does not charge" in h.end and [o for o, _ in r.fb.orders].count("leave") == 2


def test_a_person_says_it_does_not_charge(rig12):
    r = rig12((0, 0, 0), docked=True); r.mind.go_home(); assert walk_home(r).home
    r.mind.not_charging(); h = walk_home(r)
    assert h.home and [o for o, _ in r.fb.orders].count("leave") == 1 and r.fb.docked


def test_stop_ends_the_way_home(rig12):
    r = rig12((-900, 300, .4)); r.mind.go_home()
    while not r.fb.orders: time.sleep(r.mind.step())
    r.mind.stop(); n = len(r.fb.orders); h = walk_home(r)
    time.sleep(.8)
    assert "Stopped" in h.end and len(r.fb.orders) == n and not r.fb.ai


def test_not_from_a_table(rig12):
    r = rig12((-900, 300, .4), place="table"); r.mind.go_home()
    assert r.mind.homing is None and "table" in r.out[-1]


def test_the_ai_may_ask_for_it_and_leaves_the_dock_first(rig12):
    r = rig12((-900, 300, .4), answers=([("home", {})],)); r.once()
    assert r.mind.homing is not None and "four short legs and two arms" in r.mind.system
    r = rig12((0, 0, 0), docked=True, answers=([("walk", {"direction": "forward", "seconds": 1})],)); r.once()
    assert [o for o, _ in r.fb.orders] == ["leave"] and not r.fb.docked
    assert tools.check("home", {"now": 1}) is None and tools.check("turn", {"direction": "left", "seconds": 9}) is None


def test_a_tilted_camera_does_not_move_the_dock():
    """The sign's outline as a camera sees it that looks up a little: the distance must still be right."""
    lens, eye = dock.Lens(), dock.Eye()
    for tilt in (-2, 0, 1, 2):
        pose = np.array([-560.0, 220.0, -.5]); P = lens.project((*pose, math.radians(tilt)), dock.FRONT, dock.OUTLINE[:, 0], dock.OUTLINE[:, 1], 1200, 1600)
        far = lens.project((*pose, math.radians(tilt)), dock.FRONT + dock.DEEP, dock.OUTLINE[:, 0], dock.OUTLINE[:, 1], 1200, 1600)
        im = np.full((1600, 1200, 3), 120, np.uint8); cv2.fillPoly(im, [P.round().astype(np.int32)], (36, 38, 175)); cv2.fillPoly(im, [far.round().astype(np.int32)], (36, 38, 175))
        got = eye.sign(im, -.45, (0, 0), 1200, 1600)
        assert got is not None and np.hypot(*(got[:2] - pose[:2])) < 60, (tilt, got)


def test_it_gets_up_before_it_looks_for_the_dock(rig12):
    r = rig12((-300, 40, 0)); r.body.close(); time.sleep(.6); r.mind.go_home(); h = r.mind.homing
    s = {"ai": True, "posture": "sitting", "walkLeftMs": 9000, "place": {"known": False}}
    r.body.state = dict(s); assert h.step() == 1.0 and not r.fb.orders                       # too little walking time left to get up: rest first
    r.body.state = dict(s, walkLeftMs=30000); h.step()
    assert r.fb.orders == [("turn", {"deg": "2"})] and not r.fh.pictures                     # the sign's size is only right from the walking crouch


def drawn(pose, low=0.0, claws=False, w=480, h=640):
    """The marker as the lens sees it, square by square. low: how much lower than usual the lens is. claws: something red and white before its upper corners."""
    s = 4; im = np.full((h * s, w * s, 3), 120, np.uint8); lens = dock.Lens(); n = 10; cell = dock.TAG_MM / 8
    bits = np.ones((n, n)); bits[1:-1, 1:-1] = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), dock.TAG_ID, 8) > 127
    for r in range(n):
        for c in range(n):
            y = np.array([c, c + 1, c + 1, c]); z = np.array([r, r, r + 1, r + 1])
            p = lens.project(pose, dock.FACE, (n / 2 - y) * cell, dock.TAG_Z + (n / 2 - z) * cell + low, w * s, h * s)
            cv2.fillPoly(im, [p.round().astype(np.int32)], (205,) * 3 if bits[r, c] else (25,) * 3)
    if claws:
        for x in (.24, .76): cv2.ellipse(im, (int(w * s * x), int(h * s * .14)), (26 * s, 45 * s), 20, 0, 360, (60, 70, 230), -1)
    return cv2.resize(im, (w, h), interpolation=cv2.INTER_AREA)


def test_sitting_on_the_dock_it_sees_whether_it_sits_right():
    """With its claws before the marker's corners."""
    eye = dock.Eye()
    for pose in ((0, 0, 0), (9, -8, .08), (-8, 6, -.1)):
        im = drawn(pose, low=24, claws=True)
        got = eye.close(im, (0, 0), 480, 640)
        assert got is not None and np.abs(got[:2] + (dock.NODS, 0) - pose[:2]).max() < 6, (pose, got)
    assert eye.close(np.full((640, 480, 3), 120, np.uint8), (0, 0), 480, 640) is None


def test_beside_the_contacts_it_comes_again(rig12):
    r = rig12((-300, 40, 0)); r.mind.go_home(); h = r.mind.homing; looks = iter([True, False]); h.beside = lambda: next(looks); h.WAIT_S = 0
    h = walk_home(r, 90)
    assert h.home and [o for o, _ in r.fb.orders].count("dock") == 2 and [o for o, _ in r.fb.orders].count("leave") == 1 and "contacts" not in h.end


def test_one_wrong_look_from_far_does_not_stay():
    """From 90 cm one look can be 40 degrees wrong. The next ones, from elsewhere, must win; and what the gyroscope is told in between must not matter."""
    true = np.array([-900.0, -300.0, -.1])
    class Far:
        def readings(self, *_):
            x, y, a = true; c, s = math.cos(a), math.sin(a); dx, dy = dock.FACE - x - dock.CAM_X * c, -y - dock.CAM_X * s
            seen = (dx * c + dy * s, dx * s - dy * c); facing = a - math.atan2(dy, dx)
            mirror = a - 2 * facing + .3 * facing * (len(errors) % 3)                            # the other way to read it moves about with the place
            return [(seen, mirror, 1.0), (seen, a, .9)] if len(errors) < 2 else [(seen, a, 1.0), (seen, mirror, .5)]
    f = dock.Finder(Far(), lambda big: (np.zeros((8, 8, 3)), (0, 0), (8, 8))); errors, believed = [], None
    for _ in range(5):
        got = f.look(believed); errors.append(abs(dock.turn_to(got[2], true[2])))
        true += (130, 60, .1); believed = got + (130, 60, .1)
    assert errors[0] > .3 and errors[-1] < .05, errors


def test_it_rests_before_the_way_in_and_not_in_the_middle(rig12):
    r = rig12((-300, 20, 0)); r.body.close(); time.sleep(.6); r.mind.go_home(); h = r.mind.homing; sent = []
    h.do = lambda cmd, **q: sent.append((cmd, q)) or .3
    h.finder.look = lambda believed=None: np.array([-300.0, 20.0, 0.0]); h.finder.votes = [1]; r.body.told = lambda *a: None
    s = {"ai": True, "posture": "ready", "place": {"known": True, "x": -300, "y": 20, "heading": 0}}
    r.body.state = dict(s, walkLeftMs=9000); h.step(); assert sent == [("sit", {})]
    r.body.state = dict(s, walkLeftMs=19500); h.step(); assert sent[-1][0] == "line"


def test_out_of_sight_of_the_dock_it_goes_on():
    """It has to turn away from the dock to get in front of it. It once turned back and forth until its time was up."""
    p = dock.Pilot(); at = np.array([-450.0, -330.0, 1.7]); assert p.next(None, at) == ("look",)
    assert p.next(None, at)[0] == "walk"
