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
            data |= {"onDock": self.b.docked, "gyro": True, "walkLeftMs": 30000, "place": {"known": self.b.known, "x": x, "y": y, "heading": math.degrees(t)}}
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
