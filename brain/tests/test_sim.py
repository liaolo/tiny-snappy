"""The real brain program against the 12-servo robot's own program, compiled for this computer, with simulated legs and a simulated camera (sim/robot.py).
A pretend AI answers. Not a test of the hardware: no real servo, WiFi, power bank, microphone or camera is in it. Takes about 5 minutes."""
import json
import signal
import subprocess
import sys
import time

import pytest

import test_brain
from test_brain import WALK, Script, only_this_computer, soon                # noqa: F401
from snappy import config, simulated, tools
from snappy.dock import Homing
from snappy.ledger import Ledger
from snappy.mind import Mind
from snappy.robot import Body, Head
from snappy.sight import Sight

pytestmark = pytest.mark.skipif(simulated.missing() is not None, reason=f"needs {simulated.missing()}")
WAIT = ("wait", {"seconds": 60})
MOVING = 0.35                                                   # radians a second at the quickest joint: below that nothing that matters moves


class SimRig:
    def __init__(self, tmp, *answers, args=(), place="floor"):
        self.cfg = config.load(); self.cfg["robot"]["kind"] = "simple12"
        self.sim = simulated.Simulated(*args)
        self.body, self.head = Body(self.sim.body), Head(f"127.0.0.1:{self.sim.head}", self.sim.head, self.sim.head)
        self.ai, self.out = Script(*answers), []
        self.mind = Mind(self.cfg, "Be nice.", place, self.body, self.head, Sight(448, 3), self.ai, Ledger(tmp / "log.jsonl", 1.0, 1000), out=self.out.append)
        self.body.alive_until = time.monotonic() + 5
        self.body.start()
        assert soon(lambda: self.body.seen)
        self.mind.allow(); assert soon(lambda: self.body.state.get("ai"))
        self.mind.next_look = 0

    def run(self, seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if until(): return True
            time.sleep(self.mind.step())
        return until()

    def walking(self): return self.body.state.get("currentCommand") == "forward"

    def stopped(self, since, wait=4.0):
        """Seconds from then until the last movement of any joint."""
        time.sleep(wait)
        rows = self.sim.tell(since=since)
        return max([r[0] - since for r in rows if r[5] > MOVING], default=0.0)

    def close(self): self.body.close(); self.sim.close()


@pytest.fixture
def sim(tmp_path):
    made = []
    def make(*a, **k): made.append(SimRig(tmp_path, *a, **k)); return made[-1]
    yield make
    for r in made: r.close()


def test_it_looks_gets_up_walks_turns_and_rests(sim):
    r = sim([WALK], [WALK], [("turn", {"direction": "left", "seconds": 3})], [WAIT], [WAIT], [WAIT], [WAIT], [WAIT])
    assert r.run(60, lambda: len(r.ai.seen) >= 4)
    said = [t for _, res, _ in r.ai.seen for _, t in res]
    assert "getting up first" in said[0] and "cm." in said[1] and "degrees to the left" in said[2], said
    p = r.sim.tell()["pose"]; assert 30 < p[0] < 75 and 14 < p[2] < 32, p
    assert all(j for _, _, j in r.ai.seen)                      # each time with a new picture from its nose
    assert r.run(60, lambda: r.body.state["posture"] == "sitting" and not r.body.state["servos"])      # nothing to do: down, servos off, though the program goes on
    assert r.sim.tell()["up"] > .95


@pytest.mark.parametrize("how", ["person", "halt"])
def test_stop_in_the_middle_of_a_walk(sim, how):
    r = sim([WALK], [WALK]); assert r.run(40, r.walking); time.sleep(.7)
    t = time.monotonic(); r.mind.stop() if how == "person" else r.body.halt()
    assert r.stopped(t) < 1.8
    assert bool(r.body.state["ai"]) == (how == "halt")


def test_the_wifi_goes_and_a_stop_is_not_forgotten(sim):
    r = sim([WALK], [WALK], *[[WALK]] * 9); assert r.run(40, r.walking); time.sleep(.5)
    t = time.monotonic(); r.sim.tell(wifi=False)
    time.sleep(.3); r.mind.stop()
    assert r.stopped(t) < 3
    r.run(8); r.sim.tell(wifi=True); before = r.sim.tell()["pose"]
    r.run(15); after = r.sim.tell()["pose"]
    assert abs(after[0] - before[0]) < 8 and not r.body.state["ai"] and not r.body.refusing        # it did not walk on when the WiFi came back
    r.mind.allow(); assert soon(lambda: r.body.state["ai"])


def test_the_answer_never_comes(sim):
    r = sim([WALK], [WALK]); assert r.run(60, lambda: len(r.ai.seen) == 2)
    n = r.sim.tell()["pose"]; r.ai.slow = lambda: time.sleep(45)
    assert r.run(30, lambda: len(r.ai.seen) == 3)
    s = r.body.state; assert s["posture"] == "sitting" and not s["servos"] and not s["busy"], s


def test_the_program_is_killed_in_the_middle_of_a_walk(sim, tmp_path):
    r = sim(); r.body.close(); time.sleep(.8)
    code = ("import sys,time;sys.path.insert(0,%r);from snappy.robot import Body;b=Body(%r);b.start();b.alive_until=time.monotonic()+99;time.sleep(.5);"
            "b.move('forward',4000,0);time.sleep(99)" % (str(config.HERE), r.sim.body))
    p = subprocess.Popen([sys.executable, "-c", code])
    try:
        assert soon(lambda: r.body.look()["currentCommand"] == "forward", 20); time.sleep(.5)
        t = time.monotonic(); p.send_signal(signal.SIGKILL)
        assert r.stopped(t) < 3
        assert soon(lambda: not r.body.look()["servos"], 40) and r.body.state["posture"] == "sitting"
    finally:
        p.kill()


def bench(tmp_path, *args):
    """sim/home_bench.py: the same homing code and the same robot program, on a clock of its own. A seed gives the same walk every time, however busy this computer is."""
    root = config.HERE.parent; out = tmp_path / "bench.json"
    subprocess.run([root / ".venv/bin/python", root / "brain/sim/home_bench.py", *args, "--jobs", "4", "--save", out], check=True, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, timeout=600)
    return json.loads(out.read_text())


def test_it_walks_home_from_34_cm(tmp_path):
    """Always the same walk, so this must always pass: on the contacts (6.5 mm along, 10 mm across) before homing's own time is up."""
    (r,) = bench(tmp_path, "--seeds", "1", "--first", "1", "--from", "340", "--robot", "0", "--at=-340,40,0")
    assert r["end"] == "contacts" and r["t"] < Homing.LIMIT_S and r["up"] > .7, r["trace"]


@pytest.fixture(scope="module")
def twelve(tmp_path_factory): return bench(tmp_path_factory.mktemp("bench"), "--seeds", "12", "--first", "5000", "--from", "600")


def test_most_robots_get_home_from_60_cm(twelve):
    """Twelve fixed starts with different robots, 60 cm away and looking anywhere. Expected: at least 9 on the contacts, no fall, and an honest word from every other one."""
    got = [r for r in twelve if r["end"] == "contacts"]
    assert len(got) >= 9 and all(r["up"] > .7 for r in twelve), [(r["seed"], r["robot"], r["end"], r["t"]) for r in twelve]
    assert all(r["end"] in ("contacts", "beside the contacts") or "Please" in r["end"] for r in twelve)


@pytest.mark.xfail(strict=False, reason="KNOWN WEAKNESS: about one way home in seven fails (7 of 48 simulated), and it takes about 6 minutes, at worst 15. See README")
def test_every_robot_gets_home_from_60_cm(twelve):
    assert all(r["end"] == "contacts" for r in twelve), [(r["seed"], r["robot"], r["end"], r["t"]) for r in twelve if r["end"] != "contacts"]


def test_going_home_over_the_network(sim):
    """In real time, through both servers: it finds the dock, walks in and either sits down there or says that it can't. When it says "on the dock", that is true.
    Whether it gets home is not asked here: in real time no two walks are the same. The tests above ask that."""
    r = sim(args=("--at=-560,60,180", "--dock-at=-900,100,180")); r.mind.go_home()
    assert r.run(Homing.LIMIT_S + 60, lambda: r.mind.homing.end), r.body.state
    h = r.mind.homing; x, y, a = r.sim.tell()["pose"]
    assert h.finder.proved and (h.home or "Please" in h.end), h.end
    if h.home: assert r.body.state["onDock"] and abs(x + 900) < 12 and abs(y - 100) < 14 and abs((a - 180 + 180) % 360 - 180) < 12, (x, y, a)
    assert not r.ai.seen                                        # no picture went to the AI on the way
