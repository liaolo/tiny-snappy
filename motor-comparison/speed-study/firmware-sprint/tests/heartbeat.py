"""Does the computer's "I'm still here" keep the robot standing for ever? The programs themselves, on a pretend chip with simulated legs.   .venv/bin/python <this file>
1. the real firmware as it is: shows the fault   2. the real firmware plus one line, in a temporary copy   3. this trial copy, which has the line
The line, in motionTask():   while (xQueueReceive(orders, &o, 0)) { obey(o); if (o.kind != Order::Beat) busyMs = now; }"""
import json
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "brain/sim"))
import robot as R

OLD, NEW = "{ obey(o); busyMs = now; }", "{ obey(o); if (o.kind != Order::Beat) busyMs = now; }"
WORK = ROOT / ".work/heartbeat"
real = R.compiled


def sim(ino, name):
    R.compiled = lambda: real(ino, WORK / name)
    s = R.Sim(0, at=(-600, 0, 0), looks=False); s.ask("POST", "/api/ai", "allow=1"); return s


def go(s, seconds, beats=True, until=None):
    """-> seconds it took. beats: every quarter of a second, as brain/ sends them."""
    for i in range(int(seconds * 50)):
        s.tick()
        if beats and i % 12 == 0: s.ask("POST", "/api/brain", "mic=0")
        if until and i % 5 == 0 and until(state(s)): return i / 50
    return seconds


def state(s): return json.loads(s.ask("GET", "/api/status")[1])


def check(ino, name):
    s = sim(ino, name); out = {}
    go(s, .5); s.ask("POST", "/api/brain", "cmd=turn&deg=2")
    go(s, 40, until=lambda j: j["posture"] == "ready" and not j["busy"])
    out["sits down after, s"] = go(s, 90, until=lambda j: j["posture"] == "sitting" and not j["busy"])
    out["servos off after, s"] = out["sits down after, s"] + go(s, 30, until=lambda j: not j["servos"])
    s = sim(ino, name); go(s, .5); s.ask("POST", "/api/brain", "cmd=go&mm=200"); x = s.pose[-1][0]                       # walking with beats goes on to its end
    go(s, 40, until=lambda j: j["posture"] == "ready" and not j["busy"]); out["200 mm walk went, mm"] = round(float(s.pose[-1][0] - x))
    s = sim(ino, name); go(s, .5); s.ask("POST", "/api/brain", "cmd=forward&ms=20000"); go(s, 14); moving = state(s)["busy"]   # beats end in the middle of a walk
    out["silence stops a walk after, s"] = go(s, 10, beats=False, until=lambda j: not j["busy"]) if moving else None
    return out


if __name__ == "__main__":
    line = WORK / "real-plus-line-source"
    shutil.copytree(R.INO, line, dirs_exist_ok=True); p = line / "tiny-snappy-12.ino"; t = p.read_text(); assert t.count(OLD) == 1; p.write_text(t.replace(OLD, NEW))
    a, b, c = check(R.INO, "real"), check(line, "real-plus-line"), check(Path(__file__).resolve().parents[1] / "tiny-snappy-12", "copy")
    for n, q in (("real, as it is", a), ("real + the line", b), ("this copy", c)): print(f"{n:16}", q)
    assert a["sits down after, s"] == 90, "the fault is gone from the real firmware: this test is out of date"
    for q in (b, c):
        assert q["sits down after, s"] < 20 and q["servos off after, s"] < 25 and 150 < q["200 mm walk went, mm"] < 260 and q["silence stops a walk after, s"] < 4, q                 # 1 s of silence, then the stride is finished
    print("passed")
