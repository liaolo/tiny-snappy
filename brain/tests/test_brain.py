"""Run from brain/:  python -m pytest -q      No robot, no key, no internet, no cost."""
import base64
import io
import json
import re
import socket
import sys
import time
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from snappy import config, fakes, tools
from snappy.config import Problem
from snappy.ledger import CapReached, Ledger
from snappy.mind import Mind
from snappy.providers import GiveUp, Reply, TryLater
from snappy.providers.nvidia import Nvidia
from snappy.robot import Body, Head, Lost, Refused
from snappy.safety import Limits, Pace
from snappy.sight import Sight


@pytest.fixture(autouse=True)
def only_this_computer(monkeypatch):
    real = socket.socket.connect
    def connect(self, where):
        assert where[0] in ("127.0.0.1", "::1"), f"a test tried to reach {where}"
        return real(self, where)
    monkeypatch.setattr(socket.socket, "connect", connect)
    for k in ("NVIDIA_API_KEY", "ANTHROPIC_API_KEY"):
        monkeypatch.delenv(k, raising=False)


class Clock:
    t = 1000.0
    def __call__(self): return self.t


def soon(test, s=3.0):
    end = time.monotonic() + s
    while time.monotonic() < end:
        if test():
            return True
        time.sleep(0.02)
    return False


class Script:
    """A model that answers what the test tells it to."""
    name, paid = "script", False
    def __init__(self, *answers): self.answers, self.seen, self.news, self.starts, self.slow = list(answers), [], [], 0, None
    def start(self, system, t): self.starts += 1
    def worst_cost(self, text, size): return 0.0
    def ask(self, text, results=(), jpeg=None, size=None):
        self.seen.append((text, list(results), jpeg))
        if self.slow: self.slow()
        a = self.answers.pop(0) if self.answers else []
        if isinstance(a, Exception): raise a
        return a if isinstance(a, Reply) else Reply([(f"i{n}", *c) for n, c in enumerate(a)])


class Rig:
    def __init__(self, tmp, *answers, place="floor", kind=None, **pictures):
        self.cfg = config.load()
        self.cfg["robot"]["kind"] = kind or self.cfg["robot"]["kind"]
        self.cfg["pictures"].update(pictures)
        self.fb, self.fh = fakes.FakeBody(), fakes.FakeHead()
        self.fh.jpeg = fakes.scene()
        self.body, self.head = Body(self.fb.address), Head(self.fh.address, self.fh.port, self.fh.port)
        self.ai, self.out = Script(*answers), []
        self.ledger = Ledger(tmp / "log.jsonl", 1.0, 1000)
        self.mind = Mind(self.cfg, "Be nice.", place, self.body, self.head, Sight(448, 3), self.ai, self.ledger, out=self.out.append)
        self.body.alive_until = time.monotonic() + 5
        self.body.start()
        assert soon(lambda: self.body.seen)
        self.body.allow(True)
        self.fb.log.clear()

    def once(self):
        """Until the model was asked once more."""
        n = len(self.ai.seen)
        end = time.monotonic() + 8
        while len(self.ai.seen) == n and time.monotonic() < end:
            self.mind.next_look = 0
            time.sleep(self.mind.step())
        assert len(self.ai.seen) == n + 1
        return self.ai.seen[-1]


@pytest.fixture
def rig(tmp_path):
    made = []
    def make(*a, **k):
        made.append(Rig(tmp_path, *a, **k))
        return made[-1]
    yield make
    for r in made:
        r.body.close()


WALK = ("walk", {"direction": "forward", "seconds": 2})


# ----- what a model may ask for
@pytest.mark.parametrize("name,args", [
    ("walk", {"direction": "forward", "seconds": 60}), ("walk", {"direction": "forward", "seconds": True}), ("walk", {"direction": "forward", "seconds": "2"}),
    ("walk", {"direction": "forward", "seconds": 2.0}), ("walk", {"direction": "forward"}), ("walk", {"direction": "up", "seconds": 1}),
    ("walk", {"direction": "forward", "seconds": 1, "speed": 9}), ("jump", {}), ("gesture", {"name": "get_up"}), ("servo", {"id": 1, "angle": 90}),
    ("say", {"text": 5}), ("say", {"text": " \n "}), ("walk", [1]), ("walk", None), (None, {}), (["walk"], {}), ("walk", {"direction": ["forward"], "seconds": 1})])
def test_nonsense_is_refused(name, args):
    assert tools.check(name, args) is None


def test_text_is_cleaned_and_one_move_at_a_time():
    assert tools.check("say", {"text": "a\x1b[2Jb\nc" + "x" * 500})["text"].startswith("a [2Jb c") and len(tools.check("say", {"text": "x" * 500})["text"]) == 200
    good, bad = tools.pick([WALK, ("turn", {"direction": "left", "seconds": 1}), ("say", {"text": "hi"}), ("say", {"text": "ho"}), ("mood", {"name": "happy"})])
    assert [g[0] for g in good] == ["walk", "say", "mood"] and bad == 2
    assert [g[0] for g in tools.pick([WALK, ("stop", {})])[0]] == ["stop"]


@pytest.fixture
def other_kit():
    yield tools.use
    tools.use("simple8")


@pytest.mark.parametrize("kind,folder,eyes", [("snappy18", "firmware/tiny-snappy", ["eyes.h", "eye-shape.h"]), ("simple8", "simple/firmware/tiny-snappy-simple", ["eyes.h"]),
                                              ("simple12", "simple12/firmware/tiny-snappy-12", ["eyes.h"])])
def test_every_move_exists_in_the_firmware(kind, folder, eyes, other_kit):
    other_kit(kind)
    at = Path(__file__).parents[2] / folder
    text, moods = (at / "brain-guard.h").read_text(), "".join((at / e).read_text() for e in eyes)
    for t in tools.TOOLS:
        if t["name"] in tools.MOVES:
            fields = list(t["parameters"]["properties"].items())
            if not fields: continue                               # "home": the computer's own work, see test_home.py
            for v in fields[0][1]["enum"]:
                cmd, ms = tools.to_firmware(t["name"], {fields[0][0]: v, "seconds": 4})
                assert cmd in ("sit", "stand") or f'"{cmd}"' in text
                assert cmd in ("sit", "stand") or cmd in fakes.LOOPS or cmd in fakes.ONCE
                assert ms <= 4000
    for m in tools.MOODS:
        assert f'"{m}"' in moods


def test_the_simple_robot_is_described_as_it_is(rig):
    r = rig([("look", {"direction": "left"})], kind="simple8")
    assert "four short legs" in r.mind.system and "can't move or hold" in r.mind.system and "{" not in r.mind.system
    for name, args in [("claws", {"position": "up"}), ("walk", {"direction": "left", "seconds": 1}), ("gesture", {"name": "salute"}), ("look", {"direction": "behind"})]:
        assert tools.check(name, args) is None                    # what only the other robot can do, or nobody
    r.once()
    assert soon(lambda: "look_left" in r.fb.log)


def test_an_unknown_robot_is_refused(tmp_path):
    text = (config.HERE / "config.toml").read_text(encoding="utf8")
    p = tmp_path / "c.toml"
    p.write_text(re.sub('kind = "[a-z0-9]+"', 'kind = "simple9"', text, count=1), encoding="utf8")
    with pytest.raises(Problem):
        config.load(p)



# ----- limits
def test_limits():
    c, cfg = Clock(), config.load()["limits"]
    l = Limits(cfg, "floor", c)
    assert l.refuse(*WALK, True) is None and "picture" in l.refuse(*WALK, False)
    assert l.shorten("walk", {"direction": "backward", "seconds": 4})["seconds"] == 1
    for _ in range(cfg["moves_a_minute"]): l.did(1)
    assert "minute" in l.refuse(*WALK, True)
    assert l.refuse("posture", {"position": "sit"}, False) is None
    c.t += 61
    assert l.refuse(*WALK, True) is None
    t = Limits(cfg, "table", c)
    assert t.refuse(*WALK, True) and t.refuse("turn", {"direction": "left", "seconds": 1}, True) and t.refuse("gesture", {"name": "wave"}, True) is None


def test_servos_get_their_rest():
    c, cfg = Clock(), config.load()["limits"]
    l = Limits(cfg, "floor", c)
    for n in range(100):
        l.did(4)
        if l.resting(): break
        c.t += 9
    hard = Limits(cfg, "floor", c); [hard.did(4, hard=True) for _ in range(8)]; assert hard.resting()
    assert l.resting() and "cooling" in l.refuse(*WALK, True)
    c.t += 4 + cfg["rest_s"] + 1
    assert l.refuse(*WALK, True) is None


def test_requests_a_minute():
    c = Clock(); p = Pace(3, c)
    for _ in range(3): assert p.wait() == 0; p.took()
    assert 59 < p.wait() <= 60
    c.t += 60; assert p.wait() == 0


# ----- money
def test_daily_caps(tmp_path):
    day = ["2026-12-28"]
    class D:
        def isoformat(self): return day[0]
    f = tmp_path / "u.jsonl"
    l = Ledger(f, 1.0, 5, D)
    e = l.reserve("m", 0.6)
    with pytest.raises(CapReached): l.reserve("m", 0.6)
    assert Ledger(f, 1.0, 5, D).used() == (1, 0.6)                   # an answer that never came stays counted, also after a restart
    l.settle(e, 0.01, {"in": 5})
    assert l.used() == (1, 0.01)
    for _ in range(4): l.reserve("m", 0)
    with pytest.raises(CapReached): l.reserve("m", 0)
    day[0] = "2026-12-29"; l.reserve("m", 0.9)
    f.write_text(f.read_text() + "{half a li")
    with pytest.raises(Problem): Ledger(f, 1.0, 5, D)
    l.path = tmp_path / "no" / "u.jsonl"
    with pytest.raises(CapReached): l.reserve("m", 0)


def test_cap_makes_it_sit(rig):
    r = rig([WALK]); r.ledger.max_n = 0
    r.mind.next_look = 0; r.mind.step()
    assert not r.ai.seen and "sit" in r.fb.log and "daily limit" in r.out[-1]


# ----- the loop with the pretend robot
def test_it_walks_and_looks_again(rig):
    r = rig([WALK], [("wait", {"seconds": 5})])
    assert r.once()[2] and r.fb.log == ["forward"]
    t = time.monotonic(); r.once()
    assert time.monotonic() - t > 1.5 and r.ai.seen[1][1] == [("i0", "Done.")]


def test_nothing_new_nothing_asked(rig):
    r = rig([("wait", {"seconds": 60})]); r.once()
    end = time.monotonic() + 3
    while time.monotonic() < end: time.sleep(r.mind.step())
    assert len(r.ai.seen) == 1
    r.fh.jpeg = fakes.scene(6)                                       # the ball rolled: look, long before the minute is over
    end = time.monotonic() + 4
    while time.monotonic() < end and len(r.ai.seen) == 1:
        r.mind.next_look -= 2; time.sleep(r.mind.step())
    assert len(r.ai.seen) == 2


def test_stop_while_it_thinks(rig):
    r = rig([WALK, ("say", {"text": "go"})])
    r.ai.slow = lambda: (r.mind.stop(), time.sleep(0.1))
    r.once(); time.sleep(0.8)
    assert "forward" not in r.fb.log and not r.fb.ai and not any(o.startswith("Snappy") for o in r.out)
    for _ in range(5): r.mind.step()
    assert len(r.ai.seen) == 1                                       # and it isn't even asked until a person allows it
    with pytest.raises(Refused): r.body.move("forward", 1000, r.body.stops)


def test_stop_beats_a_move_on_its_way(rig):
    r = rig()
    old = r.body.stops; r.body.stop_now().join()
    with pytest.raises(Refused): r.body.move("forward", 1000, old)
    assert r.fb.log.count("STOP") == 3


def test_person_first(rig):
    r = rig([WALK]); r.fb.person()
    time.sleep(0.6); r.mind.next_look = 0; r.mind.step()
    assert not r.ai.seen and "driving" in r.out[-1]


def test_dead_man(rig):
    r = rig(); r.body.move("forward", 4000, r.body.stops)
    r.body.alive_until = 0                                           # the main loop hangs: no more beats
    time.sleep(2.0); r.body.board.ask("GET", "/api/status")
    assert r.fb.stopped_by_silence == 1


def test_camera_lost(rig):
    r = rig([WALK]); r.fh.camera_on = False
    r.mind.next_look = 0; r.mind.step()
    assert not r.ai.seen and "sit" in r.fb.log and "No picture" in r.out[-1]


def test_body_lost(rig):
    r = rig([WALK]); r.fb.server.shutdown(); r.fb.server.server_close()
    r.body.seen = time.monotonic() - 10
    assert r.mind.step() == 1.0 and not r.ai.seen and "does not answer" in r.out[-1]


def test_api_trouble_means_standing_still(rig):
    r = rig(TryLater("busy", 30), [WALK]); r.once()
    assert r.fb.log == [] and 29 < r.mind.not_before - time.monotonic() <= 30
    r.mind.not_before = 0; r.once(); assert r.fb.log == ["forward"]


@pytest.mark.parametrize("answer", [[("walk", {"direction": "forward", "seconds": 99})], [("fly", {})], Reply(text="I will walk now"), Reply(note="cut off")])
def test_bad_answers_do_nothing(rig, answer):
    r = rig(answer); r.once()
    assert r.fb.log == [] and not any(o.startswith("Snappy") for o in r.out)


def test_plain_words_are_an_answer_only_to_a_person(rig):
    r = rig(Reply(text="Hello you!")); r.mind.hear("hi"); r.once()
    assert "Snappy: Hello you!" in r.out


def test_table(rig):
    r = rig([WALK], place="table"); r.once()
    assert r.fb.log == []


def test_talking_works_with_the_ai_off(rig):
    r = rig([("say", {"text": "hi"}), WALK]); r.body.allow(False); r.fb.log.clear()
    r.mind.hear("hello"); r.once()
    assert "Snappy: hi" in r.out and r.fb.log == []


def test_fresh_conversation_keeps_the_notes(rig):
    r = rig([("remember", {"note": "the ball is red"})]); r.once(); r.mind.turns = 0
    assert "the ball is red" in r.once()[0] and r.ai.starts == 2


# ----- pictures and privacy
def face():
    return (Path(__file__).parent / "drawn-face.jpg").read_bytes()


def test_a_face_never_leaves(rig):
    r = rig([WALK]); r.fh.jpeg = face()
    text, _, jpeg = r.once()
    assert jpeg is None and "stays private" in text and r.fb.log == []     # and it doesn't walk without a picture


def test_modes(rig):
    r = rig([], [], send="asked"); assert r.once()[2] is None
    r.mind.hear("Snappy, what do you see?"); assert r.once()[2]
    r.mind.cfg["pictures"]["send"] = "never"; assert r.once()[2] is None


def test_all_is_refused_for_nvidia(tmp_path):
    f = tmp_path / "c.toml"; t = (config.HERE / "config.toml").read_text()
    f.write_text(t.replace('send = "no_faces"', 'send = "all"'))
    with pytest.raises(Problem, match="forbid"): config.load(f)
    f.write_text(t.replace('send = "no_faces"', 'send = "all"').replace('provider = "nvidia"', 'provider = "claude"')); config.load(f)


def test_sight():
    s = Sight(448, 3)
    assert s.open(b"\xff\xd8 broken") is None and s.open(fakes.scene()[:3000]) is None
    im = s.open(fakes.scene(), 90); assert im.size == (480, 640)
    a, b = s.open(fakes.scene()), s.open(fakes.scene(6))
    assert s.changed(a) and not s.changed(a) and s.changed(b)
    assert not s.changed(b.point(lambda v: int(v * 0.8)))                    # a lamp dims: nothing new
    withexif = io.BytesIO(); e = Image.Exif(); e[270] = "secret place"; a.save(withexif, "JPEG", exif=e)
    j, size = s.small_jpeg(s.open(withexif.getvalue())); assert size == (448, 336) and b"secret" not in j


# ----- keys
def test_key_file(tmp_path, monkeypatch):
    f = tmp_path / ".env"
    with pytest.raises(Problem): config.key(path=f)
    f.write_text("# x\nexport NVIDIA_API_KEY='abc-1'\n"); assert config.key(path=f) == "abc-1"
    f.write_text("NVIDIA_API_KEY=\n")
    with pytest.raises(Problem): config.key(path=f)
    monkeypatch.setenv("NVIDIA_API_KEY", "env-1"); assert config.key(path=f) == "env-1"


# ----- NVIDIA, against a pretend NVIDIA on this computer
class Api:
    def __init__(self, *answers, models=("a", "b")):
        import http.client
        self.answers, self.got = list(answers), []
        def handle(h, how, path, q, body):
            assert h.headers["Authorization"] == "Bearer k-secret"
            if path == "/v1/models": return h.reply(200, {"data": [{"id": m} for m in models]})
            self.got.append(json.loads(body))
            code, d, *hd = self.answers.pop(0)
            h.reply(code, d, **(hd[0] if hd else {}))
        self.s = fakes.serve(handle)
        ai = {"nvidia_models": ["a", "b"], "nvidia_tools": "auto", "timeout_s": 2}
        self.n = Nvidia(ai, "k-secret", lambda t: http.client.HTTPConnection("127.0.0.1", self.s.server_port, timeout=t))
        self.n.start("rules", tools.TOOLS)


def ok(*calls, text=None, **more):
    m = {"role": "assistant", "content": text}
    if calls: m["tool_calls"] = [{"id": "z", "type": "function", "function": {"name": n, "arguments": a if isinstance(a, str) else json.dumps(a)}} for n, a in calls]
    return 200, {"choices": [{"message": m}], "usage": {"prompt_tokens": 7, "completion_tokens": 3}}


def test_nvidia_request_and_history():
    a = Api(ok(WALK), ok(text="fine")); r = a.n.ask("one", (), b"\xff\xd8pic", (448, 336))
    i, name, args = r.calls[0]
    assert (name, args) == WALK and r.usd == 0 and r.tokens == {"in": 7, "out": 3}
    b = a.got[0]; assert b["model"] == "a" and len(b["tools"]) == len(tools.TOOLS)
    assert base64.b64decode(b["messages"][-1]["content"][1]["image_url"]["url"].split(",")[1]) == b"\xff\xd8pic"
    a.n.ask("two", [(i, "Done.")])
    m = a.got[1]["messages"]; assert [x["role"] for x in m] == ["system", "user", "assistant", "tool", "user"]
    assert m[3] == {"role": "tool", "tool_call_id": i, "content": "Done."} and "base64" not in json.dumps(m)      # old pictures don't go out again


def test_nvidia_retired_models():
    a = Api(models=("b",)); assert a.n.choose() == "b" and "no longer offered" in a.n.news[0]
    with pytest.raises(GiveUp): Api(models=("x",)).n.choose()
    a = Api((410, {}), ok(WALK)); assert a.n.ask("x").calls and a.got[1]["model"] == "b"
    with pytest.raises(GiveUp): Api((404, {}), (404, {})).n.ask("x")


def test_nvidia_json_instead_of_tools():
    a = Api((400, {"detail": "tools"}), ok(text='<think>{"actions": 1}</think>Sure: {"actions":[{"tool":"walk","arguments":{"direction":"forward","seconds":2}}]}'), ok(text="no json"))
    r = a.n.ask("x"); assert r.calls[0][1:] == WALK and "tools" not in a.got[1] and "JSON" in a.got[1]["messages"][0]["content"]
    assert a.n.ask("y").calls == []


@pytest.mark.parametrize("d", [{}, {"choices": []}, {"choices": [{"message": None}]}, [], {"choices": [{"message": {"content": 5, "tool_calls": "x"}}]}, b"<html>"])
def test_nvidia_nonsense(d):
    assert tools.pick([(n, a) for _, n, a in Api((200, d)).n.ask("x").calls])[0] == []


def test_nvidia_broken_arguments():
    r = Api(ok(("walk", '{"direction": "forw'))).n.ask("x")
    assert tools.pick([(n, a) for _, n, a in r.calls]) == ([], 1)


def test_nvidia_trouble():
    with pytest.raises(TryLater) as e: Api((429, {}, {"Retry_After": "17"})).n.ask("x")
    assert e.value.after == 17
    with pytest.raises(TryLater): Api((503, {})).n.ask("x")
    with pytest.raises(GiveUp) as e: Api((401, {})).n.ask("x")
    assert "k-secret" not in str(e.value)
    a = Api(); a.s.shutdown(); a.s.server_close()
    with pytest.raises(TryLater): a.n.ask("x")


# ----- Claude: the real SDK against a pretend API on this computer
def claude(model, *answers):
    anthropic = pytest.importorskip("anthropic")
    from snappy.providers.claude import Claude
    got, answers = [], list(answers)
    def handle(h, how, path, q, body):
        got.append((json.loads(body), dict(h.headers)))
        code, d = answers.pop(0); h.reply(code, d)
    s = fakes.serve(handle)
    c = Claude({"claude_model": model, "timeout_s": 2}, anthropic.Anthropic(api_key="k", base_url=f"http://127.0.0.1:{s.server_port}", max_retries=0))
    c.start("rules", tools.TOOLS)
    return c, got


def msg(stop, *content, **usage):
    return 200, {"id": "m", "type": "message", "role": "assistant", "model": "claude-haiku-5-5", "stop_reason": stop, "stop_sequence": None, "content": list(content),
                 "usage": {"input_tokens": 100, "output_tokens": 50, "cache_creation_input_tokens": 2000, "cache_read_input_tokens": 0, **usage}}


def test_claude():
    use = {"type": "tool_use", "id": "t1", "name": "walk", "input": WALK[1]}
    c, got = claude("claude-haiku-5-5", msg("tool_use", {"type": "thinking", "thinking": "", "signature": "s"}, use), msg("max_tokens", use), msg("end_turn", {"type": "text", "text": "ok"}))
    worst = c.worst_cost("x" * 3000, (448, 336)); r = c.ask("one", (), b"\xff\xd8", (448, 336))
    assert r.calls == [("t1", *WALK)] and 0 < r.usd < worst and abs(r.usd - (100 * .1 + 50 * .5 + 2000 * .125) / 1e6) < 1e-12
    body = got[0][0]; assert "fallbacks" not in body and "thinking" not in body and all(t["strict"] for t in body["tools"])
    r = c.ask("two", [("t1", "Done.")]); assert r.calls == [] and "max_tokens" in r.note and r.usd > 0          # cut off: nothing is done, but it is paid
    c.ask("three", [("t1", "Done.")])
    m = got[2][0]["messages"]; assert [x["role"] for x in m] == ["user", "assistant", "user"] and m[1]["content"][0]["type"] == "thinking"
    assert m[2]["content"][0] == {"type": "tool_result", "tool_use_id": "t1", "content": "Done."} and m[2]["content"][-1]["text"] == "three"


def test_claude_opus_and_errors():
    err = lambda t: {"type": "error", "error": {"type": t, "message": "x"}}
    c, got = claude("claude-opus-5-6", msg("end_turn"), (401, err("authentication_error")), (429, err("rate_limit_error")), (529, err("overloaded_error")), (400, err("invalid_request_error")))
    c.ask("x"); assert got[0][0]["fallbacks"] == "default" and "server-side-fallback" in str(got[0][1])
    for e in (GiveUp, TryLater, TryLater, GiveUp):
        with pytest.raises(e): c.ask("x")
    from snappy.providers.claude import Claude
    with pytest.raises(Problem): Claude({"claude_model": "claude-unknown", "timeout_s": 2})


# ----- hearing
class FakeStt:
    def __init__(self, *t): self.t = list(t)
    def hear(self, pcm): return self.t.pop(0), "en"


def ears(*texts, head=None):
    from snappy.speech.ears import Ears
    c, log = Clock(), []
    e = Ears(head, FakeStt(*texts), config.load()["speech"], lambda: log.append("STOP"), lambda t, l: log.append(t), c)
    return e, c, log


def test_who_is_meant():
    e, c, log = ears()
    assert e.judge("Nice weather today", "en", False, False) == "ignored"
    e.judge("Snappy, dance!", "en", False, False); e.judge("and now sing", "en", False, False)        # no name needed right after
    c.t += 30; assert e.judge("and now sing", "en", False, False) == "ignored"
    e.push_to_talk(); e.judge("hello there", "en", False, False)
    assert log == ["Snappy, dance!", "and now sing", "hello there"]
    assert e.judge("סְנַאפִּי, בוא הנה", "he", False, False) == "said"


@pytest.mark.parametrize("t", ["Stop!", "please STOP now", "עצור!", "עָצוֹר", "סנאפי תעצור", "Snappy, freeze."])
def test_stop_words(t):
    e, _, log = ears(); assert e.judge(t, "", False, True) == "stop" and log == ["STOP"]


def test_echo():
    e, _, log = ears(); e.push_to_talk(); e.speaking("I will never stop dancing")
    assert e.judge("I will never stop dancing", "en", True, False) == "ignored" and log == []          # its own voice
    e.speaking("Look, a red ball"); assert e.judge("stop", "en", True, False) == "stop"                # a person, over its voice
    assert e.judge("whirr", "en", False, True) == "ignored"                                            # servos


def test_cutter():
    from snappy.speech.ears import Cutter
    r = np.random.default_rng(1); cut, out = Cutter(), []
    def feed(level, s):
        for _ in range(int(s / 0.032)):
            d = cut.add((r.normal(0, level, 512)).astype(np.int16).tobytes())
            if d: out.append(len(d) / 32000)
    feed(60, 2); assert not out
    feed(3000, 1.2); feed(60, 1); assert len(out) == 1 and 1.2 < out[0] < 2.3
    feed(3000, 0.1); feed(60, 1); assert len(out) == 1                                                 # a click
    feed(3000, 30); feed(60, 1); assert max(out) <= 12.1


def test_microphone_off_and_lost():
    fh = fakes.FakeHead(); e, _, log = ears("stop", head=Head(fh.address, fh.port, fh.port)); e.start()
    assert soon(lambda: e.connected)
    e.on = False; assert soon(lambda: not e.connected)                                                 # the connection is closed, so the board stops listening
    e.on = True; assert soon(lambda: e.connected)
    t = np.arange(16000) / 16000; fh.say_into_mic((8000 * np.sin(2 * np.pi * 300 * t)).astype(np.int16).tobytes())
    assert soon(lambda: log == ["STOP"], 5); e.close()
    with pytest.raises(Lost): next(iter(Head("127.0.0.1:9", 9, 9).listen(lambda: True)))


def test_speaking_is_marked(rig):
    r = rig([("say", {"text": "hi"})]); marks = []
    class E:
        on = connected = True
        def hot(self): return True
        def speaking(self, t): marks.append(t)
        def silent(self): marks.append("end")
    class V:
        def say(self, t): return b"\0" * 6400
    r.mind.ears, r.mind.voice = E(), V(); r.once()
    assert soon(lambda: marks == ["hi", "end"]) and r.fh.spoken == [0.2]
    assert soon(lambda: r.fb.signs == {"mic": "1", "listen": "1"})                                     # the green signs in the eyes


# ----- one board, and the battery
def test_one_address_or_two():
    from snappy.robot import boards
    b, h = boards(config.load()["robot"])
    assert (b.board.host, b.board.port) == ("tiny-snappy.local", 80) and (h.board.host, h.board.port, h.mic_port, h.speak_port) == ("tiny-snappy.local", 83, 83, 83)
    b, h = boards({"address": "a.local", "head": "h.local"})
    assert (b.board.host, h.board.host, h.board.port, h.mic_port, h.speak_port) == ("a.local", "h.local", 80, 81, 82)


def test_low_battery_moves_nothing_and_says_so(rig):
    r = rig([WALK]); r.fb.low = True
    assert soon(lambda: r.body.state.get("batteryLow"))
    r.mind.step(); assert "battery is low" in r.out[-1] and not r.ai.seen
    r.mind.hear("come here"); r.once()
    assert "battery is low" in r.ai.seen[-1][0] if isinstance(r.ai.seen[-1], tuple) else "battery is low" in str(r.ai.seen[-1])
    time.sleep(.2); assert "forward" not in r.fb.log


def test_glances_less_when_nothing_stirs(rig):
    r = rig(); c = {"t": 1000.0}; r.mind.clock = lambda: c["t"]; n = []
    r.head.frame = lambda: n.append(c["t"]) or (fakes.scene(), 0)
    r.mind.sight.changed = lambda im: False; r.mind.look_every = 1000; r.mind.next_look = 1998.0; r.mind.stirred = 1000.0
    for _ in range(300): c["t"] += .2; r.mind.step()
    early = [t for t in n if t < 1020]; late = [t for t in n if t > 1025]
    assert 15 <= len(early) <= 21 and 6 <= len(late) <= 10


# ----- found by running it against the 12-servo robot's own program (test_sim.py)
def test_a_stop_that_did_not_get_through_is_repeated(rig):
    r = rig([WALK]); real, away = r.body.board.ask, [True]
    def ask(*a, **k):
        if away[0]: raise Lost("no WiFi")
        return real(*a, **k)
    r.body.board.ask = ask
    r.body.stop_now().join(); assert r.body.refusing and r.fb.ai
    with pytest.raises(Refused): r.body.move("forward", 1000, r.body.stops)          # even with the newest count of stops
    r.body.alive_until = 0; away[0] = False                          # and though the main loop hangs
    assert soon(lambda: not r.fb.ai) and soon(lambda: not r.body.refusing) and "forward" not in r.fb.log
    r.mind.allow(); assert r.fb.ai


def test_beats_only_while_it_may_have_to_move(rig):
    r = rig(); r.body.alive_until = time.monotonic() + 60
    posts = []; real = r.body.board.ask
    r.body.board.ask = lambda how, path, *a, **k: posts.append(how) or real(how, path, *a, **k)
    time.sleep(1.5); assert set(posts) == {"GET"}                    # only asks how it is, so that the robot's own rest timer runs
    r.body.move("wave", 0, r.body.stops); posts.clear(); time.sleep(1); assert set(posts) == {"POST"}
    r.body.awake_until = 0; r.fb.playing = None; assert soon(lambda: not r.body.state.get("busy")); time.sleep(.6); posts.clear(); time.sleep(1); assert set(posts) == {"GET"}
    r.body.listening = True; assert soon(lambda: r.fb.signs.get("listen") == "1")                         # the eyes still show it


def test_the_robot_tells_how_far_it_went(rig):
    r = rig([WALK], [("turn", {"direction": "right", "seconds": 2})], [WALK], kind="simple12")
    at = {"known": False, "x": 0.0, "y": 0.0, "heading": 179.0}
    r.body.state = {"ai": True, "posture": "ready", "walkLeftMs": 30000, "place": dict(at)}; r.body.close(); time.sleep(.6)
    def now(**k): at.update(k); r.body.state = {"ai": True, "posture": "ready", "walkLeftMs": 30000, "place": dict(at)}; r.body.seen = time.monotonic(); r.mind.moving_until = 0
    now(); r.once(); now(x=-57.0, y=3.0); assert r.once()[1] == [("i0", "Done: about 6 cm.")]
    now(heading=163.0); assert r.once()[1] == [("i0", "Done: about 16 degrees to the right.")]
    now(); assert r.once()[1] == [("i0", "Not done: you did not move.")]


def test_12_servos_it_gets_up_first_and_keeps_its_breaks(rig):
    r = rig(kind="simple12"); r.body.close(); time.sleep(.6)
    act = lambda name, a, **s: (setattr(r.body, "state", {"ai": True, "posture": "ready", "walkLeftMs": 30000, **s}), r.mind.act(name, a, True, True, r.body.stops))[1]
    assert "getting up first" in act("walk", WALK[1], posture="sitting") and r.fb.log == ["turn"]
    assert "break" in act("walk", WALK[1], walkLeftMs=4000) and "break" in act("turn", {"direction": "left", "seconds": 1}, posture="sitting", walkLeftMs=9000)
    assert r.fb.log == ["turn"]
    assert act("walk", {"direction": "forward", "seconds": 4}) == "Done." and r.fb.log[-1] == "forward" and r.out[-1].strip() == "walk forward 2"


def test_on_an_open_table_it_does_not_back_off_the_dock(rig):
    r = rig(place="table", kind="simple12"); r.body.close(); time.sleep(.6); r.body.state = {"ai": True, "onDock": True}
    for name, a in (("gesture", {"name": "wave"}), ("posture", {"position": "stand"}), ("look", {"direction": "up"})):
        assert "never walk" in r.mind.act(name, a, True, True, r.body.stops)
    assert r.fb.log == []


def test_a_dead_servo_board_is_said(rig):
    r = rig([WALK]); r.body.close(); time.sleep(.6); r.body.state = {"ai": True, "servoFault": True, "servoBoard": False}; r.mind.next_look = 0
    r.mind.step(); assert "Check its plugs" in r.out[-1] and not r.ai.seen


def test_a_speaker_that_refuses_is_said(rig):
    r = rig(); real = r.head.board.ask
    r.head.board.ask = lambda how, path, *a, **k: (503, {}, b"") if path == "/speak" else real(how, path, *a, **k)
    with pytest.raises(Lost): r.head.speak(b"\0" * 3200)


def test_12_servos_never_walk_further_than_they_see(tmp_path):
    text = (config.HERE / "config.toml").read_text(encoding="utf8"); p = tmp_path / "c.toml"
    p.write_text(re.sub(r"forward_s = [0-9.]+", "forward_s = 4", re.sub('kind = "[a-z0-9]+"', 'kind = "simple12"', text, count=1)), encoding="utf8")
    assert config.load(p)["limits"]["forward_s"] == 2


def test_the_pretend_ai_looks():
    from PIL import ImageDraw
    from snappy.providers.fake import Fake
    def view(box):
        im = Image.new("RGB", (336, 448), (190, 190, 185)); d = ImageDraw.Draw(im); d.rectangle([0, 224, 336, 448], fill=(180, 150, 120))
        if box: d.rectangle([110, 150, 230, 340], fill=(30, 60, 130))
        b = io.BytesIO(); im.save(b, "JPEG"); return b.getvalue()
    for box, want in ((False, "walk"), (True, "turn")):
        f = Fake(); f.start("", []); assert want in [n for _, n, _ in f.ask("State.", [], view(box)).calls]
