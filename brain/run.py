#!/usr/bin/env python3
"""Tiny Snappy's mind. Runs on your computer; the robot must be on the same WiFi.

  python run.py --fake       try it without a robot, a key or the internet
  python run.py --sim        the same, with a simulated 12-servo robot that runs the real robot's own program
  python run.py              the real thing
  python run.py --estimate   what an hour costs
"""
import argparse
import socket
import sys
import time

from snappy import config
from snappy.config import HERE, Problem


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--fake", action="store_true", help="pretend robot and pretend AI")
    p.add_argument("--sim", action="store_true", help="simulated 12-servo robot and pretend AI")
    p.add_argument("--place", choices=["floor", "border", "table"], help="where the robot stands; asked if you leave it out")
    p.add_argument("--quiet", action="store_true", help="no microphone and no voice")
    p.add_argument("--seconds", type=float, help="end by itself after this long")
    p.add_argument("--estimate", action="store_true", help="show the cost of an hour and end")
    a = p.parse_args()
    cfg = config.load()
    pretend = a.fake or a.sim
    if a.estimate:
        from snappy.estimate import table
        return print(table(cfg))
    lock = socket.socket()
    try:
        lock.bind(("127.0.0.1", 47654))                        # two minds would fight over one robot, and over the daily limit
    except OSError:
        raise Problem("It is already running in another window.")

    from snappy import fakes, providers
    from snappy.keys import HELP, Keys
    from snappy.ledger import Ledger
    from snappy.mind import Mind
    from snappy.robot import Body, Head, Lost, Refused, boards
    from snappy.sight import Sight

    simulated = None
    if pretend:
        cfg["ai"]["provider"] = "fake"
    if a.sim:
        from snappy.simulated import Simulated
        cfg["robot"]["kind"] = "simple12"
        print("Starting the simulated robot (the first time it is compiled: about half a minute)...")
        simulated = Simulated()
        body, head = Body(simulated.body), Head(f"127.0.0.1:{simulated.head}", simulated.head, simulated.head)
    elif a.fake:
        fake_body, fake_head = fakes.FakeBody(), fakes.FakeHead()
        body, head = Body(fake_body.address), Head(fake_head.address, fake_head.port, fake_head.port)
    else:
        body, head = boards(cfg["robot"])
    place = a.place or ("floor" if pretend else None)
    while place is None:
        said = input("Where is the robot? f = on the floor, b = on a table with a border all around, t = on an open table: ").strip().lower()
        place = {"f": "floor", "b": "border", "t": "table"}.get(said[:1])
    ai = providers.make(cfg)
    try:
        print(f"Thinking with: {ai.choose()}")
    except (providers.TryLater, providers.GiveUp) as e:
        raise Problem(str(e))
    finally:
        for n in ai.news:
            print(n)
        ai.news = []
    if cfg["ai"]["provider"] == "nvidia":
        print("NVIDIA's free trial: for testing only, no pictures of people and no personal data. Your use is logged. See the README.")
    ledger = Ledger(HERE / "logs" / ("fake.jsonl" if pretend else "usage.jsonl"), cfg["ai"]["max_dollars_a_day"], cfg["ai"]["max_requests_a_day"])
    pic = cfg["pictures"]
    voice = stt = ears = None
    if cfg["speech"]["on"] and not a.quiet:
        from snappy.speech.stt import Whisper
        from snappy.speech.tts import MacVoice
        voice = MacVoice(cfg["speech"]["voices"])
        if voice.missing:
            print("No voice called", ", ".join(voice.missing), "on this computer: add it in System Settings > Accessibility > Spoken Content.")
        try:
            stt = Whisper(cfg["speech"]["model"], cfg["speech"]["languages"], ["Snappy", "סנאפי", "stop", "עצור"])
        except Exception as e:
            print(f"It can't hear: the speech model did not load ({type(e).__name__}). Typing works.")
    mind = Mind(cfg, config.goal(), place, body, head, Sight(pic["width"], pic["change"]), ai, ledger, voice=voice)
    if stt:
        from snappy.speech.ears import Ears
        ears = mind.ears = Ears(head, stt, cfg["speech"], mind.stop, mind.hear)
        ears.moving = lambda: bool(body.state.get("busy"))

    def mic():
        if ears:
            ears.on = not ears.on
            print("Microphone ON (green dots under the eyes)" if ears.on else "Microphone OFF")

    def one_picture():
        mind.one_picture, mind.next_look = True, 0

    def quit_():
        mind.running = False

    keys = Keys({" ": mind.stop, "r": mind.allow, "l": lambda: ears and ears.push_to_talk(), "m": mic, "p": one_picture, "t": mind.hear, "h": mind.go_home, "n": mind.not_charging, "q": quit_})
    body.alive_until = time.monotonic() + 5
    body.start()
    if ears:
        ears.start()
    has_keys = keys.start()
    print(HELP if has_keys else "No keyboard here: use the STOP and AI buttons on the robot's own page.")
    try:
        time.sleep(0.5)
        if pretend:
            mind.allow()
        else:
            body.stop_now()                                    # permission left over from a program that ended badly: a person must press r again
        mind.run(time.monotonic() + a.seconds if a.seconds else None)
    except KeyboardInterrupt:
        pass
    except providers.GiveUp as e:
        print(e)
    finally:
        keys.close()
        if ears:
            ears.close()
        body.alive_until = time.monotonic() + 5
        mind.sit()
        try:
            for _ in range(30):                                # let it sit down, then take the AI's permission away
                time.sleep(0.1)
                if not body.beat().get("busy"):
                    break
            body.allow(False)
        except (Lost, Refused):
            pass
        body.close()
        if simulated:
            simulated.close()
        n, usd = ledger.used()
        print(f"Today: {n} requests, ${usd:.3f}.")


if __name__ == "__main__":
    try:
        main()
    except Problem as e:
        sys.exit(str(e))
