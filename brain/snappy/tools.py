"""What the AI may ask the robot to do: named movements with a few fixed lengths, never joint angles. The model's answer is
never trusted: check() accepts exactly these shapes and nothing else."""
import unicodedata

MOODS = ["default", "happy", "sad", "angry", "surprised", "sleepy", "focus", "left", "right", "thinking", "love"]
SECONDS = [1, 2, 3, 4]


def _tool(name, text, /, **fields):
    return {"name": name, "description": text,
            "parameters": {"type": "object", "properties": fields, "required": list(fields), "additionalProperties": False}}


def _pick(values, text):
    return {"type": "string" if isinstance(values[0], str) else "integer", "enum": values, "description": text}


SAY_AND_WAIT = [
    _tool("mood", "What the eyes show.", name=_pick(MOODS, "Which look")),
    _tool("say", "Say something out loud. One short sentence, in the language the person used.",
          text={"type": "string", "description": "At most 200 characters, no emoji"}),
    _tool("wait", "Do nothing for a while. The right choice when nothing is going on.", seconds=_pick([5, 15, 30, 60], "How long")),
    _tool("remember", "Keep one short fact for later. Never names or details about people.",
          note={"type": "string", "description": "At most 120 characters"}),
    _tool("stop", "Stop moving now."),
]
TURN = _tool("turn", "Turn on the spot to look somewhere else.",
             direction=_pick(["left", "right"], "Which way"), seconds=_pick(SECONDS, "How long"))
POSTURE = _tool("posture", "Stand up, or sit down to rest.", position=_pick(["stand", "sit"], "Which"))

# What each robot can do, and what its AI is told about its body. config.toml: [robot] kind
KITS = {
    "simple8": {                                       # simple/firmware
        "tools": [
            _tool("walk", "Walk on the floor, about 5 cm a second. To go sideways, turn first.",
                  direction=_pick(["forward", "backward"], "Which way"), seconds=_pick(SECONDS, "How long")),
            TURN,
            _tool("look", "Turn or tilt your body a little while your feet stay where they are; the next picture is from there. around: left and right, and back.",
                  direction=_pick(["left", "right", "up", "down", "around"], "Which way")),
            _tool("gesture", "Show something with the body.", name=_pick(["wave", "dance"], "wave: with the front left leg")),
            POSTURE, *SAY_AND_WAIT],
        "body": """- Your body: four short legs, and two claws that are only for show and can't move or hold anything. You can't climb, jump or step over things higher than about half a centimetre: walk around cables, carpet edges and toys.
- Your eyes are two lights. The camera sits at your front, about 5 cm above the floor, and looks straight ahead. Its lens is very wide: straight lines look bent near the edges, and things are nearer than they seem. The floor in the last 10 cm in front of you may be missing from the picture, so remember what you saw there before."""},
    "simple12": {                                      # simple12/firmware
        "tools": [
            _tool("walk", "Walk on the floor: 1 second is about 2 cm, 2 seconds 6 cm, and it is never more at once. To go sideways, turn first.",
                  direction=_pick(["forward", "backward"], "Which way"), seconds=_pick(SECONDS, "How long")),
            _tool("turn", "Turn on the spot to look somewhere else: 1 second is about 5 degrees, 2 seconds 16, 3 seconds 24, 4 seconds 33. You see about 37 degrees to each side.",
                  direction=_pick(["left", "right"], "Which way"), seconds=_pick(SECONDS, "How long")),
            _tool("look", "Tilt your whole body to look up or down, only about 2 degrees.", direction=_pick(["up", "down"], "Which way")),
            _tool("gesture", "Show something with the body.", name=_pick(["wave", "dance", "pinch"], "wave: with the right claw. pinch: open and shut each claw")),
            _tool("claws", "Raise the claws into the big pose, or lower them.", position=_pick(["up", "down"], "Where")),
            _tool("home", "Walk back to your charging dock and sit down on it. A program on the computer finds the way; it can take ten minutes, with breaks for the servos. Only when a person asks for it, or when you have been out for a long time."),
            POSTURE, *SAY_AND_WAIT],
        "body": """- Your body: four short legs and two arms with claws. You can't climb, jump, carry or step over things higher than about half a centimetre: walk around cables, carpet edges and toys.
- You are about 25 cm long and wide with your legs, and slow: a metre takes you many short walks. Getting up from sitting takes about 10 seconds. After half a minute of walking your servos need a break.
- Your eyes are two lights on a small screen. The camera sits low at your front, about 6 cm above the floor, and looks straight ahead. Its lens is very wide: straight lines look bent near the edges, and things are nearer than they seem.
- The floor in the last 6 cm in front of the camera is never in the picture: about 8 cm in front of your feet, more than one walk forward. An edge, step or cable that you saw near the bottom of a picture is still there when it has left the picture: don't walk on. After a turn, look before you walk.
- Your charging dock is a small red sign with a black and white pattern. When you sit on it you can only walk backward, off it."""},
    "snappy18": {                                      # firmware/tiny-snappy-one and firmware/tiny-snappy
        "tools": [
            _tool("walk", "Walk on the floor. forward goes about 6 cm a second. left and right step sideways without turning.",
                  direction=_pick(["forward", "backward", "left", "right"], "Which way"), seconds=_pick(SECONDS, "How long")),
            TURN,
            _tool("gesture", "Show something with the body.", name=_pick(["wave", "salute", "dance", "swing"], "swing: sway with raised claws")),
            _tool("claws", "Raise the claws into the big pose, or lower them.", position=_pick(["up", "down"], "Where")),
            POSTURE, *SAY_AND_WAIT],
        "body": """- The camera sits between your eyes. It has a wide lens and looks slightly up. The floor in the last 18 cm in front of you is never in the picture, so remember what you saw there before."""},
}


def use(kind):
    """Choose the robot. The names below then hold for it."""
    global TOOLS, BY_NAME, MOVES, BODY
    TOOLS, BODY = KITS[kind]["tools"], KITS[kind]["body"]
    BY_NAME = {t["name"]: t["parameters"]["properties"] for t in TOOLS}
    MOVES = {"walk", "turn", "look", "gesture", "claws", "posture", "home"} & set(BY_NAME)


use("simple8")


def clean(text, limit):
    """Plain printable text on one line: what a model writes goes to a terminal and a voice."""
    text = "".join(c if unicodedata.category(c)[0] != "C" else " " for c in str(text))
    return " ".join(text.split())[:limit]


def check(name, args):
    """The checked arguments, or None if this isn't exactly one of the tools."""
    if not isinstance(name, str) or not isinstance(args, dict) or name not in BY_NAME or set(args) != set(BY_NAME[name]):
        return None
    out = {}
    for k, spec in BY_NAME[name].items():
        v = args[k]
        if "enum" in spec:
            if isinstance(v, bool) or type(v) is not type(spec["enum"][0]) or v not in spec["enum"]:
                return None
        else:
            if not isinstance(v, str):
                return None
            v = clean(v, 200 if name == "say" else 120)
            if not v:
                return None
        out[k] = v
    return out


def pick(calls):
    """From a model's calls keep the valid ones: at most one body movement, one sentence, and four in all."""
    good, bad, moved, spoke = [], 0, False, False
    for name, args in list(calls)[:8]:
        a = check(name, args)
        if a is None or (name in MOVES and moved) or (name == "say" and spoke) or len(good) == 4:
            bad += 1
            continue
        moved |= name in MOVES
        spoke |= name == "say"
        good.append((name, a))
    if any(n == "stop" for n, _ in good):
        good = [(n, a) for n, a in good if n not in MOVES]
    return good, bad


def to_firmware(name, a):
    """(command, milliseconds) for the body."""
    if name == "walk":
        return {"forward": "forward", "backward": "backward", "left": "side_left", "right": "side_right"}[a["direction"]], a["seconds"] * 1000
    if name == "turn":
        return a["direction"], a["seconds"] * 1000
    if name == "gesture":
        return a["name"], 4000 if a["name"] in ("dance", "swing") else 0
    if name == "claws":
        return "claws_" + a["position"], 0
    if name == "look":
        return "look_" + a["direction"], 0
    return a["position"], 0
