"""Reads config.toml, goal.txt and the key. Unknown or impossible settings stop the program with a plain sentence."""
import os
import tomllib
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent


class Problem(Exception):
    """Something the person can fix. Shown as one sentence, without a traceback."""


def load(path=None):
    with open(path or HERE / "config.toml", "rb") as f:
        c = tomllib.load(f)
    ai, pic, lim = c["ai"], c["pictures"], c["limits"]
    from .tools import KITS
    if c["robot"].setdefault("kind", "snappy18") not in KITS:            # a config.toml from before there were two
        raise Problem("config.toml: [robot] kind must be " + " or ".join(f'"{k}"' for k in KITS))
    if ai["provider"] not in ("nvidia", "claude", "fake"):
        raise Problem('config.toml: provider must be "nvidia" or "claude"')
    if pic["send"] not in ("no_faces", "asked", "never", "all"):
        raise Problem('config.toml: [pictures] send must be "no_faces", "asked", "never" or "all"')
    if ai["provider"] == "nvidia" and pic["send"] == "all":
        raise Problem('NVIDIA\'s trial terms forbid pictures of people: use send = "no_faces", "asked" or "never"')
    # code limits that the file can lower but not lift
    ai["max_requests_a_minute"] = max(1, min(30, ai["max_requests_a_minute"]))
    lim["moves_a_minute"] = max(0, min(15, lim["moves_a_minute"]))
    lim["backward_s"] = min(2, lim["backward_s"])
    lim["forward_s"] = min(4, lim["forward_s"])
    lim["rest_s"] = max(20, lim["rest_s"])
    lim["walk_before_rest_s"] = min(180, lim["walk_before_rest_s"])
    if c["robot"]["kind"] == "simple12":
        lim["forward_s"] = min(2, lim["forward_s"])                      # further than that is floor it has not seen (see config.toml)
    pic["width"] = max(224, min(640, pic["width"]))
    return c


def goal():
    return (HERE / "goal.txt").read_text(encoding="utf8").strip()[:4000]


def key(name="NVIDIA_API_KEY", path=None):
    """From the environment, else from brain/.env. Never printed, never logged."""
    v = os.environ.get(name, "").strip()
    p = path or HERE / ".env"
    if not v and p.exists():
        for line in p.read_text(encoding="utf8").splitlines():
            k, _, val = line.partition("=")
            if k.strip().removeprefix("export ").strip() == name:
                v = val.strip().strip("\"'")
    if not v:
        raise Problem(f"No {name}. Copy brain/env.example to brain/.env and put your own key in it (see the README).")
    if not v.isascii() or any(ch.isspace() for ch in v):
        raise Problem(f"The {name} has odd characters in it. Copy it again.")
    return v
