"""A rough walk for four legs with two motors each (hip turn, hip lift; knees fixed), in the order of Sesame's: one diagonal pair
swings forward in the air while the other pushes back on the floor, then they change over. Ours, found by a search, not recorded.
It gets the recorded walks' own step rate (1.25 a second), hip swing (12 degrees either way) and joint speed, to compare fairly."""
import json
from pathlib import Path

import numpy as np

from model import HERE, IX

BEST = HERE / "gait8.json"
STAND = dict(cm=-6, cr=14, lm=40, lr=40, km=-141, kr=-141)
LOST = {"side_left", "side_right", "claws_up", "claws_down", "up_forward", "wave", "salute"}


def pose(P, dm=(0, 0), dr=(0, 0), um=(0, 0), ur=(0, 0)):
    """Degrees, left side counted; pairs are (left, right)."""
    q = np.zeros(22)
    for i, s in enumerate("LR"):
        g = 1 if s == "L" else -1
        for l, c, lift, k, d, u in (("M", P["cm"], P["lm"], P["km"], dm, um), ("R", P["cr"], P["lr"], P["kr"], dr, ur)):
            q[IX[f"{s}{l}_J0"]], q[IX[f"{s}{l}_J1"]], q[IX[f"{s}{l}_J2"]] = (g * np.radians(x) for x in (c + d[i], np.clip(lift + u[i], -15, 77), k))
    return q


def step(P, phase, left=1.0, right=1.0):
    """left, right: how far that side's legs reach, -1 to 1. Feet on the floor go back when positive."""
    def leg(ph, amp):
        ph %= 1
        if ph < P["duty"]:                                             # on the floor, pushing back (+ is back)
            return amp * (2 * ph / P["duty"] - 1), 0
        u = (ph - P["duty"]) / (1 - P["duty"])
        return amp * np.cos(np.pi * u), P["h"] * np.sin(np.pi * u)
    a, b = phase, phase + 0.5
    lm, rr, rm, lr = leg(a, P["am"] * left), leg(a, P["ar"] * right), leg(b, P["am"] * right), leg(b, P["ar"] * left)
    return pose(P, (lm[0], rm[0]), (lr[0], rr[0]), (lm[1], rm[1]), (lr[1], rr[1]))


def limits(q):
    """The model's joint limits, and on each side the rear hip never further forward than the middle one."""
    q = q.copy()
    for s, g in (("L", 1), ("R", -1)):
        m, r = q[..., IX[s + "M_J0"]] * g, q[..., IX[s + "R_J0"]] * g
        m, r = np.clip(m, np.radians(-35), np.radians(24)), np.clip(r, np.radians(-7), np.radians(76))
        short = np.maximum(0, m - r) / 2
        q[..., IX[s + "M_J0"]], q[..., IX[s + "R_J0"]] = (m - short) * g, (r + short) * g
    return q


def slow(q, rate=3.4):
    """No leg joint faster than the recorded walks ask for at the default pace (rad/s)."""
    q = q.copy()
    for i in range(1, len(q)):
        q[i] = q[i - 1] + np.clip(q[i] - q[i - 1], -rate * 0.02, rate * 0.02)
    return q


def ease(a, b, n):
    u = np.linspace(0, 1, n)[:, None]
    return a + (b - a) * u * u * (3 - 2 * u)


def body(P, move, seconds):
    t = np.arange(round(seconds * 50)) / 50
    side = dict(forward=(1, 1), backward=(-1, -1), left=(-1, 1), right=(1, -1))
    if move in side:
        return np.array([step(P, x * P["f"], *side[move]) for x in t])
    if move in ("dance", "swing"):                                       # sways by its hips and bobs
        w, e = 2 * np.pi * (0.9 if move == "dance" else 0.6) * t, np.minimum(1, t / 0.5)
        out = []
        for a, k in zip(w, e):
            s, b, y = k * 9 * np.sin(a), k * (5 * (1 - np.cos(2 * a)) if move == "dance" else 0), k * (8 * np.sin(a) if move == "dance" else 0)
            out.append(pose(P, (y, -y), (y, -y), (s + b, -s + b), (s + b, -s + b)))
        return np.array(out)
    return np.repeat(pose(P)[None], len(t), 0)


def params():
    return STAND | json.loads(BEST.read_text()) if BEST.exists() else STAND | dict(f=1.2, am=16, ar=16, h=16, duty=0.55)


def sit_pose(P):
    return pose(P | dict(lm=77, lr=77))


def sequence(v, move, P=None):
    from arms import aim
    P = P or params()
    if move in LOST:
        return None, None
    stand, sit = pose(P)[None], sit_pose(P)[None]
    if move in ("rise", "sit"):
        a, b = (sit, stand) if move == "rise" else (stand, sit)
        parts, k = [np.repeat(a, 50, 0), ease(a, b, 100), np.repeat(b, 75, 0)], 1
    else:
        m = body(P, move, 8)
        parts, k = [np.repeat(stand, 60, 0), ease(stand, m[:1], 20), m, ease(m[-1:], stand, 20), np.repeat(stand, 75, 0)], 2
    start = sum(len(p) for p in parts[:k])
    return limits(slow(aim(np.vstack(parts), v["free"], v["fixed"]))), np.arange(start, start + len(parts[k]))
