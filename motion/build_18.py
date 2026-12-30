"""Movements for the robot with 18 servos (arms: turn, lift, claw; the elbow and the wrist are solid parts), and its tables:
firmware/tiny-snappy-one/clips.h and servo-map.h, plus motion/data/clips18.json.

    .venv/bin/python motion/build_18.py

Starts from the 22-servo movements in motion/data/clips.json. The arms are re-aimed so that the claws stay as near as they can to
where Snappy has them; the steps are longer and higher than recorded, which is faster, steadier and uses less current a metre; the
right turn is the left one mirrored; claws up and down, the wave, the salute's claw and the arms in the dance and the swing are ours."""
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from arm18 import aim  # noqa: E402
from config import JOINTS, SERVO_SPEED  # noqa: E402

ELBOW, WRIST = -25, -40                      # degrees, left arm: how the forearm and the palm are fixed. The right arm is the mirror
KEEP = [i for i, j in enumerate(JOINTS) if j[1:5] not in ("F_J2", "F_J3")]
FIXED, FREE = {2: math.radians(ELBOW), 3: math.radians(WRIST)}, (0, 1, 4)
# (turn of the hips, turn of the arms, height of the step), each against the recording
STEP = {"forward": (1.3, 1.3, 1.4), "backward": (1.5, 1.5, 1.5), "left": (1.4, 1.15, 1.4), "side_left": (1.1, 1.1, 1.2), "up_forward": (1, 1, 1)}
UP_ARM = (-60, -168)                         # degrees, left arm: turn and lift with the claws up. Turned out past -50 it would meet the middle knee
TURN_ARMS = -5                               # degrees, left arm
CLOSEST = -0.0535                            # rad: rear hip against middle hip, as in player.h
DOWN_S, UP_S = 1.5, 1.5                      # the quick rest

NAME = [j[:5] for j in JOINTS]
IX = {n: i for i, n in enumerate(NAME)}
OTHER = [IX[("R" if n[0] == "L" else "L") + n[1:]] for n in NAME]
SIGN = np.array([1 if n[1:] == "F_J1" else -1 for n in NAME])
OLD, NEW = HERE.parent / "firmware/tiny-snappy", HERE.parent / "firmware/tiny-snappy-one"
MAP = {m[0]: [int(x) / 1000 for x in m[2:5]] + [m[1]] for m in
       re.findall(r'\{"(\w+)",\s*\d,\s*\d+, ([+-]\d),\s*(-?\d+),\s*(-?\d+),\s*(-?\d+)\}', (OLD / "servo-map.h").read_text())}
LO, HI = np.array([MAP[n][1] for n in NAME]), np.array([MAP[n][2] for n in NAME])


def smooth(u):
    u = np.clip(u, 0, 1)
    return u * u * (3 - 2 * u)


def mirror(q):
    return q[..., OTHER] * SIGN


def even(q):
    """The same step left and right, half a cycle apart."""
    return (q + mirror(np.roll(q, len(q) // 2, 0))) / 2


def step(q, hip, arm, lift):
    g = np.array([arm if n[1:] == "F_J0" else hip if n.endswith("J0") else lift if n.endswith("J1") else 1 for n in NAME])
    return q.mean(0) + g * (q - q.mean(0))


def safe(q, least=0.0):
    """Inside every servo's reach, the hips apart: what the firmware would do to it anyway, done smoothly here."""
    q = np.clip(q, LO, HI)
    for s, sg in (("L", 1), ("R", -1)):
        a, b = IX[s + "R_J0"], IX[s + "M_J0"]
        d = np.maximum(least - (q[:, a] - q[:, b]) * sg, 0) / 2 * sg
        q[:, a] += d
        q[:, b] -= d
    return q


def arm(q, side, turn=None, lift=None, claw=None):
    """Sets one arm's joints, degrees as on the left arm; claw: 0 = shut, 1 = wide open."""
    s = 1 if side == "L" else -1
    for k, v, sg in (("J0", turn, s), ("J1", lift, 1), ("J4", None if claw is None else -np.asarray(claw) * 72, s)):
        if v is not None:
            q[:, IX[f"{side}F_{k}"]] = np.radians(v) * sg


def build():
    D = json.loads((HERE / "data/clips.json").read_text())
    C = {c["name"]: dict(c, q=np.array(c["frames"])) for c in D["clips"]}
    fit = lambda q: aim(np.atleast_2d(q), FREE, FIXED)
    pose = {k: fit(np.array(v))[0] for k, v in D["poses"].items()}
    arm(up := pose["CLAWS_UP"][None].copy(), "L", *UP_ARM, 0)
    arm(up, "R", *UP_ARM, 0)
    pose["CLAWS_UP"] = up[0]
    stand = pose["STANDING"]
    Q = {}
    for m in ("rise", "sit", "get_up"):         # (the jump is left out: with 18 servos it touches its knees and falls over)
        Q[m] = fit(C[m]["q"])
    for m in ("forward", "backward", "left", "side_left"):
        q = fit(C[m]["q"])
        Q[m] = step(even(q) if m in ("forward", "backward") else q, *STEP[m])
    arm_back = math.radians(TURN_ARMS)       # the arms a little forward of the middle hips, which now swing further
    Q["left"][:, IX["LF_J0"]] += arm_back
    Q["left"][:, IX["RF_J0"]] -= arm_back
    Q["right"], Q["side_right"] = mirror(Q["left"]), mirror(Q["side_left"])

    def raise_arms(q):                       # the legs as they were; each arm straight from standing to claws up, in the old one's time
        q = q.copy()
        for s in "LR":
            j = IX[s + "F_J1"]
            u = (q[:, j] - q[0, j]) / (q[-1, j] - q[0, j])
            for k in range(5):
                i = IX[f"{s}F_J{k}"]
                q[:, i] = stand[i] + u * (pose["CLAWS_UP"][i] - stand[i])
        return q
    Q["claws_up"] = raise_arms(C["claws_up"]["q"])
    Q["claws_down"] = Q["claws_up"][::-1].copy()

    def held(m):                             # legs of the recording, arms at claws up
        q = C[m]["q"].copy()
        arms_ = [i for i, n in enumerate(NAME) if n[1] == "F"]
        q[:, arms_] = pose["CLAWS_UP"][arms_]
        return q, 2 * np.pi * np.arange(len(q)) / len(q)
    T, L = UP_ARM
    q, _ = held("up_forward")
    Q["up_forward"] = q
    # the dance: the claws pump up and down in turn, and snap open at the top
    q, a = held("dance")
    for s, ph in (("L", 0), ("R", np.pi)):
        x = 0.5 + 0.5 * np.cos(a + ph)
        arm(q, s, T - 8 * np.cos(a + ph), L + 6 + 34 * (1 - x) - 6 * x, x * .75)
    Q["dance"] = q
    # the swing: both arms sweep to the same side, the outer claw opens
    q, a = held("swing")
    w = np.sin(a)
    arm(q, "L", T - 8 + 16 * w, L + 4 + 10 * (1 + w), .3 * (1 - w))
    arm(q, "R", T - 8 - 16 * w, L + 4 + 10 * (1 - w), .3 * (1 + w))
    Q["swing"] = q
    # the wave: the right claw goes out and up, in and down, three times beside the face, open; then it snaps twice
    t = np.arange(0, 3.9, .02)
    q = np.repeat(pose["CLAWS_UP"][None], len(t), 0)
    e = smooth(t / .4) * smooth((3.0 - t) / .4)
    a = 2 * np.pi * 1.15 * t
    snap = smooth((t - .2) / .3) * smooth((2.4 - t) / .3) * .45 + np.where((t > 2.4) & (t < 3.8), .5 - .5 * np.cos(2 * np.pi * (t - 2.4) / .7), 0) * .9
    arm(q, "R", T - e * (4 - 11 * np.sin(a)), L + e * 21 * (1 - np.sin(a)), np.clip(snap, 0, 1))
    Q["wave"] = q
    # the salute: the right claw goes up beside the face as the old one did, and opens once there
    q = fit(C["salute"]["q"])
    j = IX["RF_J1"]
    old = C["salute"]["q"][:, j]
    u = np.clip((old - old[0]) / (old.min() - old[0]), 0, 1)
    top = smooth((u - .4) / .6)
    arm(q, "R", np.degrees(-stand[IX["RF_J0"]]) * (1 - u) + -28 * u, np.degrees(stand[j]) * (1 - u) + -160 * u, .5 * top)
    Q["salute"] = q

    rest = fit(np.array(json.loads((HERE / "data/rest.json").read_text())["frames"]))

    def timed(seconds, back):
        x = smooth(np.linspace(0, 1, round(seconds * 25) + 1)) * (len(rest) - 1)
        i = np.minimum(x.astype(int), len(rest) - 2)
        r = rest[i] + (rest[i + 1] - rest[i]) * (x - i)[:, None]
        return r[::-1] if back else r
    clips = [dict({k: C[m][k] for k in ("name", "loop", "hz", "posture")}, q=safe(Q[m], CLOSEST if m == "get_up" else 0)) for m in C if m in Q]
    clips += [dict(name="rest_down", loop=False, hz=25, posture=["STANDING", "SITTING"], q=safe(timed(DOWN_S, False))),
              dict(name="rest_up", loop=False, hz=25, posture=["SITTING", "STANDING"], q=safe(timed(UP_S, True)))]
    for c in clips:                          # a loop starts where it is nearest to the pose it is entered from
        if c["loop"]:
            c["q"] = np.roll(c["q"], -int(np.abs(c["q"] - pose[c["posture"][0]]).max(1).argmin()), axis=0)
        ends = np.vstack([c["q"], c["q"][:1]]) if c["loop"] else c["q"]
        c["speed"] = float(np.abs(np.diff(ends, axis=0)).max() * c["hz"])
    return clips, {k: safe(v[None], CLOSEST)[0] for k, v in pose.items()}


def main():
    clips, pose = build()
    old = (OLD / "clips.h").read_text()
    face = dict(re.findall(r'^\s*\{"(\w+)", .*"(\w+)"\},', old, re.M)) | dict(rest_down="sleepy", rest_up="default")
    full = set(re.findall(r'^\s*\{"(\w+)", \w+, \d+, \d+, \w+, true,', old, re.M)) | {"rest_down", "rest_up"}
    rows = lambda q: ",\n".join("  {" + ",".join(map(str, r)) + "}" for r in np.rint(np.asarray(q)[:, KEEP] * 1000).astype(int))
    out = [f"""#pragma once
// Generated by motion/build_18.py: do not edit. For 18 servos: no elbow and no wrist servo (fixed at {ELBOW} and {WRIST} degrees).
// From the movements of Snappy v1 (github.com/visnia-ai/snappy-and-harambot, MIT, LICENSE-MIT-snappy.txt), with longer and higher
// steps; the wave and the arms in the claws-up movements are ours. Milliradians, in the order of servo-map.h.
#include "player.h"

#define MAX_JOINT_RATE {SERVO_SPEED:.2f}f   // rad/s
"""]
    b = lambda x: str(bool(x)).lower()
    for c in clips:
        out.append(f"static const int16_t Q_{c['name']}[][NJ] = {{\n{rows(c['q'])}}};\n")
    out.append("static const Clip CLIPS[] = {\n" + "\n".join(
        f"  {{\"{c['name']}\", Q_{c['name']}, {len(c['q'])}, {c['hz']}, {b(c['loop'])}, {b(c['name'] in full)}, {c['posture'][0]}, {c['posture'][1]}, \"{face[c['name']]}\"}},"
        for c in clips) + f"\n}};\nstatic const int CLIP_COUNT = {len(clips)};\n")
    n = {c["name"]: i for i, c in enumerate(clips)}
    out.append("static const int " + ", ".join(f"CLIP_{k.upper()} = {n[k]}" for k in ("rise", "sit", "claws_up", "claws_down", "rest_down", "rest_up")) + ";\n")
    out.append("// Posture order: sitting, standing, claws up\nstatic const int16_t POSES[][NJ] = {\n" + rows([pose[k] for k in ("SITTING", "STANDING", "CLAWS_UP")]) + "};\n")
    (NEW / "clips.h").write_text("\n".join(out))

    mrad = lambda x: round(x * 1000)
    t = ["""#pragma once
// Generated by motion/build_18.py: the one table of which servo is where. board 0 = the servo board at 0x40 (left side), 1 = the
// one at 0x41 (right side), then its channel. The right board sits turned round, so it counts down from 15.
// centre: the joint angle (Snappy's, from its CAD zero) at the servo's middle, where its horn goes on. Milliradians.
#include "player.h"

static const ServoDef SERVO_MAP[NJ] = {
  //  joint       board ch dir centre    lo     hi"""]
    for k, i in enumerate(KEEP):
        c, lo, hi, d = MAP[NAME[i]]
        t.append(f"  {{\"{NAME[i]}\", {k // 9}, {k if k < 9 else 24 - k:2d}, {d}, {mrad(c):6d}, {mrad(lo):6d}, {mrad(hi):6d}}},   // {k + 1:2d}. centre {math.degrees(c):+.0f} deg")
    (NEW / "servo-map.h").write_text("\n".join(t) + "\n};\n")
    (HERE / "data/clips18.json").write_text(json.dumps(dict(joints=[JOINTS[i] for i in KEEP], fixed_deg=dict(elbow=ELBOW, wrist=WRIST), unit="rad", clips=[
        dict(name=c["name"], loop=c["loop"], hz=c["hz"], posture=c["posture"], frames=np.round(c["q"][:, KEEP], 3).tolist()) for c in clips],
        poses={k: np.round(v[KEEP], 3).tolist() for k, v in pose.items()})))
    for c in clips:
        print(f"{c['name']:11} {len(c['q']):4} frames, fastest joint {c['speed']:.1f} rad/s")


if __name__ == "__main__":
    main()
