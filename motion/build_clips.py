"""motion/raw/*.npz (Snappy's recorded movements) -> firmware/tiny-snappy/clips.h and servo-map.h, plus motion/data/
(clips.json, report.json). Scales time to the robot's size, closes the loops, slows what a 9 g servo can't follow, and
picks the joint angle each servo's middle sits at.

    .venv/bin/python motion/build_clips.py
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from config import HORN_AT, JOINTS, KEY_HZ, RESHAPE, SCALE, SERVO_SPEED, SERVO_TRAVEL, SPREAD, TIME_SCALE, TINY_LIMITS, UP_STANCE  # noqa: E402
from servo_wiring import WIRING  # noqa: E402

RAW, DATA, FW = HERE / "raw", HERE / "data", HERE.parent / "firmware" / "tiny-snappy"
J = {j: i for i, j in enumerate(JOINTS)}
SIT, STAND, UP, ANY = "SITTING", "STANDING", "CLAWS_UP", "ANY"

#        name          raw file      loop   from   to     eyes        core: its range must fit the servos
CLIPS = [("rise",       "rise",       False, SIT,   STAND, "default",  True),
         ("sit",        "sit",        False, STAND, SIT,   "sleepy",   True),
         ("claws_up",   "claws_up",   False, STAND, UP,    "surprised", True),
         ("claws_down", "claws_down", False, UP,    STAND, "default",  True),
         ("forward",    "forward",    True,  STAND, STAND, "default",  True),
         ("backward",   "backward",   True,  STAND, STAND, "default",  True),
         ("left",       "left",       True,  STAND, STAND, "left",     True),
         ("right",      "right",      True,  STAND, STAND, "right",    True),
         ("side_left",  "side_left",  True,  STAND, STAND, "left",     True),
         ("side_right", "side_right", True,  STAND, STAND, "right",    True),
         ("up_forward", "up_forward", True,  UP,    UP,    "happy",    True),
         ("dance",      "dance",      True,  UP,    UP,    "happy",    True),
         ("swing",      "swing",      True,  UP,    UP,    "happy",    True),
         ("wave",       "wave",       False, UP,    UP,    "happy",    True),
         ("salute",     "salute",     False, STAND, STAND, "focus",    True),
         ("jump",       "jump",       False, STAND, STAND, "surprised", True),
         ("get_up",     "getup",      False, ANY,   STAND, "angry",    False)]   # from its back; works some of the time
# Left out: turning with the claws up, which falls over without Snappy's balance; and Snappy's backflip and barrel roll. They need 70-90 degrees more travel than a hobby servo has, about twice
# its speed, and in motion/check_sim.py's model end upside down even without those two limits (motion/README.md).
KEEP_SPEED = {"jump", "get_up"}   # slowed down they do nothing: the player's rate limit clips the few frames that are too fast


def resample(q, seconds, n, loop):
    """n frames over `seconds` of rows spread evenly in time (a loop's last frame stops one frame short of its first)."""
    src = np.linspace(0, 1, len(q))
    at = np.arange(n) / n if loop else np.linspace(0, 1, n)
    return np.stack([np.interp(at, src, q[:, j]) for j in range(q.shape[1])], 1)


def one_cycle(d, skip_s=6.0):
    """The gait averaged over its settled cycles: a clean loop. (cycle, seconds, its rate, spread). The rate is the
    policy's own clock, unless the movement repeats at another pace (turning with the claws up does), then that."""
    dt, clock = float(d["dt"]), float(d["clock_hz"])
    q = d["q"][int(skip_s / dt):]
    t = np.arange(len(q)) * dt
    K = 5                                            # harmonics: enough for a step, none of the cycle-to-cycle noise

    def basis(p):
        return np.concatenate([np.ones((len(p), 1))] + [f(2 * np.pi * k * p)[:, None] for k in range(1, K + 1)
                                                        for f in (np.sin, np.cos)], 1)

    def fit(hz):
        B = basis(t * hz)
        w = np.linalg.lstsq(B, q, rcond=None)[0]
        return float(np.sqrt(np.mean((q - B @ w) ** 2))), w

    hz = clock
    spread, w = fit(hz)
    if spread > 0.02:
        spec = np.abs(np.fft.rfft(q - q.mean(0), axis=0)).sum(1)
        main_hz = np.fft.rfftfreq(len(q), dt)[spec.argmax()]
        hz = min((main_hz + x for x in np.linspace(-0.1, 0.1, 81)), key=lambda h: fit(h)[0])
        spread, w = fit(hz)
    return basis(np.arange(201) / 200) @ w, 1 / hz, float(hz), spread


def hip_spread(name):
    """SPREAD[name] as an offset of the 22 joints."""
    o = np.zeros(22)
    add = SPREAD.get(name, (0, 0, 0))
    if len(add) > 3:
        o[[J["LF_J1_joint"], J["RF_J1_joint"]]] = math.radians(add[3])
    for limb, deg in zip("MRF", add):
        o[J[f"L{limb}_J0_joint"]], o[J[f"R{limb}_J0_joint"]] = math.radians(deg), -math.radians(deg)
    return o


def up_stance():
    """UP_STANCE as an offset of the 22 joints."""
    o = np.zeros(22)
    for k, deg in UP_STANCE.items():
        o[J[f"L{k}_joint"]], o[J[f"R{k}_joint"]] = math.radians(deg), -math.radians(deg)
    return o


def make_claws_up(home, up):
    """Ours in the timing, Snappy's in the poses and the order (its middle hips and left claw first, then the right).
    Its own policy swings both claws up in a second and catches itself with its legs; without feedback a robot this
    heavy for its servos falls over, so here one leg or one arm moves at a time and the rest stand still."""
    ix = lambda limb: [i for i, j in enumerate(JOINTS) if j.startswith(limb)]
    q, frames = home.copy(), []

    def move(to, seconds, lift=None):
        nonlocal q
        u = np.linspace(0, 1, round(seconds / 0.02) + 1)[1:]
        s = u * u * (3 - 2 * u)
        rows = q + s[:, None] * (to - q)
        if lift:
            joint, by = lift
            rows[:, joint] += by * np.sin(np.pi * u) ** 2
        frames.extend(rows)
        q = to.copy()

    for limb in ("LM", "RM", "LR", "RR"):
        to = q.copy()
        to[ix(limb)] = up[ix(limb)]
        move(to, 0.7, (J[f"{limb}_J1_joint"], math.radians(16) * (1 if limb[0] == "L" else -1)))
    for limb in ("LF", "RF"):
        to = q.copy()
        to[ix(limb)] = up[ix(limb)]
        move(to, 1.6)
    return np.array([home, *frames])


def make_wave(up):
    """Ours, not Snappy's (it has no wave): from its claws-up pose the right claw turns at the shoulder and wrist and
    opens and shuts, at the pace of its dance."""
    t = np.arange(0, 3.2, 0.02)
    q = np.repeat(up[None], len(t), 0)
    env = np.clip(np.minimum(t, t[-1] - t) / 0.4, 0, 1)
    env = env * env * (3 - 2 * env)
    q[:, J["RF_J2_joint"]] -= env * (0.26 + 0.28 * np.sin(2 * np.pi * 1.25 * t))   # outwards first, away from the shell
    q[:, J["RF_J3_joint"]] -= env * 0.35 * np.sin(2 * np.pi * 1.25 * t - 0.6)
    q[:, J["RF_J4_joint"]] += env * 0.35 * (1 - np.cos(2 * np.pi * 1.25 * t))
    return q


def main():
    robot = json.loads((RAW / "robot.json").read_text())
    home, limits = np.array(robot["home"]), np.array(robot["limits"])
    for i, j in enumerate(JOINTS):
        lo, hi = np.radians(TINY_LIMITS.get(j[1:5], (-999, 999)))
        if j[0] == "R" and j[1:5] != "F_J1":
            lo, hi = -hi, -lo
        limits[i] = max(limits[i, 0], lo), min(limits[i, 1], hi)
    raw = {p.stem: dict(np.load(p)) for p in RAW.glob("*.npz")}
    up = raw["claws_up"]["q"][-25:].mean(0)
    sit = raw["rise"]["q"][0]
    raw["wave"] = {"q": make_wave(up), "dt": 0.02, "clock_hz": 0.0}
    up = np.clip(up, limits[:, 0], limits[:, 1])
    POSE = {SIT: sit, STAND: home, UP: up + hip_spread("CLAWS_UP") + up_stance()}

    made = make_claws_up(home, np.clip(POSE[UP], limits[:, 0], limits[:, 1]))
    raw["claws_up"], raw["claws_down"] = {"q": made, "dt": 0.02}, {"q": made[::-1], "dt": 0.02}

    clips, report = [], {}
    for name, src, loop, a, b, face, core in CLIPS:
        if src not in raw:
            print(f"{name}: no recording, left out")
            continue
        d = raw[src]
        note = {}
        if loop:
            q, seconds, rate, spread = one_cycle(d)
            note |= dict(snappy_steps_hz=round(rate, 2), cycle_spread_rad=round(spread, 4))
        else:
            q, seconds = d["q"].copy(), (len(d["q"]) - 1) * float(d["dt"])
        if name not in ("claws_up", "claws_down"):   # (they already end in the spread pose)
            q = q + hip_spread(name if name in SPREAD else a) + (up_stance() if a == UP else 0)
        if name in RESHAPE:
            turn, lift, pace = RESHAPE[name]
            # the same step left and right, half a cycle apart: as recorded it drifts round to one side
            half = np.roll(q[:-1], (len(q) - 1) // 2, axis=0)
            other = [J[("R" if j[0] == "L" else "L") + j[1:]] for j in JOINTS]
            mirrored = half[:, other] * np.array([1 if j[1:5] == "F_J1" else -1 for j in JOINTS])
            q = (q[:-1] + mirrored) / 2
            q = np.vstack([q, q[:1]])
            gain = np.array([1 if j[1] == "F" else (turn if "_J0" in j else lift) for j in JOINTS])
            q = q.mean(0) + gain * (q - q.mean(0))
            seconds /= pace
            note["reshaped"] = RESHAPE[name]
        q = np.clip(q, limits[:, 0], limits[:, 1])
        seconds = float(seconds) * TIME_SCALE
        peak = np.abs(np.diff(q, axis=0)).max(0) * (len(q) - 1) / seconds
        slow = max(1.0, peak.max() / SERVO_SPEED)
        note["peak_rad_s"] = round(float(peak.max()), 1)
        note["fastest_joint"] = JOINTS[int(peak.argmax())]
        if name in KEEP_SPEED:
            note["too_fast_for_servo"] = bool(slow > 1)
        else:
            seconds *= float(slow)
            note["slowed_by"] = round(float(slow), 2)
        hz = KEY_HZ // 2 if name in ("rise", "sit", "salute") else KEY_HZ   # the slow ones need fewer
        n = max(2, round(seconds * hz) + (0 if loop else 1))
        frames = resample(q, seconds, n, loop)
        if loop:                                     # it starts where it is nearest to the pose it is entered from
            frames = np.roll(frames, -int(np.abs(frames - POSE[a]).max(1).argmin()), axis=0)
        clips.append(dict(name=name, loop=loop, frm=a, to=b, face=face, core=core, hz=hz, q=frames))
        report[name] = dict(seconds=round(seconds, 2), frames=n, **note)

    # where each servo's middle goes: the middle of what the core movements use, to the nearest 5 degrees
    core = np.concatenate([c["q"] for c in clips if c["core"]])
    lo, hi = core.min(0), core.max(0)
    step = math.radians(5)
    # (the same on both sides, mirrored, so the build has one angle to learn per joint)
    mirror = np.array([1 if j.startswith(("LF_J1", "RF_J1")) else -1 for j in JOINTS])
    other = np.array([J[("R" if j[0] == "L" else "L") + j[1:]] for j in JOINTS])
    m_lo = np.where(mirror > 0, lo[other], -hi[other])
    m_hi = np.where(mirror > 0, hi[other], -lo[other])
    centre = np.round((np.minimum(lo, m_lo) + np.maximum(hi, m_hi)) / 2 / step) * step
    centre = np.where(np.arange(22) < 11, centre, centre[other] * mirror)
    for i, j in enumerate(JOINTS):                   # angles the build guide already shows stay as they are
        if j[1:5] in HORN_AT:
            centre[i] = math.radians(HORN_AT[j[1:5]]) * (1 if j[0] == "L" else mirror[i])
    half = SERVO_TRAVEL / 2
    s_lo, s_hi = np.maximum(limits[:, 0], centre - half), np.minimum(limits[:, 1], centre + half)
    joints = {j: dict(centre_deg=round(math.degrees(centre[i])), uses_deg=[round(math.degrees(lo[i])), round(math.degrees(hi[i]))],
                      servo_reaches_deg=[round(math.degrees(s_lo[i])), round(math.degrees(s_hi[i]))],
                      snappy_reaches_deg=[round(math.degrees(x)) for x in limits[i]]) for j, i in J.items()}
    for c in clips:
        over = np.maximum(np.maximum(s_lo - c["q"], c["q"] - s_hi), 0).max(0)
        report[c["name"]]["clipped_deg"] = {JOINTS[i]: round(math.degrees(over[i])) for i in np.nonzero(over > math.radians(1))[0]}
        c["q"] = np.clip(c["q"], s_lo, s_hi)

    mrad = lambda q: np.round(np.asarray(q) * 1000).astype(int)
    rows = lambda q: ",\n".join("  {" + ",".join(map(str, r)) + "}" for r in mrad(q))
    out = [f"""#pragma once
// Generated by motion/build_clips.py: do not edit. Scale {SCALE:g} of Snappy v1, time x{TIME_SCALE:.3f}.
// Movements of Snappy v1 (github.com/visnia-ai/snappy-and-harambot, MIT, LICENSE-MIT-snappy.txt), recorded from its own
// policies and planners in its own simulator; "wave" is ours. Milliradians, in Snappy's joint order (servo-map.h).
#include "player.h"

#define MAX_JOINT_RATE {SERVO_SPEED:.2f}f   // rad/s
"""]
    for c in clips:
        out.append(f"static const int16_t Q_{c['name']}[][NJ] = {{\n{rows(c['q'])}}};\n")
    out.append("static const Clip CLIPS[] = {\n" + "\n".join(
        f"  {{\"{c['name']}\", Q_{c['name']}, {len(c['q'])}, {c['hz']}, {str(c['loop']).lower()}, {str(c['name'] in KEEP_SPEED).lower()}, {c['frm']}, {c['to']}, \"{c['face']}\"}},"
        for c in clips) + f"\n}};\nstatic const int CLIP_COUNT = {len(clips)};\n")
    idx = {c["name"]: i for i, c in enumerate(clips)}
    out.append(f"static const int CLIP_RISE = {idx['rise']}, CLIP_SIT = {idx['sit']}, CLIP_CLAWS_UP = {idx['claws_up']}, "
               f"CLIP_CLAWS_DOWN = {idx['claws_down']};\n")
    out.append("// Posture order: sitting, standing, claws up\nstatic const int16_t POSES[][NJ] = {\n" +
               rows(np.clip([POSE[SIT], POSE[STAND], POSE[UP]], s_lo, s_hi)) + "};\n")
    (FW / "clips.h").write_text("\n".join(out))

    table = ["""#pragma once
// Generated by motion/build_clips.py from motion/servo_wiring.py: the one table of which servo is where.
// board 0 = PCA9685 channel, board 1 = DIRECT_PINS[channel] in config.h. centre: the joint angle (Snappy's, from its
// CAD zero) at the servo's middle, where its horn goes on. Milliradians.
#include "player.h"

static const ServoDef SERVO_MAP[NJ] = {
  //  joint       board ch dir centre    lo     hi"""]
    for j, i in J.items():
        b, ch, dr = WIRING[j]
        table.append(f"  {{\"{j[:5]}\", {b}, {ch:2d}, {dr:+d}, {mrad(centre[i]):6d}, {mrad(s_lo[i]):6d}, {mrad(s_hi[i]):6d}}},"
                     f"   // {i + 1:2d}. centre {math.degrees(centre[i]):+.0f} deg")
    (FW / "servo-map.h").write_text("\n".join(table) + "\n};\n")

    DATA.mkdir(exist_ok=True)
    (DATA / "clips.json").write_text(json.dumps(dict(scale=SCALE, joints=JOINTS, unit="rad", clips=[
        dict(name=c["name"], loop=c["loop"], hz=c["hz"], posture=[c["frm"], c["to"]], frames=np.round(c["q"], 3).tolist()) for c in clips],
        poses={k: np.round(v, 3).tolist() for k, v in POSE.items()})))
    (DATA / "report.json").write_text(json.dumps(dict(scale=SCALE, servo_speed_rad_s=round(SERVO_SPEED, 2), clips=report,
                                                      joints=joints), indent=1))
    for k, v in report.items():
        print(k, v)
    for k, v in joints.items():
        print(k, v)
    print("clips.h:", sum(c["q"].size for c in clips) * 2 // 1024, "KB")


if __name__ == "__main__":
    main()
