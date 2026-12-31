"""Body moves with all four feet on the floor: which joint angles hold a wanted body pose, and how far the feet must slide.
A pose: up mm, nose up deg, lean to the left deg, forward mm, turn left deg, from normal standing."""
import mujoco
import numpy as np
from scipy.optimize import least_squares

import bot

_k = {}


def kin(n):
    if n not in _k:
        b = bot.Bot(n); b.place(bot.STAND); b.d.qpos[b.root:b.root + 7] = [0, 0, 0, 1, 0, 0, 0]; b.d.qpos[b.q] = np.radians(bot.STAND[:b.N] * bot.SIGN[:b.N]); mujoco.mj_kinematics(b.m, b.d); mujoco.mj_comPos(b.m, b.d)
        _k[n] = b, b.d.geom_xpos[b.toe].copy() * 1000
    return _k[n]


def turnm(roll, pitch, yaw):
    r, p, y = np.radians([roll, pitch, yaw]); cx, sx, cy, sy, cz, sz = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]) @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])


def angles(n, pose, start=None):
    """-> 16 angles, per foot the slide on the floor (mm), and per foot the height error (mm)."""
    b, home = kin(n); up, nose, lean, fwd, yaw = pose; R = turnm(-lean, -nose, yaw); mid = np.array([0, 0, 60.0])   # turns about a point in the body
    want = (home - mid - [fwd, 0, up]) @ R + mid; q = (bot.STAND if start is None else start).copy(); slide, miss = [], []
    for l in range(4):
        idx = [l, 4 + l] + ([12 + l] if n == 16 else []); lo, hi = bot.LO[idx].copy(), bot.HI[idx].copy(); lo[-1] = max(lo[-1], 0) if n == 16 else lo[-1]
        ax = (home[l] - [b.m.body(f"{bot.LEGS[l]}_hip").pos[0] * 1000, b.m.body(f"{bot.LEGS[l]}_hip").pos[1] * 1000, 0])

        def toe(v):
            q[idx] = v; b.d.qpos[b.q] = np.radians(q[:b.N] * bot.SIGN[:b.N]); mujoco.mj_kinematics(b.m, b.d); return b.d.geom_xpos[b.toe[l]] * 1000
        f = lambda v: np.r_[((toe(v) - want[l]) @ R.T) * [1, 1, 8], .01 * (np.array(v) - bot.STAND[idx])]
        s = least_squares(f, np.clip(q[idx], lo + .01, hi - .01), bounds=(lo - 1e-6, hi + 1e-6), x_scale=10); e = (toe(s.x) - want[l]) @ R.T
        slide.append(np.hypot(*e[:2])); miss.append(abs(e[2]))
    return q.copy(), np.array(slide), np.array(miss)


if __name__ == "__main__":
    for n in (12, 16):
        print(n, "motors")
        for nm, i, vals in (("up", 0, (10, 15, 20, 25, 30, 40, -10, -20, -30, -35, -40)), ("nose up", 1, (5, 10, 15, 20, 25, -10, -15, -20)), ("lean", 2, (5, 10, 15, 20)), ("forward", 3, (10, 20, 30, -10, -20, -30)), ("turn", 4, (5, 10, 15))):
            for v in vals:
                p = [0.0] * 5; p[i] = v; q, s, m = angles(n, p); print(f"  {nm} {v}: feet slide {s.max():.1f} mm, height off {m.max():.1f} mm")
