"""(for motion/build_18.py; the same as motor-comparison/arms.py, with the arm's measures written out) Re-aims the arm joints that are left, frame by frame, so the claw stays as near as it can to where Snappy's full arm has it."""
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Ro

from config import JOINTS

IX = {j[:5]: i for i, j in enumerate(JOINTS)}
# Snappy's left arm at 0.70: from joint to joint, metres, and each joint's axis
OFF = [np.array(x) for x in [[0.0434, 0.0287, -0.0084], [0.0, 0.0098, -0.01505], [0.01218, 0.0182, 0.0], [0.0, 0.035, 0.0], [0.0, 0.0245, 0.0]]]
AX = [np.array(x) for x in [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0]]]
LIM = np.radians([(-95, -10), (-200, -20), (-87, 65), (-102, 50), (-90, 0)])
SIGN = {"L": np.ones(5), "R": np.array([-1, 1, -1, -1, -1])}
COL = {s: [IX[f"{s}F_J{k}"] for k in range(5)] for s in "LR"}


def points(q):
    """Elbow, wrist, palm end and finger tip (mm, from the body) for left-arm angles."""
    R, p, out = np.eye(3), np.zeros(3), []
    for k in range(5):
        p = p + R @ OFF[k]
        R = R @ Ro.from_rotvec(q[k] * AX[k]).as_matrix()
        if k in (2, 3):
            out.append(p)
        if k == 3:
            out.append(p + R @ [0, 0.052, 0])
        if k == 4:
            out.append(p + R @ [0, 0.030, 0])
    return np.array(out) * 1000


def aim(q, free, fixed, floor=None):
    """q: (n, 22). free: arm joints 0-4 kept; fixed: {joint: left angle, rad}. Claw joints keep their own angle."""
    q = q.copy()
    move = [k for k in free if k != 4]
    for s in "LR":
        a = q[:, COL[s]] * SIGN[s]
        want, last, memo = a.copy(), None, {}
        for i in range(len(a)):
            key = tuple(np.round(want[i], 3))
            row = want[i].copy()
            for k, v in fixed.items():
                row[k] = v
            if move:
                if key not in memo:
                    T = points(want[i])
                    lowest = T[2:, 2].min()

                    def cost(x):
                        r = row.copy()
                        r[move] = x
                        P = points(r)
                        low = max(0, min(lowest, 0) - P[2:, 2].min()) if lowest < 0 else 0     # never deeper than the original: it would push the body up
                        e = ((P - T) * np.array([.3, .7, 1, 1])[:, None]).ravel()
                        back = 0 if last is None else 6 * (x - last)
                        return np.concatenate([e, [8 * low], np.atleast_1d(back) * np.ones(len(move))])
                    starts = [last if last is not None else row[move]]
                    if last is None:
                        starts += [np.radians([-60, 0, -60][: len(move)]), np.radians([-160, -50, -40][: len(move)])]
                    lo, hi = LIM[move].T
                    best = min((least_squares(cost, np.clip(x0, lo + 1e-3, hi - 1e-3), bounds=(lo, hi)) for x0 in starts), key=lambda r: r.cost)
                    memo[key] = best.x
                last = memo[key]
                row[move] = last
            a[i] = row
        q[:, COL[s]] = a * SIGN[s]
    return q
