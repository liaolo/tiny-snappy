"""Paper markers on the walls as landmarks: how well one 1600 x 1200 picture then places the robot.   ../../../.venv/bin/python tags.py
A model with noisy corners (0.6 px), a lens 1 % off, markers stuck up 5 mm and 1 degree away from where the map says. How far off a marker can still be read is
scaled from the drawn pictures in look.py (60 mm: always at 1.5 m, 17 of 24 at 2 m)."""
import math

import numpy as np

import look as L
from look import cv2

rng = np.random.default_rng(4); F = L.F * 2.5
def one(size, dist, off, gyro):
    q = size / 2; P = np.array([[-q, q, 0], [q, q, 0], [q, -q, 0], [-q, -q, 0]], float)
    turn = math.radians(off); c, s = math.cos(turn), math.sin(turn)
    R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]); X = (P * [1, -1, 1]) @ R.T + [0, -(150 - 64), dist]            # its middle 150 mm above the floor; right, down, ahead
    side = np.hypot(X[:, 0], X[:, 1]); px = X[:, :2] / side[:, None] * (F * rng.uniform(.99, 1.01) * np.arctan2(side, X[:, 2]))[:, None] + rng.normal(0, .6, (4, 2))
    r = np.linalg.norm(px / F, axis=1); u = (px / F) * (np.tan(r) / r)[:, None]
    ok, Rs, ts, _ = cv2.solvePnPGeneric(P.astype(np.float32), u.astype(np.float32).reshape(-1, 1, 2), np.eye(3), None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    est = []
    for rv, t in zip(Rs, ts):
        M = cv2.Rodrigues(rv)[0]; t = t.ravel(); n = M[:, 2]; a = math.atan2(-n[0], -n[2]); est.append((a, t))
    a, t = min(est, key=lambda e: abs(e[0] + turn)) if gyro is None else (-turn + gyro, est[0][1])
    where = lambda a, t: np.array([t[0] * math.cos(a) + t[2] * math.sin(a), -t[0] * math.sin(a) + t[2] * math.cos(a)])
    return np.hypot(*(where(a, t) - where(-turn, np.array([0, 0, dist])))) + abs(rng.normal(0, 5)), math.degrees(abs(a + turn))

for size, sheet in ((100, "2 on an A4 sheet"), (160, "1 on an A4 sheet")):
    for d in (1000, 2000, 3000):
        a = np.array([one(size, d, rng.uniform(-40, 40), None) for _ in range(400)]); b = np.array([one(size, d, rng.uniform(-40, 40), math.radians(rng.normal(0, 3))) for _ in range(400)])
        print(f"{size} mm marker ({sheet}, read up to about {1.5 * size / 60:.1f} m) at {d / 1000:.0f} m: by itself off {np.median(a[:, 0]):.0f} mm, 9 in 10 {np.percentile(a[:, 0], 90):.0f}, heading {np.median(a[:, 1]):.1f} deg; "
              f"heading from a gyroscope 3 deg off: {np.median(b[:, 0]):.0f} mm, 9 in 10 {np.percentile(b[:, 0], 90):.0f}")
