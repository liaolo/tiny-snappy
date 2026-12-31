"""How well one picture places the robot in a room that was scanned once.   ../../../.venv/bin/python scan.py
A simple model, not real pictures: a 4 x 3 m room with furniture faces, a camera 64 mm above the floor that sees 74 degrees across, and what each method measures with
assumed errors (stated below). It shows how those errors turn into millimetres; it can't show how often the matching itself fails."""
import math

import numpy as np
from scipy.optimize import least_squares

RNG = np.random.default_rng(3)
W, D, H, F = 4000, 3000, 64.0, 640 / math.radians(100)
BOXES = [(0, 0, 1800, 850), (3300, 300, 4000, 1500), (1500, 2600, 2900, 3000), (600, 1900, 900, 2200)]        # sofa, cupboard, shelf, a small table's leg block
SEG = [((0, 0), (W, 0)), ((W, 0), (W, D)), ((W, D), (0, D)), ((0, D), (0, 0))]
for a, b, c, d in BOXES: SEG += [((a, b), (c, b)), ((c, b), (c, d)), ((c, d), (a, d)), ((a, d), (a, b))]
SEG = np.array(SEG, float)


def cast(p, ang):
    """Distance to the nearest wall or furniture face along each direction."""
    d = np.stack([np.cos(ang), np.sin(ang)], -1)[:, None]; a, e = SEG[None, :, 0] - p, (SEG[:, 1] - SEG[:, 0])[None]
    den = d[..., 0] * e[..., 1] - d[..., 1] * e[..., 0]
    with np.errstate(divide="ignore", invalid="ignore"):
        t, u = (a[..., 0] * e[..., 1] - a[..., 1] * e[..., 0]) / den, (a[..., 0] * d[..., 1] - a[..., 1] * d[..., 0]) / den
    return np.where((t > 1) & (u >= 0) & (u <= 1), t, 1e9).min(1)


def place():
    while True:
        p = np.array([RNG.uniform(200, W - 200), RNG.uniform(200, D - 200)]); h = RNG.uniform(-math.pi, math.pi)
        if any(a - 100 < p[0] < c + 100 and b - 100 < p[1] < d + 100 for a, b, c, d in BOXES): continue
        if 500 < np.median(cast(p, h + np.linspace(-.6, .6, 21))) < 2500: return p, h


def features(n, px, mapmm, bias):
    """n points matched between the picture and the scan: each px off in the picture and mapmm off in the scan, all of the scan together bias mm off (its own drift)."""
    p, h = place(); a = h + RNG.uniform(-.62, .62, n); d = cast(p, a); z = RNG.uniform(0, np.minimum(900, H + d * .8))
    X = np.c_[p + np.c_[np.cos(a), np.sin(a)] * d[:, None], z] + RNG.normal(0, mapmm, (n, 3)); X[:, :2] += RNG.normal(0, bias, 2)
    obs = np.c_[a - h, np.arctan2(z - H, d)] + RNG.normal(0, px / F, (n, 2)); tilt = RNG.normal(0, math.radians(.7), 2)
    obs[:, 1] += tilt[0] + tilt[1] * obs[:, 0]
    def res(v):
        q = X[:, :2] - v[:2] * 1000; b = np.arctan2(q[:, 1], q[:, 0]) - v[2]
        return np.r_[(b - obs[:, 0] + np.pi) % (2 * np.pi) - np.pi, np.arctan2(X[:, 2] - v[3] * 1000, np.hypot(*q.T)) + v[4] + v[5] * obs[:, 0] - obs[:, 1], (v[3] * 1000 - H) / 5 * px / F, v[4:] / .02 * px / F] * F / px
    r = least_squares(res, [*(p + RNG.normal(0, 100, 2)) / 1000, h + RNG.normal(0, .05), H / 1000, 0, 0], loss="soft_l1").x
    return np.hypot(*(r[:2] * 1000 - p)), abs(math.degrees(r[2] - h))


def edges(px, tilt, mapmm):
    """Only the line where floor meets wall or furniture, found in 60 picture columns, compared with the scan's shape. It starts from steps and gyroscope: 150 mm, 3 deg off."""
    p, h = place(); a = np.linspace(-.62, .62, 60); d = cast(p, h + a) + RNG.normal(0, mapmm, 60)
    down = np.arctan2(H, d) + RNG.normal(0, px / F, 60) + RNG.normal(0, math.radians(tilt)) + RNG.normal(0, math.radians(tilt)) * a
    q0 = np.r_[p + RNG.normal(0, 106, 2), h + math.radians(RNG.normal(0, 3))]
    def cost(v): return np.r_[np.clip((np.arctan2(H, cast(v[:2] * 1000, v[2] + a)) - down) * F / px, -4, 4), (v[:2] * 1000 - q0[:2]) / 106, (v[2] - q0[2]) / math.radians(3)]
    best = min((least_squares(cost, [*(q0[:2] + np.r_[x, y]) / 1000, q0[2]], diff_step=1e-3, max_nfev=25) for x, y in ((0, 0), (90, 0), (-90, 0), (0, 90), (0, -90))), key=lambda r: r.cost).x
    return np.hypot(*(best[:2] * 1000 - p)), abs(math.degrees(best[2] - h))


def show(name, f, n=200):
    e = np.array([f() for _ in range(n)]); m, q = np.median(e, 0), np.percentile(e, 90, 0)
    print(f"{name}: usual {m[0]:.0f} mm {m[1]:.1f} deg, 9 in 10 within {q[0]:.0f} mm {q[1]:.1f} deg", flush=True)


show("150 good matches, 1 px, scan 10 mm rough and 10 mm shifted", lambda: features(150, 1, 10, 7))
show(" 60 matches, 2 px, scan 20 mm rough and 20 mm shifted", lambda: features(60, 2, 20, 14))
show(" 20 matches, 3 px (dim, or scanned from standing height), same scan", lambda: features(20, 3, 20, 14))
show("  8 matches, 4 px, same scan", lambda: features(8, 4, 20, 14))
show("floor edges, camera's tilt known to 0.2 deg, 1 px", lambda: edges(1, .2, 15))
show("floor edges, tilt known to 0.7 deg, 2 px (closer to a walking robot)", lambda: edges(2, .7, 15))
