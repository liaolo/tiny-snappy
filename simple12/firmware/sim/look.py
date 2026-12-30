"""What the robot's camera can tell from a picture of the dock: drawn pictures of the red sign with different markers, and of the sign alone.
../../../.venv/bin/python look.py table        Drawn, not photographed: blur, noise, JPEG with half the colour detail, and a lens 1 % off are in; glare, shadows and motion blur are not.
Dock's frame, mm and radians: the robot's middle belongs at (0, 0) facing +x; the sign's face is the plane x = FACE. Sizes from the dock drawing (style C)."""
import glob
import math
import multiprocessing as mp
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.append(glob.glob(str(ROOT / ".venv-brain/lib/python*/site-packages"))[0])       # OpenCV lives there; numpy still comes from .venv
sys.path.insert(0, str(ROOT / "brain"))
import cv2
from snappy import dock

FACE, CAM_X, CAM_Z, F = dock.FACE, dock.CAM_X, dock.CAM_Z, dock.PER_RADIAN
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
RED, BLACK, WHITE, FLOOR, WALL = (np.array(c, float) for c in ((175, 38, 36), (26, 26, 28), (212, 212, 206), (122, 112, 100), (170, 167, 162)))
EDGE = np.array([(70, 29.1), (66.2, 30), (62.6, 32.8), (59.4, 37.2), (56.8, 42.9), (55, 49.8), (54.1, 57.2), (54, 61), (54, 90)] + [(24 + 30 * math.cos(t), 90 + 30 * math.sin(t)) for t in np.linspace(.1, math.pi / 2, 12)])     # half its width at each height
CELLS = cv2.aruco.generateImageMarker(DICT, 7, 8 * 40) > 127


def rays(px, f, w, h):
    d = (np.asarray(px, float) - (w / 2, h / 2)) / f
    r = np.linalg.norm(d, axis=-1, keepdims=True)
    return d * np.sinc(r / np.pi), np.cos(r[..., 0])          # right and down, ahead: equidistant lens


def project(pose, pts, f, w, h):
    """Points (y left, z up) of the sign's face -> pixels."""
    x, y, a = pose
    cx, cy = x + CAM_X * math.cos(a), y + CAM_X * math.sin(a)
    dx, dy, up = FACE - cx, pts[:, 0] - cy, pts[:, 1] - CAM_Z
    ahead, left = dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)
    side = np.hypot(left, up); r = np.arctan2(side, ahead)
    k = f * r / np.maximum(side, 1e-9)
    return np.c_[w / 2 - left * k, h / 2 - up * k]


def picture(pose, kind, big, rng, dim=False, f=None):
    """Only the part of the picture around the sign is drawn. -> image, its corner in the whole picture, scale"""
    s = 2.5 if big else 1.0
    w, h, f0 = int(480 * s), int(640 * s), F * s * (f or rng.uniform(.99, 1.01))
    yaw = pose[2] + math.radians(rng.normal(0, .3)); pose = (pose[0], pose[1], yaw)
    p = project(pose, np.array([(-70, 125), (70, 125), (-70, 10), (70, 10)], float), f0, w, h)
    m = 14 * s
    x0, y0 = np.maximum(np.floor(p.min(0) - m), 0).astype(int); x1, y1 = np.minimum(np.ceil(p.max(0) + m), (w, h)).astype(int)
    if x1 - x0 < 20 or y1 - y0 < 16: return None, (0, 0), s
    rng_side, slope = rng.uniform(.6, 1), rng.uniform(-.6, .6)
    x1, y1 = x0 + (x1 - x0) // 16 * 16, y0 + (y1 - y0) // 16 * 16
    SS = 2 if big else 3
    if (x1 - x0) * (y1 - y0) > 5e5: SS = 1
    gx, gy = np.meshgrid(x0 + (np.arange((x1 - x0) * SS) + .5) / SS, y0 + (np.arange((y1 - y0) * SS) + .5) / SS)
    d, ahead = rays(np.stack([gx, gy], -1), f0, w, h)
    a = yaw; cx, cy = pose[0] + CAM_X * math.cos(a), pose[1] + CAM_X * math.sin(a)
    left, down = -d[..., 0], d[..., 1]
    wx, wy = ahead * math.cos(a) - left * math.sin(a), ahead * math.sin(a) + left * math.cos(a)
    im = np.where((down > 0)[..., None], FLOOR, WALL)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (FACE - cx) / wx
        Y, Z = cy + t * wy, CAM_Z - t * down
    front = t > 0
    shape = lambda Y, Z: (np.abs(Y) < np.interp(Z, EDGE[:, 1], EDGE[:, 0])) & (Z > 29.1) & (Z < 120)
    with np.errstate(divide="ignore", invalid="ignore"):                                  # the sign's thickness: slices behind its face, a little darker
        for deep in (14, 11, 8, 5, 2):
            t2 = (dock.FRONT + deep - cx) / wx
            im[(t2 > 0) & shape(cy + t2 * wy, CAM_Z - t2 * down)] = RED * rng_side
    t0 = (dock.FRONT - cx) / wx; Y0, Z0 = cy + t0 * wy, CAM_Z - t0 * down
    im[(t0 > 0) & shape(Y0, Z0)] = RED
    if kind[0] != "r":                                                                    # the black plate with its thin white line
        for q, c in ((41.8, WHITE), (40.3, BLACK)): im[(t0 > 0) & (np.abs(Y0) < q) & (np.abs(Z0 - 75) < q) & (np.hypot(np.maximum(np.abs(Y0) - q + 17, 0), np.maximum(np.abs(Z0 - 75) - q + 17, 0)) < 17)] = c
    im[front & (np.abs(Y) < 95) & (Z > 0) & (Z <= 29)] = BLACK
    if kind != "none":
        size = float(kind[1:])
        if kind[0] == "w": im[front & (np.abs(Y) < size * .625) & (np.abs(Z - 75) < size * .625)] = WHITE
        u, v = (Y + size / 2) / size, (Z - 75) / size + .5
        on = front & (u >= 0) & (u < 1) & (v >= 0) & (v < 1); n = len(CELLS)
        cell = CELLS[((1 - v[on]) * n).astype(int).clip(0, n - 1), ((1 - u[on]) * n).astype(int).clip(0, n - 1)]
        im[on] = np.where(cell[:, None], WHITE if kind[0] == "w" else RED, BLACK)
    with np.errstate(divide="ignore", invalid="ignore"):                                  # the red cushion in front of the sign: its front and its top
        t3 = (90.2 - 7.5 - cx) / wx; t4 = (CAM_Z - 42) / down
        im[(t3 > 0) & (np.abs(cy + t3 * wy) < 24) & (np.abs(CAM_Z - t3 * down - 35) < 7)] = RED * .8
        im[(t4 > 0) & (np.abs(cy + t4 * wy) < 24) & (np.abs(cx + t4 * wx - 90.2) < 7.5)] = RED * 1.1
    im = im * (1 + slope * (gx - gx.mean()) / max(np.ptp(gx), 1))[..., None]               # light from one side
    im = im.reshape(y1 - y0, SS, x1 - x0, SS, 3).mean((1, 3))
    im = cv2.GaussianBlur(im, (0, 0), rng.uniform(.7, 1.1) * (1.6 if big else 1)) * (rng.uniform(.25, .35) if dim else rng.uniform(.7, 1.05))
    im += rng.normal(0, 7 if dim else 4, im.shape)
    ok, j = cv2.imencode(".jpg", np.clip(im, 0, 255).astype(np.uint8)[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 80, cv2.IMWRITE_JPEG_SAMPLING_FACTOR, cv2.IMWRITE_JPEG_SAMPLING_FACTOR_422])
    return cv2.imdecode(j, 1), (x0, y0), s


EYE = dock.Eye()


def see(im, at, s, heading=None, how="both"):
    """The brain's own code. how: sign | marker | both"""
    if im is None: return None
    if how == "both": return EYE.look(im, heading, at, (int(480 * s), int(640 * s)))
    got = getattr(EYE, how)(im, heading, at, int(480 * s), int(640 * s))
    return None if got is None else (got, how)


def job(a):
    kind, how, big, dim, off, dist, i = a
    rng = np.random.default_rng(abs(hash((off, dist, i, big))) % 2**32); b = math.radians(off)
    aim = -b + math.radians(rng.uniform(-8, 8))                                           # looks roughly at the sign from dist mm (lens to sign)
    lens = np.array([FACE - dist * math.cos(b), dist * math.sin(b)])
    pose = np.array([*(lens - CAM_X * np.array([math.cos(aim), math.sin(aim)])), aim])
    near = aim + math.radians(rng.normal(0, 2)); im, at, s = picture(pose, kind, big, rng, dim)
    got = see(im, at, s, near, how)
    return None if got is None else np.abs(got[0] - pose)


if __name__ == "__main__":
    N = 24; D = (80, 150, 300, 600, 1000, 1500, 2000, 3000)
    with mp.get_context("spawn").Pool(4) as pool:
        for kind, how, name in (("w60", "marker", "dock C's 60 mm marker"), ("w60", "both", "dock C, marker and outline together"), ("none", "sign", "no marker on dock C, only its red outline"), ("r60", "marker", "60 mm marker printed black on the red sign"), ("r30", "marker", "30 mm marker, black on red")):
            for big, dim, off in ((0, 0, 0), (0, 0, 35), (0, 1, 0), (1, 0, 0), (1, 0, 35), (1, 1, 0)):
                row = []
                G = pool.map(job, [(kind, how, big, dim, off, d, i) for d in D for i in range(N)], chunksize=4)
                for j, d in enumerate(D):
                    g = [x for x in G[j * N:j * N + N] if x is not None and x[0] < 1000]
                    if len(g) < N * .5: row.append(f"{d}: {len(g)}/{N}")
                    else: m = np.median(g, 0); q = np.percentile(g, 90, 0); row.append(f"{d}: {len(g)}/{N} {m[0]:.0f}/{m[1]:.0f} mm {math.degrees(m[2]):.1f} (9 in 10: {q[0]:.0f}/{q[1]:.0f} {math.degrees(q[2]):.1f})")
                print(f"{name}, {'1600x1200' if big else '640x480'}, {'dim' if dim else 'lit'}, {off} deg from the side | " + " | ".join(row), flush=True)
