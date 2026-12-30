"""Docks 24 simulated robots from 24 places.   ../.venv-brain/bin/python simulate.py [range]
Real: the marker detector, on drawn pictures with blur, noise and a lens that differs from what the program believes. The robots'
speeds and drift come from the walking simulation (gaits.json). Not simulated: legs touching the post, rugs, glare, obstacles, charging."""
import json
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np

import dock

HERE = Path(__file__).resolve().parent
F = 640 / math.radians(100)                      # a "120 degree" lens: about 100 across, 120 corner to corner
GAITS = json.loads((HERE / "gaits.json").read_text())
SIDE = 480
_c = 40
TAG = np.full((_c * 10, _c * 10), 255, np.uint8)
TAG[_c:-_c, _c:-_c] = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), dock.TAG_ID, _c * 8)
SHEET = dock.TAG_MM * 10 / 8                     # with its white edge
SS = 3                                           # rays a pixel, each way


def picture(pose, lens, height, yaw_off, rng):
    """What the camera sees: a wall, the floor, and the marker."""
    x, y, a = pose
    cx, cy = x + dock.CAMERA_X * math.cos(a), y + dock.CAMERA_X * math.sin(a)
    a = a + yaw_off
    gx, gy = np.meshgrid((np.arange(640 * SS) + .5) / SS, (np.arange(480 * SS) + .5) / SS)
    dx, dy = (gx - 320) / lens.f, (gy - 240) / lens.f
    r = np.hypot(dx, dy)
    s = np.sinc(r / np.pi)                       # direction of each ray: equidistant lens
    left, down, ahead = -dx * s, dy * s, np.cos(r)
    wx, wy = ahead * math.cos(a) - left * math.sin(a), ahead * math.sin(a) + left * math.cos(a)
    im = np.where(down > 0, 118., 168.)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (dock.MARKER_X - cx) / wx
        u, v = (cy + t * wy) / SHEET + .5, (t * down - height) / SHEET + .5      # from the front, its left is at +y
    on = (t > 0) & (u > 0) & (u < 1) & (v > 0) & (v < 1)
    n = TAG.shape[0]
    im[on] = 30 + TAG[(v[on] * n).astype(int), ((1 - u[on]) * n).astype(int)] * .75
    im = im.reshape(480, SS, 640, SS).mean((1, 3))
    im = cv2.GaussianBlur(im, (0, 0), rng.uniform(.6, 1.0)) * rng.uniform(.6, 1.05) + rng.normal(0, 4, im.shape)
    ok, j = cv2.imencode(".jpg", np.clip(im, 0, 255).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 80])
    return cv2.imdecode(j, 0)


def run(k, pose, seed):
    rng = np.random.default_rng(seed)
    gait = GAITS[k]
    real = dock.Lens(F * rng.uniform(.98, 1.02))
    height, yaw_off = rng.uniform(-8, 8), math.radians(rng.normal(0, 1))       # marker against camera, mm; the camera a little askew
    eye, pilot = dock.Eye(dock.Lens(F)), dock.Pilot()
    pose, t, worked, seen_far = np.array(pose, float), 0., 0., 0
    while True:
        im = picture(pose, real, height + rng.normal(0, 1), yaw_off + math.radians(rng.normal(0, .5)), rng)
        act = pilot.next(eye.look(im), t)
        if isinstance(act, str):
            if act == "look":
                t += .4
                continue
            if act == "sit":
                pose[:2] += rng.normal(0, 3, 2)                                 # sitting down moves it a few mm
                t += 2
            return act, pose, t, pilot
        move, s = act
        if worked + s > 30:                      # the firmware's rest for the servos
            t, worked = t + 60, 0.
        vx, vy, w = np.array(gait[move]) * rng.normal(1, .08) + rng.normal(0, [1.5, 1.5, .015])
        s_real = max(0, s - .12 + rng.normal(0, .04))                           # it fades in and out of a movement
        for _ in range(20):
            h = pose[2] + w * s_real / 40
            pose += np.array([vx * math.cos(h) - vy * math.sin(h), vx * math.sin(h) + vy * math.cos(h), w]) * s_real / 20
        pose[2] = (pose[2] + math.pi) % (2 * math.pi) - math.pi
        t, worked = t + s + .8, worked + s       # .8 s: stop, stand still, picture, decide


def job(a):
    return run(*a)


if __name__ == "__main__":
    import multiprocessing as mp
    if "range" in sys.argv:                      # how far off it still finds the marker, and how wrong it then is
        eye = dock.Eye(dock.Lens(F))
        rng = np.random.default_rng(1)
        for off in (0, 30, 50, 60):
            for d in (300, 600, 900, 1200, 1500, 1800, 2100, 2500):
                e, n = [], 0
                for _ in range(12):
                    b = math.radians(off)
                    p = np.array([dock.MARKER_X - d * math.cos(b), d * math.sin(b), -b])
                    s = eye.look(picture(p, dock.Lens(F * rng.uniform(.98, 1.02)), 0, 0, rng))
                    if s is not None:
                        n += 1
                        e.append(np.abs(s - p))
                if n:
                    m = np.median(e, 0)
                    print(f"{off:2} deg from the side, {d:4} mm: found {n:2}/12, off by {m[0]:.0f} mm, {m[1]:.0f} mm, {math.degrees(m[2]):.1f} deg")
                else:
                    print(f"{off:2} deg from the side, {d:4} mm: not found")
        sys.exit()
    fresh = int(os.environ.get("SEED", 0))          # another number: other starts, other luck
    for name, spread, seeds in (("in front of the marker, up to 50 degrees to the side", 50, 0), ("up to 75 degrees to the side", 75, 100)):
        jobs = []
        for k in range(24):
            r = np.random.default_rng(500 + seeds + k + fresh)
            d, b = r.uniform(500, 1500), math.radians(r.uniform(-spread, spread))
            jobs.append((k, (dock.MARKER_X - d * math.cos(b), d * math.sin(b), r.uniform(-math.pi, math.pi)), 900 + seeds + k + fresh))
        with mp.get_context("spawn").Pool(12) as p:
            R = p.map(job, jobs)
        good, T, E = 0, [], []
        print(f"\n24 starts 0.5 to 1.5 m away, {name}, facing any way:")
        for (k, start, _), (act, pose, t, pilot) in zip(jobs, R):
            ok = act == "sit" and np.hypot(*pose[:2]) <= 15 and abs(math.degrees(pose[2])) <= 10
            cad = act == "sit" and abs(pose[0]) <= 13 and abs(pose[1]) <= 15 and abs(math.degrees(pose[2])) <= 10
            good += ok
            if act == "sit":
                T.append(t), E.append((abs(pose[0]), abs(pose[1]), abs(math.degrees(pose[2]))))
            if not ok:
                print(f"  robot {k}: {act}, ended {pose[0]:.0f}, {pose[1]:.0f} mm, {math.degrees(pose[2]):.1f} deg after {t:.0f} s{' (fits the pads)' if cad else ''}")
        print(f"  docked within 15 mm and 10 degrees: {good} of 24; sat down {len(T)}; time median {np.median(T):.0f} s, longest {max(T):.0f} s (with the servos' rests)")
        print(f"  worst errors when it sat: {np.max(E, 0).round(1).tolist()} (mm along, mm across, degrees); median {np.median(E, 0).round(1).tolist()}")
