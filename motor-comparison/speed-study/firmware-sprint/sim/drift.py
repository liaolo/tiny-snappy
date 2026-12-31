"""How far the robot is from where it believes it is, after 0.5, 1, 2 and 3 m of walking with turns, counting only steps and its gyroscope.
../../../.venv/bin/python drift.py     (first: walk.py straight, which writes what each robot can learn about itself)
Simulated: the 24 varied robots with the firmware's own code, floors 0.7 to 1.3 times as grippy as where it learned, slipping feet, a gyroscope with noise
(15 mdps per root hertz, the chip's data sheet), a zero that is 0.05 deg/s off after each rest (estimate), and a scale 3 % (data sheet) or 1 % off (after calibrating).
Not simulated: rugs with deep pile, doorsteps, cables, bumps, being picked up."""
import json
import multiprocessing as mp

import numpy as np

import walk as W

MARKS = (500, 1000, 2000, 3000)


def trip(a):
    how, k = a
    rng = np.random.default_rng(4000 + k)
    grip, zero, sc, legs = rng.uniform(.7, 1.3), rng.normal(0, .05), rng.normal(), [rng.uniform(30, 90) * rng.choice([-1, 1]) for _ in range(7)]
    gyro = (zero, 1 + sc * (.01 if how == "learned" else .03), .015)
    r = W.Robot(k, grip, gyro=gyro)
    r.no_gyro = how == "none"
    r.go(2); r.wait()
    x0, y0, h0 = r.pose[-1]; r.told(0, 0, 0)
    if how == "learned":
        s = np.array(json.loads((W.HERE / "build" / "straight.json").read_text())["forward 1"][str(k)]["1.0"][-1])
        r.L.learned(r.a, s[0] / (39 * 24.0), 1, s[1] / s[0])            # one 25 s walk in front of the marker, once
    out, n = {}, 0
    for i, turn in enumerate(legs):
        if i: W.turn(r, turn)
        r.hold(1, r.where()[2]); r.play("forward"); last = r.pose[-1]; way = 0
        for _ in range(40 * 50):
            r.tick(); p = r.pose[-1]
            if len(r.pose) % 25 == 0: way += np.hypot(p[0] - last[0], p[1] - last[1]); last = p
            total = n + way
            for m in MARKS:
                if m not in out and total >= m:
                    c, s = np.cos(np.radians(h0)), np.sin(np.radians(h0)); d = np.array([p[0] - x0, p[1] - y0]); true = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]])
                    w = r.where(); out[m] = (float(np.hypot(*(w[:2] - true))), abs((w[2] - (p[2] - h0) + 180) % 360 - 180))
            if way >= 500 or 3000 in out: break
        n += way; r.stop(); r.wait(4)
        if 3000 in out: break
    return out, r.up


if __name__ == "__main__":
    W.build()
    with mp.get_context("spawn").Pool(W.WORKERS) as pool:
        for how, name in (("none", "steps only, no gyroscope"), ("plain", "steps + gyroscope, nothing learned"), ("learned", "steps + gyroscope, speed, sideways drift and scale learned once")):
            R = pool.map(trip, [(how, k) for k in range(24)], chunksize=1)
            print(f"{name}  (a turn of 30 to 90 deg after every half metre; falls {sum(u < .7 for _, u in R)})")
            for m in MARKS:
                e = np.array([o[m] for o, _ in R if m in o])
                print(f"   after {m / 1000:.1f} m: off by {np.median(e[:, 0]):4.0f} mm usually, {np.percentile(e[:, 0], 90):4.0f} in 9 of 10, {e[:, 0].max():4.0f} worst; heading {np.median(e[:, 1]):4.1f}, {np.percentile(e[:, 1], 90):4.1f}, {e[:, 1].max():4.1f} deg   ({len(e)} robots)", flush=True)
