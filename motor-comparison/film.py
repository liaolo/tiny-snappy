"""The comparison film: six versions, same time, same camera angle.  ../.venv/bin/python film.py [check]"""
import subprocess
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import gait8
from arms import aim
from model import HERE, IX, JOINTS, build
from sim import CLIPS, adr, begin, free, play
from versions import CANDIDATES, locked

ORDER = ["22", "18", "16", "14", "12", "8"]
W, H = 640, 460                                       # a cell
FPS = 50
ACTS = [("Walk forward", 4.2), ("Turn left", 4.2), ("Raise the claws", None), ("Wave", None), ("Claw snap", 3.0), ("Dance", 5.0)]


def score():
    """22 angles at 50 Hz for the full robot, and which act each frame belongs to."""
    q, _, who = play(["stand", "forward:4.2", "left:4.2", "stand", "claws_up", "wave", "dance:5"])
    names = {"forward": 0, "left": 1, "claws_up": 2, "wave": 3, "dance": 5}
    act = np.array([names.get(w, -1) for w in who])
    first, last = np.argmax(act == 0) - 20, len(q)
    act[act == -1] = [1 if i > np.argmax(act == 1) else 0 for i in np.nonzero(act == -1)[0]]
    k = np.argmax(act == 5)
    n = int(3.0 * FPS)
    snap = np.repeat(q[k - 1:k], n, 0)                # ours: both claws open and shut three times
    t = np.arange(n) / FPS
    env = np.clip(np.minimum(t, t[-1] - t) / 0.25, 0, 1)
    a = np.radians(68) * env * (0.5 - 0.5 * np.cos(2 * np.pi * t)) ** 0.7
    snap[:, IX["LF_J4"]] = q[k - 1, IX["LF_J4"]] - a
    snap[:, IX["RF_J4"]] = q[k - 1, IX["RF_J4"]] + a
    q, act = np.vstack([q[:k], snap, q[k:]]), np.concatenate([act[:k], np.full(n, 4), act[k:]])
    return q[first:last + n], act[first:last + n]


def orders_for(name, q, act):
    v = CANDIDATES[name]
    if v["legs"] == 3:
        return aim(q, v["free"], v["fixed"]) if v["fixed"] else q
    P = gait8.params()
    out = np.repeat(gait8.pose(P)[None], len(q), 0)
    for i, move in ((0, "forward"), (1, "left"), (5, "dance")):
        f = np.nonzero(act == i)[0]
        m = gait8.body(P, move, len(f) / FPS + 0.1)[:len(f)]
        w = np.clip(np.minimum(np.arange(len(f)), np.arange(len(f))[::-1]) / 15, 0, 1)[:, None]
        out[f] = out[f] + w * (m - out[f])
    return gait8.limits(gait8.slow(aim(out, v["free"], v["fixed"])))


def one(a):
    name, only = a
    q, act = score()
    q = orders_for(name, q, act)
    lock = locked(CANDIDATES[name])
    m = build(lock, looks=True, size=(W * 2, H * 2))
    phys = build(lock)                                # the same robot with the same contact figures as in the tests
    m.geom_friction[:] = 0
    m.geom_friction[[g for g in range(m.ngeom) if not m.geom(g).name.startswith("v_")], :] = phys.geom_friction
    d = mujoco.MjData(m)
    use = [IX[j] for j in free(m)]
    begin(m, d, q[0, use])
    n = round(0.02 / m.opt.timestep)
    r = mujoco.Renderer(m, H * 2, W * 2)
    o = mujoco.MjvOption()
    o.geomgroup[:] = 0
    o.geomgroup[0] = o.geomgroup[1] = 1
    cam = mujoco.MjvCamera()
    path = HERE / "frames" / name
    path.mkdir(parents=True, exist_ok=True)
    look = None
    for i, row in enumerate(q):
        d.ctrl[:] = row[use]
        for _ in range(n):
            mujoco.mj_step(m, d)
        w, x, y, z = d.qpos[3:7]
        yaw = np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
        heading = yaw if act[i] < 2 or i < 2 else heading + (yaw - heading) * 0.05
        look = d.qpos[:2].copy() if look is None else look + (d.qpos[:2] - look) * 0.06
        if only and i not in only:
            continue
        # the same view of every robot: still while it walks and turns; while the claws go up it moves round to the front
        u = np.clip((i - np.argmax(act == 2)) / 110, 0, 1)
        u = u * u * (3 - 2 * u)
        cam.lookat[:] = [look[0] + 0.02 * (1 - u), look[1], 0.058 + 0.016 * u]
        cam.distance, cam.azimuth, cam.elevation = 0.47, 150 + u * (heading + 24), -25
        r.update_scene(d, cam, o)
        r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 1
        Image.fromarray(r.render()).resize((W, H), Image.LANCZOS).save(path / f"{i:04d}.png")
    x, y = d.qpos[4:6]
    return name, round(1 - 2 * (x * x + y * y), 2)


NOTES = {                                             # act by act, from the measured table in README.md
    "18": {3: "smaller wave"},
    "16": {1: "turns slower", 3: "only the claw moves", 5: "smaller arm moves"},
    "14": {1: "turns slower", 3: "lost", 4: "lost", 5: "arms barely move"},
    "12": {1: "turning nearly lost", 2: "lost", 3: "lost", 4: "lost", 5: "legs only"},
    "8": {0: "rough walk of our own", 1: "rough turn of our own", 2: "lost", 3: "lost", 4: "lost", 5: "simple sway of our own"},
}
INK, SOFT, RED = (28, 28, 30), (105, 105, 110), (196, 44, 28)
TOP, BOTTOM = 104, 56


def font(size, bold=True):
    return ImageFont.truetype("/System/Library/Fonts/HelveticaNeue.ttc", size, index=1 if bold else 0)


def sheet(i, act, title=None, foot="Simulation. Same time and same view for all six. Real parts for fewer motors would need redesigning."):
    cells = {n: Image.open(HERE / "frames" / n / f"{i:04d}.png") for n in ORDER}
    im = Image.new("RGB", (1920, 1080), cells["22"].getpixel((3, 3)))
    g = ImageDraw.Draw(im)
    for k, n in enumerate(ORDER):
        x, y = k % 3 * W, TOP + k // 3 * H
        im.paste(cells[n], (x, y))
        g.text((x + 28, y + 14), f"{n} motors", font=font(38), fill=INK)
        note = NOTES.get(n, {}).get(act)
        if note:
            g.text((x + 28, y + 60), note, font=font(27, False), fill=RED)
    for x in (W, 2 * W):
        g.line((x, TOP, x, TOP + 2 * H), fill=(205, 205, 200), width=2)
    for y in (TOP, TOP + H, TOP + 2 * H):
        g.line((0, y, 1920, y), fill=(205, 205, 200), width=2)
    g.text((960, TOP // 2), title or ACTS[act][0], font=font(60), fill=INK, anchor="mm")
    g.text((960, 1080 - BOTTOM // 2), foot, font=font(25, False), fill=SOFT, anchor="mm")
    return im


if __name__ == "__main__":
    import multiprocessing as mp
    q, act = score()
    print("seconds", len(q) / FPS)
    if "compose" not in sys.argv:
        with mp.get_context("spawn").Pool(6) as p:
            for r in p.imap_unordered(one, [(n, None) for n in ORDER]):
                print(r, flush=True)
    out = HERE / "tiny-snappy-motor-comparison.mp4"
    ff = subprocess.Popen(["/opt/homebrew/bin/ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", str(FPS), "-i", "-",
                           "-c:v", "libx264", "-crf", "19", "-preset", "medium", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)], stdin=subprocess.PIPE)
    for i in range(len(q)):
        ff.stdin.write(sheet(i, int(act[i])).tobytes())
    ff.stdin.close()
    print("ffmpeg", ff.wait())
    k = np.nonzero(act == 3)[0]
    sheet(int(k[int(len(k) * 0.5)]), 3, "The wave pose").save(HERE / "wave-pose.png")
