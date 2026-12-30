"""The 18-motor robot with its own movements.   ../.venv/bin/python film18.py [still]"""
import subprocess
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw

import check18
import sim
from film import FPS, INK, SOFT, font
from model import HERE, IX, build
from sim import adr, begin, free

W, H, TOP, BOTTOM = 1920, 1080, 104, 56
PLAN = ["stand", "forward:4.5", "left:4", "right:4", "stand", "claws_up", "wave", "dance:5", "swing:4"]
TITLE = dict(forward="Walk", left="Turn left", right="Turn right", claws_up="Raise the claws", wave="Wave", dance="Dance", swing="Swing")

if __name__ == "__main__":
    q, _, who = sim.play(PLAN)
    q = check18.full(q)
    first = who.index("forward") - 20
    q, who = q[first:], ["forward"] * 20 + who[first + 20:]
    k = 0
    while k < len(who):                                # standing between acts belongs to the act before
        if who[k] == "stand":
            who[k] = who[k - 1]
        k += 1
    m = build(check18.LOCK, looks=True, size=(W, H))
    phys = build(check18.LOCK)
    m.geom_friction[:] = 0
    m.geom_friction[[g for g in range(m.ngeom) if not m.geom(g).name.startswith("v_")], :] = phys.geom_friction
    m.geom_friction[:, 0] = np.where(m.geom_friction[:, 0] > 0, 0.6, 0)
    d = mujoco.MjData(m)
    use = [IX[j] for j in free(m)]
    begin(m, d, q[0, use])
    n = round(.02 / m.opt.timestep)
    r = mujoco.Renderer(m, H - TOP - BOTTOM, W)
    o = mujoco.MjvOption()
    o.geomgroup[:] = 0
    o.geomgroup[0] = o.geomgroup[1] = 1
    cam = mujoco.MjvCamera()
    out = HERE / "tiny-snappy-18-motors.mp4"
    stills = {int(np.nonzero(np.array(who) == a.strip("2"))[0][int(sum(np.array(who) == a.strip("2")) * f)]): a for a, f in (("forward", .5), ("right", .6), ("wave", .3), ("wave2", .42), ("dance", .5), ("swing", .5))}
    ff = None if "still" in sys.argv else subprocess.Popen(
        ["/opt/homebrew/bin/ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-crf", "19",
         "-preset", "medium", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)], stdin=subprocess.PIPE)
    look, heading, up0 = None, 0, who.index("claws_up")
    for i, row in enumerate(q):
        d.ctrl[:] = row[use]
        mujoco.mj_step(m, d, n)
        w, x, y, z = d.qpos[3:7]
        yaw = np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
        heading = yaw if i < 2 else heading + (yaw - heading) * .05
        look = d.qpos[:2].copy() if look is None else look + (d.qpos[:2] - look) * .06
        if ff is None and i not in stills:
            continue
        u = np.clip((i - up0) / 110, 0, 1)
        u = u * u * (3 - 2 * u)
        cam.lookat[:] = [look[0] + .02 * (1 - u), look[1], .052 + .010 * u]
        cam.distance, cam.azimuth, cam.elevation = .46 - .04 * u, 150 + u * (heading + 12), -25 - 3 * u
        r.update_scene(d, cam, o)
        r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 1
        px = r.render()
        im = Image.new("RGB", (W, H), tuple(int(v) for v in px[3, 3]))
        im.paste(Image.fromarray(px), (0, TOP))
        g = ImageDraw.Draw(im)
        g.text((W // 2, TOP // 2), TITLE[who[i]], font=font(60), fill=INK, anchor="mm")
        g.text((28, TOP + 14), "18 motors", font=font(38), fill=INK)
        g.text((W // 2, H - BOTTOM // 2), "Simulation, real speed. The arms still show the old parts: their elbow and wrist are now fixed.", font=font(25, False), fill=SOFT, anchor="mm")
        if ff:
            ff.stdin.write(im.tobytes())
        if i in stills:
            im.save(f"/tmp/tiny-snappy/mc/s_{stills[i]}.png")
    if ff:
        ff.stdin.close()
        print("ffmpeg", ff.wait(), len(q) / FPS, "s")
