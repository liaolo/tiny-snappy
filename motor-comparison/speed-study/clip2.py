"""Today's walk, Gentle walk, Sprint and the fast sprint side by side, each driven by the compiled firmware copy in my simulation (robot 0).  python clip2.py QUICKNAME [check]"""
import json
import os
import subprocess
import sys

os.environ["GENTLE"] = "1"
import mujoco
import numpy as np
from PIL import Image, ImageDraw

import flow
from clip import INK, PAPER, RED, SKIN, SOFT, bot, font

W, H, FPS, SECS = 480, 760, 50, 12


def main():
    quick = json.loads((flow.fast.HERE / f"peak-{sys.argv[1]}.json").read_text())["gait"]; p = json.loads((flow.fast.HERE / "sprint-L36.json").read_text())["p"]; fast_ = [*p[:12], 1, *p[12:], 0, 0, 0]
    vis = f'<visual><global offwidth="{W * 2}" offheight="{H * 2}" fovy="34"/><quality shadowsize="8192" offsamples="4"/><headlight ambient=".46 .46 .46" diffuse=".34 .34 .34" specular=".05 .05 .05"/><map znear=".02" zfar="30"/></visual>'
    a, b, _ = bot.robot_xml(12, looks=True); m = mujoco.MjModel.from_xml_string(f'<mujoco><compiler angle="radian"/>{vis}<asset>{SKIN}{a}</asset><worldbody><light directional="true" pos=".8 -.7 1.8" dir="-.4 .35 -.9" diffuse=".6 .6 .6" specular=".1 .1 .1"/><geom type="plane" size="9 9 .1" material="t"/>{b}</worldbody></mujoco>')
    d = mujoco.MjData(m); r = mujoco.Renderer(m, H, W); c = mujoco.MjvCamera(); c.azimuth, c.elevation, c.distance = 150, -18, .74; runs = []
    for title, note, style, g, bank in (("Today's walk", "at worst over 3 A", 0, None, 3.0), ("Gentle walk", "same speed, about 3 A at worst", 2, quick, 3.0), ("Sprint", "peaks of 3.5 to 4.6 A", 3, None, 3.6), ("Fast sprint", "needs a 5 A supply", 2, fast_, 5.0)):
        q = []; s = flow.steady("own", 0, "forward", style, g, secs=SECS, record=q, bank=bank); q = np.array([x[0] for x in q]); y = np.convolve(np.pad(q[:, 0], 25, "edge"), np.ones(51) / 51, "valid"); runs.append((title, note, q, y)); print(title, {k: round(s[k], 2) for k in ("v", "peak", "mean")})
    n = min(len(x[2]) for x in runs); check = "check" in sys.argv; out = flow.fast.HERE / "today-vs-sprints.mp4"; tmp = out.with_name("new-clip.mp4"); ff = None
    if not check: ff = subprocess.Popen(["/opt/homebrew/bin/ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(tmp)], stdin=subprocess.PIPE)
    for i in ((300,) if check else range(n)):
        im = Image.new("RGB", (1920, 1080), PAPER); g = ImageDraw.Draw(im)
        for j, (title, note, q, y) in enumerate(runs):
            d.qpos[:] = q[i]; mujoco.mj_forward(m, d); c.lookat[:] = [y[i], q[i][1], .055]; r.update_scene(d, c); r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 1; im.paste(Image.fromarray(r.render()), (j * W, 210)); mid = j * W + W // 2
            g.text((mid, 74), title, font=font(50), fill=INK, anchor="mm"); g.text((mid, 144), note, font=font(28, False), fill=SOFT, anchor="mm"); t = f"{(q[i][0] - q[0][0]) * 100:.0f} cm"; w = font(50).getlength(t) / 2 + 26; g.rounded_rectangle((mid - w, 868, mid + w, 942), 18, fill=PAPER); g.text((mid, 905), t, font=font(50), fill=RED, anchor="mm")
            if j: g.line((j * W, 0, j * W, 970), fill=(200, 200, 198), width=3)
        g.text((960, 1024), "Physics simulation at real speed, with motor delay, gear play and a sagging battery. Nothing is built or measured yet.", font=font(29, False), fill=SOFT, anchor="mm")
        if ff: ff.stdin.write(im.tobytes())
        else: im.save(flow.fast.HERE / "check.png")
    if ff: ff.stdin.close(); print("ffmpeg", ff.wait(), n / FPS, "s"); os.replace(tmp, out)


if __name__ == "__main__": main()
