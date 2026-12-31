"""Today's walk beside the two proposals, each played by the honest simulation (40 ms delay, gear play, sagging bank).  python clip.py [check]"""
import subprocess
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import fast
import race
import sprint
from fast import bot

W, H, FPS, SECS = 640, 800, 50, 10
INK, SOFT, RED, PAPER = (28, 28, 30), (95, 95, 100), (196, 44, 28), (246, 246, 244)
font = lambda s, b=True: ImageFont.truetype("/System/Library/Fonts/HelveticaNeue.ttc", s, index=1 if b else 0)
VISUAL = f'<visual><global offwidth="{W * 2}" offheight="{H * 2}" fovy="34"/><quality shadowsize="8192" offsamples="4"/><headlight ambient=".46 .46 .46" diffuse=".34 .34 .34" specular=".05 .05 .05"/><map znear=".02" zfar="30"/></visual>'
SKIN = '<texture name="t" type="2d" builtin="checker" rgb1=".86 .86 .84" rgb2=".79 .79 .77" width="256" height="256"/><material name="t" texture="t" texrepeat="10 10" texuniform="true"/><texture type="skybox" builtin="flat" rgb1=".86 .86 .85" rgb2=".86 .86 .85" width="32" height="32"/>'


def main():
    a, b, _ = bot.robot_xml(12, looks=True)
    m = mujoco.MjModel.from_xml_string(f'<mujoco><compiler angle="radian"/>{VISUAL}<asset>{SKIN}{a}</asset><worldbody><light directional="true" pos=".8 -.7 1.8" dir="-.4 .35 -.9" diffuse=".6 .6 .6" specular=".1 .1 .1"/><geom type="plane" size="9 9 .1" material="t"/>{b}</worldbody></mujoco>')
    d = mujoco.MjData(m); r = mujoco.Renderer(m, H, W); c = mujoco.MjvCamera(); c.azimuth, c.elevation, c.distance = 150, -18, .62
    runs = []
    for title, note, (p, pw, o) in (("Today's walk", "as in the firmware, full speed", (fast.bot.G12["walk"] + [1, 0, 0], "3A", {})), ("Sprint for 3 A", "about the limit of the planned bank", race.saved("L3")), ("Sprint for 3.6 A", "needs the stronger supply", race.saved("L36"))):
        q = []; s = sprint.run(np.array(p), 0, pw, secs=SECS, record=q, lag=40, **o); q = np.array(q)[15:]; x = q[:, 0]; y = np.convolve(np.pad(x, 25, "edge"), np.ones(51) / 51, "valid"); runs.append((title, note, q, y, s)); print(title, {k: round(float(s[k]), 2) for k in ("v", "peak", "mean")})
    n = min(len(q[2]) for q in runs); some = range(n) if "check" not in sys.argv else (100, 300)
    out = fast.HERE / "today-vs-sprints.mp4"; ff = None
    if "check" not in sys.argv: ff = subprocess.Popen(["/opt/homebrew/bin/ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)], stdin=subprocess.PIPE)
    for i in some:
        im = Image.new("RGB", (1920, 1080), PAPER); g = ImageDraw.Draw(im)
        for j, (title, note, q, y, s) in enumerate(runs):
            d.qpos[:] = q[i]; mujoco.mj_forward(m, d); c.lookat[:] = [y[i], q[i][1] * .8, .055]; r.update_scene(d, c); r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 1; im.paste(Image.fromarray(r.render()), (j * W, 190))
            mid = j * W + W // 2; g.text((mid, 66), title, font=font(54), fill=INK, anchor="mm"); g.text((mid, 134), note, font=font(32, False), fill=SOFT, anchor="mm")
            t = f"{(q[i][0] - q[0][0]) * 100:.0f} cm"; w = font(52).getlength(t) / 2 + 26; g.rounded_rectangle((mid - w, 890, mid + w, 966), 18, fill=PAPER); g.text((mid, 928), t, font=font(52), fill=RED, anchor="mm")
            if j: g.line((j * W, 0, j * W, 990), fill=(200, 200, 198), width=3)
        g.text((960, 1036), "Physics simulation at real speed, with motor delay, gear play and a sagging battery. Nothing is built or measured yet.", font=font(29, False), fill=SOFT, anchor="mm")
        if ff: ff.stdin.write(im.tobytes())
        else: im.save(fast.HERE / f"check-{i}.png")
    if ff: ff.stdin.close(); print("ffmpeg", ff.wait(), n / FPS, "s")


if __name__ == "__main__": main()
