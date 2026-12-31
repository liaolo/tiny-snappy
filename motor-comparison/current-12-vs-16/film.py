"""Makes the video from the saved scenes.  python film.py [frame numbers to only save as pictures]"""
import json
import subprocess
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import bot
import scenes

W, H, FPS = 1920, 1080, 50
INK, SOFT, RED, BG = (28, 28, 30), (95, 95, 100), (196, 44, 28), (219, 219, 217)
#        scene, title, play speed, camera (azimuth, elevation, distance, height), what it follows
SHOTS = [("walk", "Walking forward", 1, (158, -22, .92, .045)), ("turn", "Turning on the spot", 1, (180, -30, .86, .045)),
         ("edge", "Stepping up a 5 mm edge", 1, (160, -20, .92, .045)), ("body", "Moving the body, feet on the floor", 1, (168, -14, .84, .055))]
SAY = [(.3, "Rise up"), (1.8, "Crouch"), (3.7, "Look up"), (5.4, "Lean"), (8.1, "Stand")]


def font(s, bold=True): return ImageFont.truetype("/System/Library/Fonts/HelveticaNeue.ttc", s, index=1 if bold else 0)


def text(g, xy, t, f, fill, anchor="mm"): g.text(xy, t, font=f, fill=fill, anchor=anchor)


def tilt(q, a, t):
    w, x, y, z = q[a + 3:a + 7]
    if 3.7 <= t < 5.4: return f"nose up {np.degrees(-np.arcsin(2 * (w * y - z * x))):.0f}°".replace("-", "")
    if 5.4 <= t < 8.1: return f"lean {abs(np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))):.0f}°"


def frames(name, title, fast, cam_, only=None):
    z = np.load(bot.HERE / f"scene-{name}.npz"); Q = z["Q"]; logs = z["a"], z["b"]; m, d, B = scenes.scene(scenes.BOARD if name == "edge" else 0, 90.0, looks=True)
    r = mujoco.Renderer(m, H, W); c = mujoco.MjvCamera(); c.azimuth, c.elevation, c.distance = cam_[:3]
    x = (logs[0][:, 0] + logs[1][:, 0]) / 2000; k = np.exp(-np.arange(-60, 61) ** 2 / 800.); x = np.convolve(np.pad(x, 60, "edge"), k / k.sum(), "valid")
    for i in range(0, len(Q), fast):
        if only is not None and i // fast not in only: continue
        d.qpos[:] = Q[i]; mujoco.mj_forward(m, d); c.lookat[:] = [x[i], 0, cam_[3]]; r.update_scene(d, c); r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 1
        im = Image.fromarray(r.render()); g = ImageDraw.Draw(im); t = i * .02
        g.rectangle((0, 0, W, 208), fill=(246, 246, 244)); text(g, (W / 2, 62), title, font(62), INK)
        text(g, (W * .25, 150), "12 motors (our plan)", font(46), INK); text(g, (W * .75, 150), "16 motors (concept)", font(46), INK)
        g.line((W / 2, 118, W / 2, 184), fill=(190, 190, 188), width=3)
        sub = [""] * 2
        if name == "walk": sub = [f"{L[i, 0] - L[0, 0]:.0f} mm" for L in logs]
        if name == "turn": sub = [f"{abs(L[i, 2] - L[0, 2]):.0f}°" for L in logs]
        if name == "body": sub = [tilt(Q[i], a, t) or f"body {L[i, 4] - L[0, 4]:+.0f} mm".replace("-", "−").replace("−0 ", "0 ").replace("+0 ", "0 ") for a, L in zip((0, m.jnt_qposadr[m.joint("m16_root").id]), logs)]
        for j, s in enumerate(sub):
            if s: q = W * (.25 + .5 * j); w = font(44).getlength(s) / 2 + 26; g.rounded_rectangle((q - w, 928, q + w, 996), 18, fill=(246, 246, 244)); text(g, (q, 962), s, font(44), RED)
        if name == "body": say = [s for a, s in SAY if t >= a]; say and text(g, (W / 2, 962), say[-1], font(50), INK)
        g.rectangle((0, 1024, W, H), fill=(246, 246, 244))
        text(g, (W / 2, 1052), "Physics simulation, real parts and weights. Nothing is built or measured yet." + (f"   Shown {fast}x faster." if fast > 1 else ""), font(27, False), SOFT)
        yield im


def card():
    T = json.loads((bot.HERE / "card.json").read_text()); im = Image.new("RGB", (W, H), (246, 246, 244)); g = ImageDraw.Draw(im)
    text(g, (W / 2, 80), T["title"], font(62), INK); text(g, (1130, 175), "12 motors", font(46), INK); text(g, (1560, 175), "16 motors", font(46), INK)
    for i, (a, b, c, win) in enumerate(T["rows"]):
        y = 252 + i * 73; g.line((190, y - 37, 1740, y - 37), fill=(215, 215, 212), width=2); text(g, (200, y), a, font(40, False), INK, "lm")
        for x, s, me in ((1130, b, 1), (1560, c, 2)): text(g, (x, y), s, font(42, win == me), RED if win == me else INK)
    text(g, (W / 2, 985), T["verdict"], font(44), INK); text(g, (W / 2, 1045), T["foot"], font(27, False), SOFT)
    return im


if __name__ == "__main__":
    if len(sys.argv) > 1:
        name, only = sys.argv[1], [int(v) for v in sys.argv[2:]]
        if name == "card": card().save("frame-card.png"); sys.exit()
        for j, im in zip(only, frames(*next(s for s in SHOTS if s[0] == name), only=only)): im.save(f"frame-{name}-{j}.png")
        sys.exit()
    out = bot.HERE / "tiny-snappy-12-vs-16-motors.mp4"
    ff = subprocess.Popen(["/opt/homebrew/bin/ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-profile:v", "high", "-level", "4.2", "-crf", "20", "-preset", "medium", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)], stdin=subprocess.PIPE)
    n = 0
    for s in SHOTS:
        for im in frames(*s): ff.stdin.write(im.tobytes()); n += 1
    e = card().tobytes()
    for _ in range(int(6.5 * FPS)): ff.stdin.write(e); n += 1
    ff.stdin.close(); print("ffmpeg", ff.wait(), n / FPS, "seconds")
