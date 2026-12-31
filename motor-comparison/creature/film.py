"""Draws act.npz.  ../../.venv/bin/python film.py sheet [seconds ...] | film PART OF_HOW_MANY   (make.sh does all of it)"""
import subprocess
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import act

W, H, FPS = 1920, 1080, 50
# w, h, dx, dy, lid, tilt, cheek, light: as in the eye screen's program (eye-shape.h)
LOOK = dict(default=(5.8, 11.7, 0, 0, 0, 0, 0, 1), happy=(7.5, 10.5, 0, 0, 0, 0, 6, 1), sad=(5.8, 10.5, 0, 1.2, 1.5, -2.2, 0, .8), angry=(6.4, 11, 0, .5, 2.5, 2.6, 0, 1), surprised=(7.6, 15, 0, 0, 0, 0, 0, 1),
            sleepy=(6.4, 2.6, 0, 2.5, 0, 0, 0, .55), focus=(5.8, 7.5, 0, 0, 0, 0, 0, 1), asleep=(6.4, 1.5, 0, 2.5, 0, 0, 0, .35), love=(11, 11, 0, 0, 0, 0, 0, 1))
TW, TH, DOT = 1088, 456, 16.
yy, xx = np.mgrid[:TH, :TW]; X, Y = (xx + .5 - TW / 2) / DOT, (yy + .5 - TH / 2) / DOT


def face(now, heart, smile):
    w, h, dx, dy, lid, tilt, cheek, light = now; best = np.zeros((TH, TW))
    for o in (-1, 1):
        x, y = X - o * 21.5 - dx, Y - dy
        if smile: d = np.maximum(np.hypot(x, y - 1.5) - 6, 5.1 - np.hypot(x, y - 4.4))          # a curved, smiling eye
        elif heart: u = abs(x) / (w / 2); r = -y / (h / 2) + .1 - .62 * np.sqrt(np.minimum(u, 1)); d = (np.sqrt(u * u + r * r * 1.5) - .95) * w / 2
        else:
            r = min(.8, min(w, h) / 2); qx, qy = abs(x) - w / 2 + r, abs(y) - h / 2 + r; d = np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)) + np.minimum(np.maximum(qx, qy), 0) - r
            if lid > .05 or abs(tilt) > .05: d = np.maximum(d, -h / 2 + lid + tilt * (-x * o / (w / 2)) - y)
            if cheek > .1: d = np.maximum(d, w * .75 - np.hypot(x, y - h / 2 - w * .75 + cheek))
        best = np.maximum(best, np.clip(.5 - d * DOT, 0, 1) + .22 * np.exp(-np.maximum(d, 0) / 1.1))
    a = np.clip(best, 0, 1)[..., None] * light
    return (np.array([5, 6, 9]) * (1 - a) + np.array([98, 236, 250]) * a).astype(np.uint8)


def smooth(x, s):
    n = int(4 * s); k = np.exp(-np.arange(-n, n + 1) ** 2 / (2 * s * s)); return np.convolve(np.pad(x, n, "edge"), k / k.sum(), "valid")


def main():
    z = np.load(act.HERE / "act.npz"); Q = z["q"]; n = len(Q); t = np.arange(n) * act.DT; note = lambda s, i=0: z["when"][z["what"] == s][i]
    s = act.Show(); m = s.r.m; d = mujoco.MjData(m)
    for g in range(m.ngeom):
        if m.geom(g).name in ("eye_l", "eye_r", "window"): m.geom_rgba[g, 3] = 0
    tex = m.texture("face").id; adr = m.tex_adr[tex]; r = mujoco.Renderer(m, H, W); r._gl_context.make_current()
    # the camera: azimuth, elevation, distance, height, how much it looks at the ball. Cuts at the moments in between
    cuts = [0, note("eek") - .02, note("oo") - .55, note("whee") - .02, note("song") - .02, note("hm", 1) + .35, 1e9]
    views = [((206, -13, .60, .05, .3), (200, -10, .50, .055, .2)), ((156, -12, .66, .06, .3), (162, -12, .60, .06, .3)), ((118, -10, .58, .055, .45), (124, -10, .58, .055, .35)),
             ((146, -13, .74, .055, .35), (138, -12, .70, .055, .35)), ((166, -10, .56, .065, .15), (174, -9, .54, .065, .12)), ((188, -8, .58, .062, .16), (186, -7, .50, .068, .1))]
    bx, by = smooth(Q[:, 0], 14), smooth(Q[:, 1], 14); near = np.hypot(Q[:, s.bq] - Q[:, 0], Q[:, s.bq + 1] - Q[:, 1]) < .75
    gx, gy = smooth(np.where(near, Q[:, s.bq], Q[:, 0]), 18), smooth(np.where(near, Q[:, s.bq + 1], Q[:, 1]), 18)
    now = np.array(LOOK["asleep"], float); looks = []
    for i in range(n):
        name = act.MOODS[z["mood"][i]]; to = np.array(LOOK[name], float); to[2] += z["look"][i]; to[3] += z["down"][i]
        if z["blink"][i]: to[1] = 1.4; to[4:7] = 0
        now = now + (to - now) * (1 - np.exp(-20 / (28 if z["blink"][i] or name == "surprised" else 65))); looks.append((now.copy(), name == "love", name == "happy" and not z["blink"][i]))
    font = ImageFont.truetype("/System/Library/Fonts/HelveticaNeue.ttc", 26, index=0); c = mujoco.MjvCamera()

    def draw(i):
        v = next(k for k in range(6) if cuts[k] <= t[i] < cuts[k + 1]); a, b = views[v]; e = min(cuts[v + 1], t[-1]); u = (t[i] - cuts[v]) / max(e - cuts[v], .1); az, el, di, h, w = [p + (q - p) * act.ease(u) for p, q in zip(a, b)]
        at = np.array([bx[i] * (1 - w) + gx[i] * w, by[i] * (1 - w) + gy[i] * w, h]); m.light_pos[0] = at - m.light_dir[0] * 1.2; d.qpos[:] = Q[i]; mujoco.mj_forward(m, d); f = face(*looks[i]); m.tex_data[adr:adr + f.size] = f.ravel(); mujoco.mjr_uploadTexture(m, r._mjr_context, tex)
        c.azimuth, c.elevation, c.distance = az, el, di; c.lookat[:] = at
        r.update_scene(d, c); r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 1; r.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = 0
        im = Image.fromarray(r.render()); g = ImageDraw.Draw(im); g.text((W - 36, H - 30), "Tiny Snappy, physics simulation", font=font, fill=(90, 74, 58), anchor="rs")
        k = min(t[i] / .6, (t[-1] - t[i]) / .7, 1); return im if k >= 1 else Image.blend(Image.new("RGB", (W, H), (20, 16, 13)), im, max(k, 0))
    if sys.argv[1] == "sheet":
        pick = [float(x) for x in sys.argv[2:]] or list(np.linspace(.8, t[-1] - .8, 20)); sheet = Image.new("RGB", (4 * 480, (len(pick) + 3) // 4 * 270))
        for j, p in enumerate(pick):
            im = draw(int(p / act.DT)).resize((480, 270), Image.LANCZOS); ImageDraw.Draw(im).text((8, 6), f"{p:.1f}", font=font, fill=(0, 0, 0)); sheet.paste(im, (j % 4 * 480, j // 4 * 270))
        sheet.save(act.HERE / "sheet.png"); return
    ff = subprocess.Popen(["/opt/homebrew/bin/ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-crf", "18", "-preset", "medium", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(act.HERE / f"part{sys.argv[2]}.mp4")], stdin=subprocess.PIPE)
    k, of = int(sys.argv[2]), int(sys.argv[3])
    for i in range(n * k // of, n * (k + 1) // of): ff.stdin.write(draw(i).tobytes())
    ff.stdin.close(); print("ffmpeg", ff.wait(), n / FPS, "s")


if __name__ == "__main__": main()
