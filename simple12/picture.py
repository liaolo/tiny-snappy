"""Draws the 18-servo model's parts at three fixed knee angles, in the standing pose, claws lowered and raised -> knees.png"""
from PIL import Image, ImageDraw, ImageFont

from robot12 import *

W, H = 760, 560
tiles = []
for arm in (-64, -165):
    for knee, lift in ((-110, 5), (-125, 12), (-141, 25)):
        lock = dict(saved18.FIXED) | {"LF_J0": ARM_TURN, "RF_J0": -ARM_TURN} | {f"{l}_J2": knee * (1 if l[0] == "L" else -1) for l in LEGS}
        m = model.build({j: np.radians(a) for j, a in lock.items()}, looks=True, size=(W, H))
        d = mujoco.MjData(m)
        q = dict(zip(JOINTS, SIGN * np.array([-20, -20, 14, 14] + [lift] * 4 + [arm] * 2 + [0, 0])))
        for j, a in q.items():
            d.qpos[m.jnt_qposadr[m.joint(j + "_joint").id]] = np.radians(a)
        d.qpos[:7] = [0, 0, 0.3, 1, 0, 0, 0]
        mujoco.mj_forward(m, d)
        d.qpos[2] -= d.geom("LM_foot").xpos[2] - 0.0065
        mujoco.mj_forward(m, d)
        cam = mujoco.MjvCamera()
        cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = [0.03, 0, 0.05], 0.55, 215, -14
        opt = mujoco.MjvOption()
        opt.geomgroup[3] = 0
        with mujoco.Renderer(m, H, W) as r:
            r.update_scene(d, cam, opt)
            im = Image.fromarray(r.render())
        ImageDraw.Draw(im).text((20, 16), f"knee bent {-knee} degrees, claws {'down' if arm > -100 else 'up'}", fill="black", font=ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", 28))
        tiles.append(im)
sheet = Image.new("RGB", (3 * W, 2 * H))
for i, t in enumerate(tiles):
    sheet.paste(t, (i % 3 * W, i // 3 * H))
sheet.save(HERE / "knees.png")
