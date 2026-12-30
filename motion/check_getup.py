"""Does the recorded get-up (from lying on its back) still work with no feedback, over a spread of robots and floors?
And the walk and the jump, for comparison.   .venv/bin/python motion/check_getup.py"""
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from check_sim import run, small_model  # noqa: E402
from config import JOINTS, MASS_KG, SCALE, SERVO_SPEED, SERVO_STALL_NM, TIME_SCALE  # noqa: E402

rng = np.random.default_rng(0)
g = np.load(HERE / "raw/getup.npz")
lim = np.radians([json.loads((HERE / "data/report.json").read_text())["joints"][j]["servo_reaches_deg"] for j in JOINTS])
n = int(sys.argv[1]) if len(sys.argv) > 1 else 24
right = walked = jumped = danced = 0
for w in range(n):
    m = small_model(mass=MASS_KG * rng.uniform(0.85, 1.2), stall=SERVO_STALL_NM * rng.uniform(0.7, 1.15))
    m.geom_friction[:, 0] = rng.uniform(0.5, 1.0)
    d = mujoco.MjData(m)
    adr, act = [m.jnt_qposadr[m.joint(j).id] for j in JOINTS], [m.actuator(j).id for j in JOINTS]
    q = np.clip(g["q"], lim[:, 0], lim[:, 1]) + rng.normal(0, np.radians(2), 22)      # trims a couple of degrees out
    T = len(q) * 0.02 * TIME_SCALE
    d.qpos[2], d.qpos[3:7] = g["base"][0, 2] * SCALE + 0.02, g["base"][0, 3:7]
    d.qpos[adr] = d.ctrl[act] = out = q[0].copy()
    mujoco.mj_step(m, d, 300)
    for k in range(int((T + 1) / 0.02)):
        want = np.array([np.interp(k * 0.02 / T * (len(q) - 1), np.arange(len(q)), q[:, j]) for j in range(22)])
        out = out + np.clip(want - out, -SERVO_SPEED * 0.02, SERVO_SPEED * 0.02)
        d.ctrl[act] = out
        mujoco.mj_step(m, d, round(0.02 / m.opt.timestep))
    right += 1 - 2 * (d.qpos[4] ** 2 + d.qpos[5] ** 2) > 0.9
    o = run(m, ["stand", "forward:6"])[2]
    walked += o[:, 3].min() > 0.7 and np.linalg.norm(o[-1, :2]) > 0.2
    danced += run(m, ["stand", "dance:4", "up_forward:4", "stand"])[2][:, 3].min() > 0.7
    jumped += run(m, ["stand", "jump"])[2][:, 3].min() > 0.7
print(f"of {n} varied robots: got up from its back {right}, walked 6 s {walked}, raised its claws, danced, "
      f"marched and came down {danced}, jumped and landed upright {jumped}")
