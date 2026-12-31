"""Standing still, and sitting down with the motors off, with springs of different strength in the four lifts.  Also the direction check of the balance feedback."""
import mujoco
import numpy as np

import fast
import sprint
from fast import bot


def stand(spring=None, off=False, lift=None):
    m, stall, trim = bot.model(12, 0); d = mujoco.MjData(m); b = bot.Bot(12, m=m, d=d, stall=stall, trim=np.zeros(16)); q = bot.STAND.copy(); q[8:10] = -168
    if lift is not None: q[4:8] = lift
    b.place(q); h0 = b.pose()[4]; m.jnt_stiffness[:] = 0
    if spring:
        for i, l in enumerate(bot.LEGS): j = m.joint(f"leg_{l}.lift").id; m.jnt_stiffness[j] = spring[i // 2] / 1000 * 57.296; m.qpos_spring[m.jnt_qposadr[j]] = np.radians(spring[2 + i // 2])
    b.command(q)
    if off: m.actuator_gainprm[:, 0] = 0; m.actuator_biasprm[:, 1] = 0; m.dof_frictionloss[6:] = .02      # unpowered gears hold a little: assumed 0.02 N m
    A = []
    for i in range(1500):
        mujoco.mj_step(m, d)
        if i > 900: a, t = b.amps(); A.append([a, *t[4:8]])
    m.jnt_stiffness[:] = 0; m.dof_frictionloss[6:] = .008; A = np.mean(A, 0); return A[0], A[1:], b.pose()[4] - h0, np.degrees(d.qpos[b.q[4:8]])


if __name__ == "__main__":
    for lift in (28, 45, 55):
        for s in (None, (.3, .3, -20, -20), (.6, .6, -20, -20), (1, 1, -20, -20)):
            a, t, h, _ = stand(s, lift=lift); print(f"stand, lift {lift}, spring {s}: {a:.2f} A, lift motors {(t * 100).round()} % of stall")
    for s in (None, (.15, .15, -20, -20), (.3, .3, -20, -20), (.45, .45, -20, -20), (.6, .6, -20, -20), (1, 1, -20, -20)):
        _, _, h, q = stand(s, True, 34); print(f"motors off, spring {s}: body moves {h:+.0f} mm, lifts end at {q.round()}")
    m, stall, trim = bot.model(12, 0); d = mujoco.MjData(m); b = bot.Bot(12, m=m, d=d, stall=stall, trim=np.zeros(16)); q = bot.STAND.copy(); q[4], q[6] = 48, 48; b.place(q)
    for _ in range(300): mujoco.mj_step(m, d)
    t = sprint.tilts(d); print("left legs lifted: roll", t[0].round(1), "-> left should get a negative (push down) number:", np.sign(1 * t[0])); q = bot.STAND.copy(); q[4:6] = 48; b.place(q)
    for _ in range(300): mujoco.mj_step(m, d)
    print("front legs lifted: pitch", sprint.tilts(d)[1].round(1), "-> front correction", np.sign(-sprint.tilts(d)[1]))
