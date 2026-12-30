"""What a claw can hold and lift: gravity load on each arm joint with the arm straight out, against the servo's strength."""
import mujoco, numpy as np
from model import IX, build, SERVO_STALL_NM
m = build(); d = mujoco.MjData(m)
print("stall N m", SERVO_STALL_NM)
arm = ["LF_J0", "LF_J1", "LF_J2", "LF_J3"]
best = None
for l in range(-200, -19, 5):                       # straightest forward-pointing level pose: search lift with elbow and wrist near straight
    for e in range(-80, 66, 10):
        for w in range(-100, 51, 10):
            d.qpos[:] = 0; d.qpos[2] = .3; d.qpos[3] = 1
            for j, a in zip(arm, (-50, l, e, w)):
                d.qpos[m.jnt_qposadr[m.joint(j + "_joint").id]] = np.radians(a)
            mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
            f = m.body("LF_finger_link").id
            tip = d.xpos[f] + d.xmat[f].reshape(3, 3) @ [0, .030, 0]
            s = d.xpos[m.body("LF_upper_arm_link").id]
            r = np.linalg.norm((tip - s)[:2])
            if abs(tip[2] - s[2]) < .02 and (best is None or r > best[0]):
                best = (r, (l, e, w), tip.copy())
r, pose, tip = best
d.qpos[:] = 0; d.qpos[2] = .3; d.qpos[3] = 1
for j, a in zip(arm, (-50, *pose)): d.qpos[m.jnt_qposadr[m.joint(j + "_joint").id]] = np.radians(a)
d.qvel[:] = 0; mujoco.mj_forward(m, d)
J = np.zeros((3, m.nv)); mujoco.mj_jac(m, d, J, None, tip, m.body("LF_palm_link").id)
print("reach mm", round(r * 1000), "pose", pose)
lim = {}
for j in arm:
    k = m.jnt_dofadr[m.joint(j + "_joint").id]
    own, per = d.qfrc_bias[k], J[2, k] * 9.81
    lim[j] = [((x * SERVO_STALL_NM - abs(own)) / abs(per) * 1000 if abs(per) > 1e-4 else 9999) for x in (.4, .75)]
    print(j, "own weight N m", round(own, 4), "per 100 g", round(per * .1, 4), "payload g at 40 % / 75 % of stall", [round(x) for x in lim[j]])
arm_g = .045                                         # pinch at the finger's middle to tip, 30-45 mm from its pivot
for share in (.4, .75):
    F = share * SERVO_STALL_NM / .040
    print(f"pinch at {share:.0%}: {F:.1f} N; holds by friction 0.4 on two sides: {2 * .4 * F / 9.81 * 1000:.0f} g")
