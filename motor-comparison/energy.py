"""What walking, standing, sitting down and getting up cost, and whether servos-off rests are safe.  ../.venv/bin/python energy.py"""
import multiprocessing as mp
import os

import mujoco
import numpy as np

from climb import robot, begin, adr, free, build, SERVO_STALL_NM
from model import IX, SERVO_NOLOAD
from sim import ELECTRONICS_A, IDLE_A, NOLOAD_A, STALL_A, play


def amps(m, d, stall, dof):
    t = np.abs(d.actuator_force) / stall
    return (IDLE_A + STALL_A * t + NOLOAD_A * np.minimum(np.abs(d.qvel[dof]) / SERVO_NOLOAD, 1)).sum()


def run(a):
    """q: orders; off: tick ranges with the servos off. Returns servo amps per tick, x, tilt."""
    q, k, off, stagger = a
    kg, strength, grip, trim = robot(k)
    stall = SERVO_STALL_NM * strength
    m = build(mass=kg, stall=stall, grip=grip)
    d = mujoco.MjData(m)
    use = [IX[j] for j in free(m)]
    dof = [m.jnt_dofadr[m.joint(j + "_joint").id] for j in free(m)]
    q = q[:, use] + trim[use]
    begin(m, d, q[0])
    gain, bias, lim = m.actuator_gainprm.copy(), m.actuator_biasprm.copy(), m.actuator_forcerange.copy()
    damp, fric = m.dof_damping.copy(), m.dof_frictionloss.copy()
    n = round(.02 / m.opt.timestep)
    A, X, U, V = [], [], [], []
    was_off = False
    for i, row in enumerate(q):
        o = next(((s, e) for s, e in off if s <= i < e), None)
        if o:                                          # unpowered: the gears still drag, about 4 % of the stall torque
            m.actuator_gainprm[:], m.actuator_biasprm[:] = 0, 0
            m.dof_frictionloss[dof] = .04 * stall
        else:
            woke = max([e for s, e in off if e <= i], default=None)
            for j in range(m.nu):                      # one more servo every 70 ms after waking
                on = woke is None or (i - woke) * 20 >= stagger * use[j]
                m.actuator_gainprm[j], m.actuator_biasprm[j] = (gain[j], bias[j]) if on else (0, 0)
                m.dof_frictionloss[dof[j]] = fric[dof[j]] if on else .04 * stall
        d.ctrl[:] = row
        s = 0
        for _ in range(n):
            mujoco.mj_step(m, d)
            s += 0 if o else amps(m, d, stall, dof) / n
        w, x, y, z = d.qpos[3:7]
        A.append(s), X.append(d.qpos[:3].copy()), U.append(1 - 2 * (x * x + y * y)), V.append(np.abs(d.qvel[3:6]).max())
    return np.array(A), np.array(X), np.array(U), np.array(V)


if __name__ == "__main__":
    P = mp.get_context("spawn").Pool(16)
    print("pace  mm/s  servo A  joules a metre (5 V side, servos only / with 0.25 A of electronics), 6 robots")
    for sp in (.4, .5, .6, .7, .85, 1.0):
        os.environ["SPEED"] = str(sp)
        q, _, who = play(["stand", "forward:16"])
        w = np.nonzero(np.array(who) == "forward")[0][75:]
        R = P.map(run, [(q, k, [], 0) for k in range(6)])
        v = np.mean([np.linalg.norm(x[w[-1], :2] - x[w[0], :2]) / (len(w) * .02) for _, x, _, _ in R])
        a = np.mean([a[w].mean() for a, *_ in R])
        print(f"{sp:4}  {v*1000:4.0f}  {a:5.2f}   {5*a/v:5.0f} / {5*(a+.25)/v:5.0f}   lowest upright {min(u.min() for *_, u, _ in R):.2f}", flush=True)
    os.environ["SPEED"] = "0.7"
    q, pl, who = play(["stand", "stand:6", "sit", "sit:3", "stand", "stand:3"])
    who = np.array(who)
    seg = np.nonzero(np.diff(np.r_[-1, [["stand", "sit"].index(x) for x in who]]))[0]
    print("segments start at tick", seg, "of", len(q))
    b, c = seg[1], seg[2]                              # begins to sit; begins to stand
    down = b + np.nonzero(pl[b:c] < 0)[0]
    settled = down[down > b + 10][0]
    offs = [(settled + 75, c)]                         # 1.5 s after sitting: off, until it is asked to stand
    wake = 22 * 4                                      # ticks until every servo is on; only then the movement begins
    q2 = np.vstack([q[:c], np.repeat(q[c - 1:c], 100 + wake, 0), q[c:]])
    offs = [(settled + 75, c + 100)]
    R = P.map(run, [(q2, k, offs, 70) for k in range(24)])
    A = np.mean([r[0] for r in R], 0)
    stand = np.mean(A[b - 150:b])
    sit_as, rise_as = A[b:settled + 75].sum() * .02, A[c + 100:c + 100 + wake + 190].sum() * .02
    print(f"standing still {stand:.2f} A; sitting down until off {sit_as:.1f} A s; waking and getting up {rise_as:.1f} A s; so a rest longer than {(sit_as + rise_as) / stand:.1f} s is better sat out")
    print(f"sit, off, wake, stand: {sum(r[2].min() > .9 for r in R)}/24 stay level (lowest {min(r[2].min() for r in R):.3f}); fastest body turn {max(r[3][b:].max() for r in R):.1f} rad/s; "
          f"body drops {1000*max(r[1][settled + 74, 2] - r[1][c + 99, 2] for r in R):.1f} mm when off; first 2 s awake moves it {1000*max(np.linalg.norm(r[1][c+100+wake] - r[1][c+99]) for r in R):.1f} mm")
