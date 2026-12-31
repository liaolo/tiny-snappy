"""Plays the four scenes with both robots on one floor and saves every joint. Nothing is animated: motors push, the physics does the rest."""
import json

import mujoco
import numpy as np

import body
import bot

Y = .175                                             # the 12-motor robot at -Y, the other at +Y; seen from the front that is left and right
BOARD = 5
PICT = '''<visual><global offwidth="1920" offheight="1080" fovy="30"/><quality shadowsize="8192" offsamples="8"/><headlight ambient=".46 .46 .46" diffuse=".34 .34 .34" specular=".05 .05 .05"/><map znear=".02" zfar="30"/></visual>'''
TILE = '<texture name="t" type="2d" builtin="checker" rgb1=".86 .86 .84" rgb2=".79 .79 .77" width="256" height="256"/><material name="t" texture="t" texrepeat="10 10" texuniform="true" reflectance="0"/><texture type="skybox" builtin="flat" rgb1=".86 .86 .85" rgb2=".86 .86 .85" width="32" height="32"/>'


def scene(edge=0, at=100.0, looks=False):
    A = [bot.robot_xml(n, f"m{n}_", (-Y if n == 12 else Y), looks) for n in (12, 16)]
    light = '<light pos=".8 -.7 1.8" dir="-.4 .35 -.9" diffuse=".6 .6 .6" specular=".1 .1 .1" castshadow="true"/>' if looks else ""
    floor = '<geom name="floor" type="plane" size="9 9 .1" contype="0" conaffinity="1"' + (' material="t"/>' if looks else "/>")
    m = mujoco.MjModel.from_xml_string(f'<mujoco><compiler angle="radian"/>{PICT if looks else ""}{bot.HEAD}<asset>{TILE if looks else ""}{A[0][0]}{A[1][0]}</asset><worldbody>{light}{floor}{bot.edge_xml(edge, at, 0, .6, ".45 .60 .72 1")}{A[0][1]}{A[1][1]}</worldbody><actuator>{A[0][2]}{A[1][2]}</actuator></mujoco>')
    s = bot.STALL_NM; m.actuator_gainprm[:, 0], m.actuator_biasprm[:, 1], m.actuator_forcerange[:] = s / .09, -s / .09, [-s, s]; m.geom_friction[:, 0] = .8
    m.dof_damping[:] = s / bot.NOLOAD
    for n in (12, 16): a = m.jnt_dofadr[m.joint(f"m{n}_root").id]; m.dof_damping[a:a + 6] = 0; m.dof_frictionloss[a:a + 6] = 0; m.dof_armature[a:a + 6] = 0
    d = mujoco.MjData(m); return m, d, {n: bot.Bot(n, m=m, d=d, pre=f"m{n}_", stall=s, trim=np.zeros(16)) for n in (12, 16)}


def gait(n, kind): return np.array(json.loads((bot.HERE / f"walks-{n}-{kind}.json").read_text())["p"])


KEYS = [(0, (0, 0, 0, 0, 0)), (.3, (0, 0, 0, 0, 0)), (1.3, (22, 0, 0, 0, 0)), (1.8, (22, 0, 0, 0, 0)), (3.4, (-13, 0, 0, 0, 0)), (3.7, (-13, 0, 0, 0, 0)), (4.9, (8, 10, 0, 0, 0)), (5.4, (8, 10, 0, 0, 0)),
        (6.3, (10, 0, 8, 0, 0)), (6.6, (10, 0, 8, 0, 0)), (7.8, (10, 0, -8, 0, 0)), (8.1, (10, 0, -8, 0, 0)), (8.8, (0, 0, 0, 0, 0)), (9.0, (0, 0, 0, 0, 0))]


def body_orders(n):
    ts, out, q = np.arange(0, 9, .02), [], None; K = np.array([k for _, k in KEYS], float)
    if n == 12: K[(K[:, 1] != 0) | (K[:, 2] != 0), 0] = -8      # it cannot rise, so it looks up and leans from a lower body, which it can do
    T = np.array([t for t, _ in KEYS])
    for t in ts:
        i = min(np.searchsorted(T, t, "right") - 1, len(T) - 2); u = np.clip((t - T[i]) / (T[i + 1] - T[i]), 0, 1); u = u * u * (3 - 2 * u)
        if i % 2 == 0 and out and np.allclose(K[i], K[i + 1]): out.append(q); continue
        q, *_ = body.angles(n, K[i] + (K[i + 1] - K[i]) * u, q); q = q.copy(); q[8:10] = -165; q[10:12] = 0; out.append(q.copy())
    return out


def play(name, secs):
    kind = dict(walk="walk", turn="turn", edge="step").get(name); m, d, B = scene(BOARD if name == "edge" else 0, 90.0)
    G = {n: gait(n, kind) if kind else None for n in B}; orders = {n: body_orders(n) for n in B} if not kind else None
    for n, b in B.items(): b.place(bot.middle(G[n]) if kind else orders[n][0], 0, -Y if n == 12 else Y)
    for n, b in B.items(): b.command(b.out)
    for _ in range(200): mujoco.mj_step(m, d)
    Q, log, spin = [], {n: [] for n in B}, {n: [0.0, B[n].pose()[2]] for n in B}
    for i in range(round(secs / .02)):
        for n, b in B.items():
            if kind:
                h = b.pose()[2]; spin[n][0] += (h - spin[n][1] + 180) % 360 - 180; spin[n][1] = h
                bot.step(b, G[n], 3 if name == "turn" else 1, 0.0 if name == "turn" else float(np.clip(-spin[n][0] * .12, -.9, .9)))
            else: bot.limit(b, orders[n][min(i, len(orders[n]) - 1)])
        Q.append(d.qpos.copy()); a = {n: 0 for n in B}
        for _ in range(10):
            mujoco.mj_step(m, d)
            for n in B: a[n] += B[n].amps()[0] / 10
        for n, b in B.items(): x, y, h, up, z = b.pose(); log[n].append((x, y, spin[n][0], up, z, a[n]))
    return np.array(Q), {n: np.array(v) for n, v in log.items()}


if __name__ == "__main__":
    import sys
    for name, secs in (("walk", 6.5), ("turn", 6.5), ("edge", 7.5), ("body", 9)):
        if len(sys.argv) > 1 and name not in sys.argv[1:]: continue
        Q, L = play(name, secs); np.savez_compressed(bot.HERE / f"scene-{name}.npz", Q=Q, a=L[12], b=L[16])
        for n in L: print(name, n, "end x %.0f y %.0f turned %.0f upright %.2f height %.0f" % tuple(L[n][-1][:5]), "highest %.2f A" % L[n][:, 5].max(), "height range", L[n][:, 4].min().round(), L[n][:, 4].max().round())
