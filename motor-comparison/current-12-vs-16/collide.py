"""Do any parts of the robot cross each other on the way? Real meshes, every 0.1 s of a tuned move. python collide.py"""
import json
import sys

import mujoco
import numpy as np
import trimesh

import bot

_c = {}


def crossing(n, poses, deep=.6):
    if n not in _c:
        P, J = bot.load(n); a, b, c = bot.robot_xml(n); m = mujoco.MjModel.from_xml_string(f'<mujoco><compiler angle="radian"/>{bot.HEAD}<asset>{a}</asset><worldbody>{b}</worldbody><actuator>{c}</actuator></mujoco>')
        o = {}; B = bot.Bot(n, m=m, d=mujoco.MjData(m), stall=.17, trim=np.zeros(16)); B.d.qpos[:7] = [0, 0, 0, 1, 0, 0, 0]; B.d.qpos[B.q] = np.radians(bot.STAND[:n] * bot.SIGN[:n]); mujoco.mj_kinematics(m, B.d)
        M = trimesh.collision.CollisionManager()
        for p, (v, t, g, col) in P.items():
            if p.endswith("horn") or p.startswith(("horn", "eye")): continue
            L = m.body(bot.link_of(p, n)).id; o[p] = L; M.add_object(p, trimesh.Trimesh((v / 1000 - B.d.xpos[L]) @ B.d.xmat[L].reshape(3, 3) * 1000, t, process=False))
        near = {(a, b) for a in range(m.nbody) for b in range(m.nbody) if m.body_parentid[a] == b or m.body_parentid[b] == a}
        _c[n] = B, M, o, near, set()
        _c[n] = B, M, o, near, set(crossing(n, [bot.STAND]))      # pairs that already touch in the CAD pose (screws, seats) are not news
    B, M, o, near, known = _c[n]; bad = {}
    for q in poses:
        B.d.qpos[B.q] = np.radians(q[:B.N] * bot.SIGN[:B.N]); mujoco.mj_kinematics(B.m, B.d)
        for p, L in o.items():
            T = np.eye(4); T[:3, :3] = B.d.xmat[L].reshape(3, 3); T[:3, 3] = B.d.xpos[L] * 1000; M.set_transform(p, T)
        hit, data = M.in_collision_internal(return_data=True)
        for c in data:
            a, b = sorted(c.names)
            if o[a] != o[b] and (a, b) not in known and c.depth > deep: bad[a, b] = max(bad.get((a, b), 0), round(float(c.depth), 1))
    return bad


def walked(n, p, w, secs):
    b = bot.Bot(n); b.out = bot.middle(p); out = []
    for i in range(round(secs / .02)):
        bot.step(b, p, w)
        if i % 5 == 0: out.append(b.out.copy())
    return out


if __name__ == "__main__":
    for kind, w in (("walk", 1), ("turn", 3), ("turn", 4), ("step", 1)):
        for n in (12, 16):
            try: p = np.array(json.loads((bot.HERE / f"walks-{n}-{kind}.json").read_text())["p"])
            except FileNotFoundError: continue
            print(n, kind, w, crossing(n, walked(n, p, w, 1 + 2 / p[0])))
