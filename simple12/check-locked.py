"""Walking test of the locked look (locked-look-2026-12-29), simulation only. Every part's shape, place and printed weight come from design-locked.json;
the physics, the 24 varied robots and the gaits are draft 2's.
   ../.venv/bin/python check-locked.py com | moves [set] | gaps [set] | balance [set] | search MOVE CLEAR AMPS
SCREEN=42 or 28: the screen's grams.  CUT=20: grams taken out of the body, at its own centre of mass.  Sets: old (draft 2's walks), new (gaits-locked.json)."""
import json
import multiprocessing as mp
import os
import sys

os.environ["GEO"] = "draft2"
import draft2
import robot12
from draft2 import *

SCREEN, CUT = float(os.environ.get("SCREEN", 42)), float(os.environ.get("CUT", 0))
SCREEN_A = 0.25                                                       # on top of BOARD_A, 0.5 for the camera board, sound and Wi-Fi
EXTRA_A = BOARD_A + SCREEN_A
WORKERS = 8

# ---- draft 2's model on the locked parts
draft2.DRAFT = json.loads((HERE / "design-locked.json").read_text())
_link = draft2.link_of
draft2.link_of = link_of = lambda n: n[4].upper() + "F_finger_link" if n.endswith(".finger_edge") else _link(n)
draft2.PARTS = PARTS = draft2.parts()
v_, t_, _, c_ = PARTS["screen"]
PARTS["screen"] = (v_, t_, SCREEN, c_)
for j in draft2.DRAFT["joints"]:
    if j["name"] in CADNAME:
        o, a = np.array(j["axis"][0]), np.array(j["axis"][1])
        AXES[JOINTS[CADNAME.index(j["name"])]] = (np.array([MIDDLE_Y - o[1], o[0], o[2]]), np.array([-a[1], a[0], a[2]]), j["value"])
draft2.HOME = HOME = np.array([-27, -27, 25, 25, 28, 28, 28, 28, -72, -72, 0, 0.0])
draft2.FLOOR = FLOOR = ("toe", "limb", "coxa", "yaw_servo", "forearm", "finger", "palm_tip", "finger_tip", "palm_edge", "finger_edge", "plate", "lower_hull", "tail_door")
LO[10:12] = -50                                                       # LO is robot12's own array: middle hips 26 forward at most


def centre(q):
    m, *_ = draft2.robot(com_x=None)
    d = mujoco.MjData(m)
    d.qpos[3] = 1
    for j, a in zip(JOINTS, np.radians(q * SIGN)):
        d.qpos[m.jnt_qposadr[m.joint(j + "_joint").id]] = a
    mujoco.mj_forward(m, d)
    return m.body_mass.sum() * 1000, d.subtree_com[m.body("base_link").id] * 1000, m, d


GRAMS, COM, *_ = centre(HOME)
GRAMS -= CUT


def robot(k=0, com_x=None, com_y=None, grams=None, exact=False):
    return draft2.robot(grams or GRAMS, None, COM[0] if com_x is None else com_x, COM[1] if com_y is None else com_y, k, exact)


def run(q, during, k=0, **kw):
    """As robot12.run, and also what touches the floor, and how far each foot slides while it carries weight."""
    m, stall, trim = robot(k=k, **kw)
    act = [m.actuator(i).name[:5] for i in range(m.nu)]
    order = np.array([JOINTS.index(a) for a in act]); back = np.argsort(order)
    qadr = [m.jnt_qposadr[m.joint(a + "_joint").id] for a in act]
    dof = [m.jnt_dofadr[m.joint(a + "_joint").id] for a in act]
    ctrl = np.radians((q + trim) * SIGN)[:, order]
    d = mujoco.MjData(m)
    d.qpos[:7] = [0, 0, 0.2, 1, 0, 0, 0]
    d.qpos[qadr] = d.ctrl[:] = ctrl[0]
    mujoco.mj_forward(m, d)
    low = 9
    for g in range(m.ngeom):
        if m.geom_contype[g] and m.geom_bodyid[g]:
            i = m.geom_dataid[g]
            v = m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i] + m.mesh_vertnum[i]]
            low = min(low, (d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)[:, 2].min())
    d.qpos[2] -= low - 0.0005
    h = m.opt.timestep
    mujoco.mj_step(m, d, round(0.3 / h))
    n = round(0.02 / h)
    toe = [m.geom(f"leg_{l}_toe").id for l in ("lm", "rm", "lr", "rr")]
    leg = {m.geom_bodyid[t]: i for i, t in enumerate(toe)}
    N = len(q)
    amps, rms, share, up = np.zeros(N), np.zeros((N, 12)), np.zeros((N, 12)), np.zeros(N)
    pose, toes, slide, frames, touch, f6, v6 = np.zeros((N, 4)), np.zeros((N, 4)), np.zeros((N, 4)), np.zeros((N, m.nq)), {}, np.zeros(6), np.zeros(6)
    for r, row in enumerate(ctrl):
        d.ctrl[:] = row
        for _ in range(n):
            mujoco.mj_step(m, d)
            t = np.abs(d.actuator_force) / stall
            amps[r] += (IDLE_A + STALL_A * t + NOLOAD_A * np.minimum(np.abs(d.qvel[dof]) / NOLOAD, 1)).sum() / n
            rms[r] += t * t / n; share[r] += t / n
            done = set()
            for c in range(d.ncon):
                g = max(d.contact[c].geom)
                b = m.geom_bodyid[g]
                if during[r] and g not in toe:
                    touch[m.geom(g).name] = touch.get(m.geom(g).name, 0) + 1
                if g in toe and b not in done:
                    mujoco.mj_contactForce(m, d, c, f6)
                    if f6[0] > 0.1:
                        done.add(b)
                        v = d.cvel[b]                                             # speed of the foot at the point that touches
                        at = v[3:] + np.cross(v[:3], d.contact[c].pos - d.subtree_com[m.body_rootid[b]])
                        slide[r, leg[b]] += np.hypot(*at[:2]) * h * 1000
        w, x, y, z = d.qpos[3:7]
        up[r] = 1 - 2 * (x * x + y * y)
        pose[r] = [*d.qpos[:3], np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))]
        toes[r], frames[r] = d.geom_xpos[toe][:, 2] * 1000, d.qpos
    i = np.nonzero(during)[0]
    a, b = i[len(i) // 4], i[-1]
    T, yaw = (b - a) * 0.02, np.unwrap(pose[:, 3])
    step, hd = pose[b, :2] - pose[a, :2], yaw[a]
    total = len(i) * n
    return dict(up=up.min(), mean=amps[i].mean(), peak=amps[i].max(), over=float((amps[i] + EXTRA_A > 3).mean()), touch={k: v / total for k, v in touch.items()},
                forward=step @ [np.cos(hd), np.sin(hd)] / T * 1000, left=step @ [-np.sin(hd), np.cos(hd)] / T * 1000, turn=np.degrees(yaw[b] - yaw[a]) / T,
                slide=slide[a:b].sum(0).mean() / T, rms=np.sqrt(rms[i].mean(0))[back], top=share[i].max(0)[back], stall=stall, toes=toes[a:b], frames=frames[i], model=m, amps=amps)


# ---- the movements
D2 = json.loads((HERE / "gaits-draft2.json").read_text())
NEW = json.loads((HERE / "gaits-locked.json").read_text()) if (HERE / "gaits-locked.json").exists() else {}
OLD = {"forward": "forward 2.3", "forward high": "forward 2.3 foot10", "backward": "backward 2.3", "turn": "turn 2.3", "slide turn": "turn 2.3 foot1"}
OLD = {n: D2["{0} high 522 2 {1} hip-26 -141".format(*k.split(" ", 1))] for n, k in OLD.items()}
SETS = dict(old=OLD, new=OLD | NEW)
S = dict(mid=-26, rear=25, lift=28, arm=-72)                          # as drawn
UP, FULL, NARROW = -160.0, -48, -18                        # claws at 160 while it sits; opening: full up to 150 of roll, 18 above
L, R, CL, CR = 8, 9, 10, 11
smooth = lambda u: u * u * (3 - 2 * u)


def moves(g, SIT=85.0, slow=1.0):
    up = SIT - S["lift"]
    Z = S | dict(arm=UP)
    wide = -150 if SIT == 85 else -140                              # new: fully open only up to 140, and one claw at a time: 150 leaves too little for servo error
    sit = stand(Z); sit[4:8] = SIT; sit[10:12] = 0
    shut = {CL: 0, CR: 0}
    arms = lambda a, l=0, r=0: {L: a, R: a, CL: l, CR: r}
    low = {4: up, 5: up, 6: up, 7: up}
    walks = {"forward": ("forward", (1, 1)), "forward high": ("forward high", (1, 1)), "backward": ("backward", (-1, -1)), "turn left": ("turn", (-1, 1)), "turn right": ("turn", (1, -1)),
             "slide left": ("slide turn", (-1, 1)), "slide right": ("slide turn", (1, -1))}
    M = {n: walk(g[k], side, 8) for n, (k, side) in walks.items()}
    hz = {n: g[k]["hz"] for n, (k, _) in walks.items()}
    M["stand"] = keys(S, [(5, shut)])
    M["claws up"] = keys(S, [(1.4, arms(-175)), (.4, arms(-175, NARROW, NARROW)), (.4, arms(-175)), (.6, arms(wide)), (.5, arms(wide, FULL, FULL if SIT == 85 else 0)), (.5, arms(wide)), (.5, arms(wide, 0, FULL)), (.5, arms(wide))])
    M["claws down"] = keys(S, [(1.4, arms(-72)), (.6, arms(-72))], np.r_[stand(S)[:8], -175, -175, 0, 0])
    M["sit"] = keys(Z, [(1.2, arms(UP)), (slow, {4: up, 5: up} | shut), (slow, low | shut), (2, low | shut)], np.r_[stand(S)[:10], 0, 0])
    M["get up"] = keys(Z, [(slow, {6: up, 7: up} | shut), (slow, shut), (.4, shut)], sit)
    M["pinch"] = keys(S, [(.6, {L: -115} | shut)] + [(.5, {L: -115, CL: FULL, CR: 0}), (.5, {L: -115} | shut)] * 2 + [(.6, shut), (.6, {R: -115} | shut)]
                      + [(.5, {R: -115, CR: FULL, CL: 0}), (.5, {R: -115} | shut)] * 2 + [(.6, shut)])
    for n, k, side in (("start-stop", "forward", (1, 1)), ("start-turn", "turn", (1, -1))):
        p = g[k]
        w, s, W = stand(p), stand(S), walk(p, side, 6)[0]
        s[8:10] = p["arm"]
        c = round(50 / p["hz"])
        W[-c:] += (w - W[-c:]) * smooth(np.arange(1, c + 1) / c)[:, None]
        r1, r2 = w.copy(), w.copy()
        r1[6:8], r2[4:8] = s[6:8], s[4:8]
        go = lambda a, b, sec: a + (b - a) * smooth(np.linspace(0, 1, round(sec * 50) + 1)[1:, None])
        rise = [go(w, r1, 1), go(r1, r2, 1), go(r2, s, 1)]
        if SIT != 85:                                                 # the retuned set: one foot at a time
            rise, at = [], w
            for l in (0, 3, 1, 2):
                to = at.copy(); to[[l, 4 + l]] = s[[l, 4 + l]]
                over = (at + to) / 2; over[4 + l] = max(at[4 + l], to[4 + l]) + 12
                rise += [go(at, over, .3), go(over, to, .3)]
                at = to
            rise.append(go(at, s, .4))
        q = np.vstack([keys(S, [(1.4, {L: p["arm"], R: p["arm"]})])[0], go(s, w, 1), W, *rise, keys(S, [(1.4, {})], s)[0]])
        d = np.ones(len(q), bool); d[:15] = False
        if SIT != 85: q[:, 10:12] = 0                                 # new: claws shut while the arms pass each other
        M[n] = limit(q, p | dict(hipRate=400, liftRate=400)), d
    if SIT != 85:
        for n, e in (("stand", None), ("claws up", 85), ("claws down", None)): M[n][0][:e, 10:12] = 0
    return M, hz


def one(a):
    n, (q, d), hz, k, kw = a
    r = run(q, d, k, **kw)
    r["foot"] = steps(r, hz).min() if hz else None
    r["frames"] = r["model"] = r["amps"] = r["toes"] = None
    return r


KGCM = STALL_NM / 0.0980665


def table(pool, M, hz, **kw):
    N = 24
    got = pool.map(one, [(n, m, hz.get(n), k, kw) for n, m in M.items() for k in range(N)], chunksize=2)
    print(f"{'':13}{'falls':>6}{'usual':>7}{'worst A':>8}{'over 3 A':>9}{'for':>6}{'speed (range)':>24}{'sideways':>10}{'veer':>11}{'foot slides':>13}{'feet lift, least':>18}{'lift servo rms, usual/worst':>30}{'peak':>6}   on the floor besides the toes")
    for i, n in enumerate(M):
        r = got[i * N:(i + 1) * N]
        turn = "left" in n or "right" in n
        v = [abs(x["turn"] if turn else x["forward"]) for x in r]
        t = {}
        for x in r:
            for p, s in x["touch"].items():
                if s > .002: t[p] = max(t.get(p, 0), s)
        w = [x["rms"][4:8].max() for x in r]; o = max(x["over"] * (len(M[n][1]) - 15) * .02 for x in r)
        g = n in hz
        print(f"{n:13}{sum(x['up'] < .7 for x in r):>4}/{N}{np.mean([x['peak'] for x in r]) + EXTRA_A:7.2f}{max(x['peak'] for x in r) + EXTRA_A:8.2f}{sum(x["over"] > 0 for x in r):>6}/{N}{o:5.1f}s"
              + (f"{np.mean(v):.0f} ({min(v):.0f} to {max(v):.0f}) {'deg/s' if turn else 'mm/s'}" if g else "").rjust(24)
              + (f"{max(abs(x['left']) for x in r):.0f} mm/s" if g and not turn else "").rjust(10) + (f"{max(abs(x['turn']) for x in r):.1f} deg/s" if g and not turn else "").rjust(11)
              + (f"{np.mean([x['slide'] for x in r]):.0f} mm/s" if g else "").rjust(13) + (f"{np.mean([x['foot'] for x in r]):.1f}, {min(x['foot'] for x in r):.1f} mm" if g else "").rjust(18)
              + f"{np.mean(w):.2f} / {max(w):.2f} = {np.mean([a * x['stall'] for a, x in zip(w, r)]) / .0980665:.2f} kg cm".rjust(30) + f"{max(x['top'][4:8].max() for x in r):6.2f}   "
              + ", ".join(f"{p} {s:.0%}" for p, s in sorted(t.items(), key=lambda z: -z[1])[:5]), flush=True)


def gap(a):
    import gaps
    n, (q, d), k = a
    r = run(q, d, k)
    q2, best = gaps.angles(r["model"], r["frames"]), {}
    for i in range(0, len(q2), 4):
        if i > 260 and not n.startswith(("start", "claws", "sit", "pinch")):
            break
        for p, v in gaps.least(q2[i], 12).items():
            best[p] = min(best.get(p, 99), v)
    return n, best


if __name__ == "__main__":
    A = sys.argv[1:] + [None] * 4
    if A[0] == "com":
        old = json.loads((HERE / "draft2.json").read_text())["joints"]
        print("joint axes moved since draft 2 (mm):", {j["name"]: round(float(np.linalg.norm(np.array(j["axis"][0]) - np.array(k["axis"][0]))), 3) for j in draft2.DRAFT["joints"] for k in old if k["name"] == j["name"] and j["name"] in CADNAME})
        for arm in (-72, -172):
            q = HOME.copy(); q[8:10] = arm
            g, c, m, d = centre(q)
            print(f"screen {SCREEN:.0f} g: {g:.1f} g with 25 g of wires at the middle; claws {arm}: centre of mass {c.round(2)}; without wires {(c * g - 25 * np.array([0, 0, 75.])) .round(0)[:2] / (g - 25)}")
        print("weight per link, g:", {m.body(i).name: round(float(m.body_mass[i] * 1000), 1) for i in range(1, m.nbody)})
        sys.exit()
    g = SETS[A[1] or "old"]
    M, hz = moves(g, *((60.0, 1.5) if A[1] == "new" else ()))                   # new: sits less deep (thighs 60 up, not 85) and takes 1.5 s per pair of legs
    with mp.get_context("spawn").Pool(WORKERS) as pool:
        head = f"{A[1] or 'old'} walks, {GRAMS:.0f} g, centre of mass {COM[0]:.2f} mm forward claws down, servos {STALL_A} A stalled and {NOLOAD_A} A fast"
        if A[0] == "moves":
            print(f"\n{head}. Amps include {BOARD_A} for the board and {SCREEN_A} for the screen.")
            table(pool, M, hz)
        if A[0] == "gaps":
            robots = [0, 2, 9, 12, 21]
            print(f"\n{head}: smallest gap between parts, mm, as simulated on robots {robots}")
            got = pool.map(gap, [(n, m, k) for n, m in M.items() for k in robots], chunksize=1)
            for n in M:
                al = {}
                for x, b in got:
                    if x == n:
                        for p, v in b.items(): al[p] = min(al.get(p, 99), v)
                print(f"{n:13}", "; ".join(f"{v:.1f} {' - '.join(p)}" for p, v in sorted(al.items(), key=lambda z: z[1])[:5]), flush=True)
        if A[0] == "weight":                                          # the same walks with the body lighter or heavier, centre of mass where it is
            print(f"\n{head}: other weights: usual and worst A of 24, robots over 3 A, lift servo rms (usual, worst), speed")
            W = {n: M[n] for n in ("forward", "turn right", "slide right", "get up", "start-stop")}
            for w in (620, 599, 585, 570, 550, 530, 500):
                got = pool.map(one, [("", m, None, k, dict(grams=w)) for m in W.values() for k in range(24)], chunksize=2)
                row = []
                for i, n in enumerate(W):
                    r = got[i * 24:(i + 1) * 24]
                    e = [z["rms"][4:8].max() for z in r]
                    row.append(f"{n} {sum(z['up'] < .7 for z in r)} falls {np.mean([z['peak'] for z in r]) + EXTRA_A:.2f}/{max(z['peak'] for z in r) + EXTRA_A:.2f} A, {sum(z['over'] > 0 for z in r)} over, {np.mean(e):.2f}/{max(e):.2f}")
                print(f"{w} g | " + " | ".join(row), flush=True)
        if A[0] == "balance":
            print(f"\n{head}: at other balances (mm forward, every robot exactly there): falls of 24, usual and worst A, speed")
            W = {n: M[n] for n in ("forward", "backward", "turn left", "turn right", "slide right", "get up")}
            for x in (-12, -8, -4, 0, 2, 4, 6, 8, 12):
                got = pool.map(one, [("", m, None, k, dict(com_x=x, exact=True)) for m in W.values() for k in range(24)], chunksize=2)
                row = []
                for i, n in enumerate(W):
                    r = got[i * 24:(i + 1) * 24]
                    row.append(f"{n} {sum(z['up'] < .7 for z in r)} falls {np.mean([z['peak'] for z in r]) + EXTRA_A:.1f}/{max(z['peak'] for z in r) + EXTRA_A:.1f} A {abs(np.mean([z['turn' if ('left' in n or 'right' in n) else 'forward'] for z in r])):.0f}")
                print(f"{x:4} | " + " | ".join(row), flush=True)
