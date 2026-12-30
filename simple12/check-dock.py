"""The locked look's walking test on the design with the belly block (design-dock.json), simulation only. Same robots, gaits (gaits-locked.json) and moves
as check-locked.py, which this file reuses.   ../.venv/bin/python check-dock.py com | moves | belly | gaps | cross | dock"""
import multiprocessing as mp
import sys
import types
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
src = (HERE / "check-locked.py").read_text()
for a, b in (("design-locked.json", "design-dock.json"), ('"plate", "lower_hull"', '"plate", "belly_block", "lower_hull"')):
    assert src.count(a) >= 1
    src = src.replace(a, b)
C = types.ModuleType("check_dock_base"); C.__file__ = str(HERE / "check-locked.py")
sys.modules["check_dock_base"] = C
exec(compile(src, "check-locked.py", "exec"), C.__dict__)
import numpy as np

draft2, mujoco = C.draft2, C.mujoco
_xml, CACHE = draft2.xml, {}
AHEAD = 75.0                                               # middle of the obstacle, mm ahead of the robot's middle at the start


def obstacle(kind):
    """Things fixed to the floor, mm. pad: the dock's 30 mm pad (40 x 40 below, 29 wide x 38 long on top) with its two contacts 2 mm up, taken as rigid."""
    if not kind:
        return "", ""
    f = lambda *v: " ".join(f"{x / 1000:.5g}" for x in v)
    side = float(kind.split()[1]) if len(kind.split()) > 1 else 0
    if kind.startswith("pad"):
        v = [c for x, y, z in ((20, 20, 0), (19, 14.5, 30)) for sx in (1, -1) for sy in (1, -1) for c in (AHEAD + sx * x, side + sy * y, z)]
        g = '<geom name="pad" type="mesh" mesh="pad" contype="0" conaffinity="1"/>'
        if "bare" not in kind:
            g += "".join(f'<geom name="contact{i}" type="sphere" size=".00275" pos="{f(AHEAD + x, side, 29.25)}" contype="0" conaffinity="1"/>' for i, x in enumerate((11, -10)))
        return f'<mesh name="pad" vertex="{f(*v)}"/>', g
    return "", f'<geom name="ridge" type="box" size="{f(5, 400, 1)}" pos="{f(AHEAD, 0, 1)}" contype="0" conaffinity="1"/>'      # ridge: 2 mm high, 10 wide, across the whole path


def use(kind):
    def made(looks=False):
        mesh, geom = obstacle(kind)
        s = _xml(looks)
        i = s.index("/>", s.index('<geom name="floor"')) + 2
        return s[:i].replace("<asset>", "<asset>" + mesh) + geom + s[i:]
    draft2.xml, draft2._d2 = made, CACHE.setdefault((kind, AHEAD), {})


def low(r, names):
    """Lowest point of each named part in every frame, mm."""
    m = r["model"]; d = mujoco.MjData(m); out = []
    ids = [(m.geom(n).id, m.geom_dataid[m.geom(n).id]) for n in names]
    V = [m.mesh_vert[m.mesh_vertadr[i]:m.mesh_vertadr[i] + m.mesh_vertnum[i]] for _, i in ids]
    for q in r["frames"]:
        d.qpos[:] = q; mujoco.mj_kinematics(m, d)
        out.append([(d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)[:, 2].min() * 1000 for (g, _), v in zip(ids, V)])
    return np.array(out)


MOTORS = [f"leg_{l}_yaw_servo" for l in ("lm", "rm", "lr", "rr")]


def belly(a):
    n, (q, d), k = a
    use(""); r = C.run(q, d, k); z = low(r, ["belly_block", *MOTORS])
    return z[:, 0].min(), np.median(z[:, 0]), z[:, 1:].min()


def cross(a):
    kind, (q, d), k = a
    use(kind); r = C.run(q, d, k)
    return dict(up=r["up"], peak=r["peak"] + C.EXTRA_A, touch=r["touch"], speed=r["forward"], x=(r["frames"][-1][0] - r["frames"][0][0]) * 1000, y=max(abs(r["frames"][:, 1])) * 1000)


def dock(a):
    """Walks in only as far as the docked place (pad 3.5 mm ahead of the robot's middle), as steering would leave it: side mm off the line."""
    kind, (q, d), k = a
    use(""); x = C.run(q, d, k)["frames"][:, 0] * 1000
    n = 30 + int(np.argmax(x - x[0] > AHEAD - 3.5)) if (x - x[0]).max() > AHEAD - 3.5 else len(q)
    use(kind); r = C.run(q[:n], d[:n], k)
    return dict(touch=r["touch"], peak=r["peak"] + C.EXTRA_A, x=(r["frames"][-1][0] - r["frames"][0][0]) * 1000, y=(r["frames"][-1][1] - r["frames"][0][1]) * 1000)


def settle(a):
    """Lowers itself where the pad is under the belly (or on the flat floor) and holds; the last second is measured."""
    kind, lift, k = a
    global AHEAD
    AHEAD, was = 3.5, AHEAD
    use(kind)
    p = C.stand(C.S | dict(arm=-160)); p[10:12] = 0
    low_ = p.copy(); low_[4:8] = lift
    u = C.smooth(np.linspace(0, 1, 100))[:, None]
    q = np.vstack([np.tile(p, (15, 1)), p + (low_ - p) * u, np.tile(low_, (100, 1))]); d = np.zeros(len(q), bool); d[-50:] = True
    r = C.run(q, d, k); AHEAD = was
    return low(r, ["belly_block"])[-1, 0], r["rms"][4:8].max(), r["mean"] + C.EXTRA_A, "belly_block" in r["touch"]


def gap(a):
    """Belly block to the legs, hips and hip motors, and every pair check-locked looks at."""
    import fcl
    import gaps
    n, (q, d), k = a
    if "belly block" not in gaps.G:
        gaps.G["belly block"] = gaps.mesh([p for p in C.PARTS if p.startswith(("belly", "strip_"))]); gaps.CHAIN["belly block"] = []
        gaps.G["body"] = gaps.mesh([p for p in gaps.NAMES_OF["body"] if not p.startswith(("belly", "strip_"))])
        gaps.PAIRS += [(g, "belly block") for g in list(gaps.G) if g not in ("body", "belly block") and "shoulder" not in g]
    use(""); r = C.run(q, d, k)
    q2, best = gaps.angles(r["model"], r["frames"]), {}
    for i in range(0, len(q2), 5):
        if i > 260 and not n.startswith(("start", "claws", "sit", "pinch")): break
        for p, v in gaps.least(q2[i], 14).items(): best[p] = min(best.get(p, 99), v)
    return n, best


if __name__ == "__main__":
    mode = sys.argv[1]
    M, hz = C.moves(C.SETS["new"], 60.0, 1.5)
    M.pop("forward high"); hz.pop("forward high")
    print(f"\n{C.GRAMS:.1f} g with 25 g of wires at the middle, centre of mass {C.COM.round(2)} claws down")
    if mode == "com":
        q = C.HOME.copy(); q[8:10] = -172
        print("claws up", C.centre(q)[1].round(2)); sys.exit()
    with mp.get_context("spawn").Pool(6) as pool:
        if mode == "moves":
            C.table(pool, M, hz)
        if mode == "belly":
            got = pool.map(belly, [(n, m, k) for n, m in M.items() for k in range(24)], chunksize=2)
            print("height above the floor, mm, 24 robots: belly block lowest / typical robot's lowest / usual; hip motors lowest")
            for i, n in enumerate(M):
                g = np.array(got[i * 24:(i + 1) * 24]); print(f"{n:12}{g[:, 0].min():6.1f}{np.median(g[:, 0]):6.1f}{np.median(g[:, 1]):6.1f}   {g[:, 2].min():6.1f}")
        if mode == "gaps":
            got = pool.map(gap, [(n, m, k) for n, m in M.items() for k in (0, 2, 9, 12, 21)], chunksize=1)
            print("smallest gaps, mm, robots 0 2 9 12 21")
            for n in M:
                al = {}
                for x, b in got:
                    if x == n:
                        for p, v in b.items(): al[p] = min(al.get(p, 99), v)
                s = sorted(al.items(), key=lambda z: z[1])
                print(f"{n:12}", "; ".join(f"{v:.1f} {' - '.join(p)}" for p, v in s[:4]), "| belly:", "; ".join(f"{v:.1f} {p[0]}" for p, v in s if p[1] == "belly block")[:130])
        if mode == "dock":
            w = C.walk(C.SETS["new"]["forward"], (1, 1), 6)
            for side in (0, 3, -3, 6, -6, 9, -9, 12, -12):
                r = pool.map(dock, [(f"pad {side}", w, k) for k in range(24)], chunksize=1)
                t = {}
                for x in r:
                    for p in x["touch"]: t[p] = t.get(p, 0) + 1
                y = np.array([x["y"] for x in r])
                print(f"pad {side:4} mm to its left: worst peak {max(x['peak'] for x in r):.2f} A, own sideways drift {y.min():.0f} to {y.max():.0f} mm, got {min(x['x'] for x in r):.0f} to {max(x['x'] for x in r):.0f} of 71 mm; touched by", ", ".join(f"{p} in {n}" for p, n in t.items()) or "nothing but toes", flush=True)
            for kind in ("", "pad"):
                for lift in (60, 65, 70, 75):
                    z = np.array(pool.map(settle, [(kind, lift, k) for k in range(24)], chunksize=1), float)
                    print(f"sitting, thighs {lift}, {'on the pad' if kind else 'flat floor'}: belly {z[:, 0].min():.1f} to {z[:, 0].max():.1f} mm up (middle {np.median(z[:, 0]):.1f}), touching {int(z[:, 3].sum())}/24, lift rms {z[:, 1].mean():.2f}/{z[:, 1].max():.2f}, holding {z[:, 2].mean():.2f} A", flush=True)
        if mode == "cross":
            w = C.walk(C.SETS["new"]["forward"], (1, 1), 6)
            for kind in ("", "ridge", "pad", "pad 4", "pad -4", "pad 8", "pad -8"):
                r = pool.map(cross, [(kind, w, k) for k in range(24)], chunksize=1)
                t = {}
                for x in r:
                    for p, s in x["touch"].items(): t.setdefault(p, []).append(s)
                print(f"{kind or 'flat floor':10} falls {sum(x['up'] < .7 for x in r)}, level {min(x['up'] for x in r):.2f}, travelled {np.median([x['x'] for x in r]):.0f} mm (least {min(x['x'] for x in r):.0f}), off line up to {max(x['y'] for x in r):.0f}, peak {np.mean([x['peak'] for x in r]):.2f}/{max(x['peak'] for x in r):.2f} A; touched by:",
                      ", ".join(f"{p} in {len(s)} robots ({max(s):.0%} of the time at most)" for p, s in sorted(t.items(), key=lambda z: -len(z[1]))) or "toes only", flush=True)
