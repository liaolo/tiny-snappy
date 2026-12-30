"""Smallest distance between parts that move against each other, on the drawing's own surfaces, for joint angles in degrees (JOINTS' order, as in
robot12). Each limb is split where it turns; parts that share a joint touch there by design and are left out."""
import fcl

from draft2 import *

HORNS = ("horn_lm", "horn_rm", "horn_lr", "horn_rr")


def group(n):
    if n in HORNS:
        return None
    limb, _, p = n.partition(".")
    if p in ("shoulder", "roll_servo"):
        return {"arm_l": "left shoulder", "arm_r": "right shoulder"}[limb]
    link = link_of(n)
    if link == "base_link":
        return "body"
    side, leg = ("left" if link[0] == "L" else "right"), dict(M="middle", R="rear", F="")[link[1]]
    return " ".join(x for x in (side, leg, dict(hip="hip", thigh="leg", forearm="claw arm", finger="finger")[link.split("_")[1]]) if x)


def mesh(names):
    vs, ts, o = [], [], 0
    for n in names:
        v, t = PARTS[n][:2]
        vs.append(v), ts.append(t + o)
        o += len(v)
    v, t = np.vstack(vs), np.vstack(ts)
    m = fcl.BVHModel()
    m.beginModel(len(v), len(t)), m.addSubModel(v, t), m.endModel()
    c = (v.max(0) + v.min(0)) / 2
    return m, c, np.linalg.norm(v - c, axis=1).max()


NAMES_OF = {}
for _n in PARTS:
    if group(_n):
        NAMES_OF.setdefault(group(_n), []).append(_n)
G = {k: mesh(v) for k, v in NAMES_OF.items()}
CHAIN = {}                                                       # group -> joints from the body outwards
for g_ in G:
    s = "L" if g_.startswith("left") else "R"
    l = s + ("M" if "middle" in g_ else "R")
    CHAIN[g_] = [l + "_J0"] if g_.endswith("hip") else [l + "_J0", l + "_J1"] if g_.endswith("leg") else [s + "F_J1"] if g_.endswith("claw arm") else [s + "F_J1", s + "F_J4"] if g_.endswith("finger") else []


def shares(a, b):
    """Do these two meet at a joint?"""
    x, y = CHAIN[a], CHAIN[b]
    if x and y:
        return x[:len(y)] == y or y[:len(x)] == x
    n, m = (a, b) if not x else (b, a)                           # n is fixed to the body
    if not CHAIN[m]:
        return True                                              # both fixed
    return (m.endswith("hip") and n == "body") or (m.endswith("claw arm") and n == m.split()[0] + " shoulder")


PAIRS = [(a, b) for i, a in enumerate(G) for b in list(G)[i + 1:] if not shares(a, b)]


def turn(j, deg):
    o, a, was = AXES[j]
    a = a / np.linalg.norm(a)
    t = np.radians(deg * SIGN[JOINTS.index(j)] - was)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    R = np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K
    return R, o - R @ o


def places(q):
    out = {}
    for g_, ch in CHAIN.items():
        R, p = np.eye(3), np.zeros(3)
        for j in ch:
            r, o = turn(j, q[JOINTS.index(j)])
            R, p = R @ r, R @ o + p
        out[g_] = (R, p)
    return out


def dist(a, b, P):
    return max(0.0, fcl.distance(fcl.CollisionObject(G[a][0], fcl.Transform(*P[a])), fcl.CollisionObject(G[b][0], fcl.Transform(*P[b])), fcl.DistanceRequest(), fcl.DistanceResult()))


def least(q, near=25.0):
    """{pair: mm} for the pairs nearer than near."""
    P, out = places(q), {}
    for a, b in PAIRS:
        ca, cb = P[a][0] @ G[a][1] + P[a][1], P[b][0] @ G[b][1] + P[b][1]
        if np.linalg.norm(ca - cb) - G[a][2] - G[b][2] < near:
            out[a, b] = dist(a, b, P)
    return out


def angles(m, frames):
    """Simulated positions -> degrees in JOINTS' order."""
    ad = [m.jnt_qposadr[m.joint(j + "_joint").id] for j in JOINTS]
    return np.degrees(np.array(frames)[:, ad]) * SIGN


if __name__ == "__main__":
    q = HOME.copy()
    print("standing:", sorted((round(v, 1), k) for k, v in least(q).items())[:6])
    for u in (160, 170, 178, 180, 185, 190):
        q = HOME.copy(); q[8:10] = -u
        r = [min((v, k, a, b) for a in (-30, -15, 0, 14) for b in (0, 28, 60, 85) for k, v in least(np.r_[a, a, q[2:4], b, b, q[6:]]).items() if any("claw arm" in x or "finger" in x for x in k) and s in k[0] + k[1])[:4] for s in ("left", "right")]
        print("claws", u, r)
