"""Sesame's own walk (movement-sequences.h: jumps from pose to pose, one servo after another), on the same simulated robot, to compare."""
import sys

from robot import *

IX = dict(R1=1, R2=3, L1=0, L2=2, R3=5, R4=7, L3=4, L4=6)            # -> motion.h's joints
DELAY, STAGGER = 5, 1                                                  # its 100 ms a frame; its 20 ms between servos, to the tick


def rows():
    now = np.array([45, 45, -45, -45, 0, 0, 0, 0], float)
    out = [now.copy() for _ in range(40)]
    def put(name, a, wait=STAGGER):
        j = IX[name]
        now[j] = {"R1": a - 90, "R2": a - 90, "L1": 90 - a, "L2": 90 - a, "R3": 180 - a, "R4": a, "L3": a, "L4": 180 - a}[name]
        out.extend(now.copy() for _ in range(wait))
    frames = [dict(R1=170, L2=106, L1=78, R2=18), dict(R3=171, L4=176, L3=38, R4=42), dict(L1=10, R2=76, R1=102, L2=164), dict(L3=10, R4=14, R3=143, L4=148)]
    put("R3", 143), put("L4", 148)
    start = len(out)
    for _ in range(12):
        for f in frames:
            for n, a in f.items():
                put(n, a)
            out.extend(now.copy() for _ in range(DELAY))
    d = np.zeros(len(out), bool); d[start:] = True
    return np.array(out), d


if __name__ == "__main__":
    q, d = rows()
    rs = [run(geometry(), q, d, k) for k in range(12)]
    f = lambda n: [round(r[n], 2) for r in rs]
    print("speed", f("forward"), "\npeak", f("peak"), "\npeak over 0.1 s", f("peak100"), "\nmean", f("mean"), "\nupright", min(f("up")), "turn", f("turn"))
