"""Exact meshes of the design: where does a middle leg (hip + = back) meet the rear leg of its side (hip - = forward)? python hips.py  (DESIGN=... for another version)"""
import sys
import numpy as np
import fast
from fast import bot
import collide
LEGS = lambda bad: {f"{a.split('.')[0][-2:]}.{a.split('.')[1]} x {b.split('.')[0][-2:]}.{b.split('.')[1]}": d for (a, b), d in bad.items() if a.startswith("leg_") and b.startswith("leg_") and a.split(".")[0] != b.split(".")[0]}
LIFTS = [(a, b) for a in (-10, 0, 10, 20, 28, 40, 55, 70, 85) for b in (-10, 0, 10, 20, 28, 40, 55, 70, 80)]
def worst(mid, rear):
    P = []
    for a, b in LIFTS: q = np.r_[mid, mid, rear, rear, a, a, b, b, -72, -72, 0, 0, 0, 0, 0, 0]; P.append(q.astype(float))
    return LEGS(collide.crossing(12, P, deep=.05))
if __name__ == "__main__":
    for mid, rear in ((14, -4), (13, -3.5), (12, -4), (10, -4), (9, -4), (8, -4), (8, -3.5), (6, -4), (0, -15), (0, -10), (-2, -15), (-2, -10), (-4, -15), (-26, 25)):
        print(f"middle {mid:+} (back), rear {rear:+}: {worst(mid, rear) or 'clear'}", flush=True)
