"""24 varied robots (weight, servo strength 0.7-1.15, floor grip 0.35-1.1, trims, balance) at 450, 500 and 550 g, for one knee angle.
   python check12.py <knee> [arm high|low] [grams,...] [servo limit of the gaits 2.3] [com_x]      gaits come from gaits.json"""
import json
import multiprocessing as mp
import sys

from robot12 import *

A = sys.argv[1:] + [None] * 6
KNEE, ARM = float(A[0]), A[1] or "high"
GRAMS, LIMIT, COM = [float(x) for x in (A[2] or "450,500,550").split(",")], float(A[3] or 2.3), float(A[4] or (5 if GEO == "old" else 13))
N = 24
BASE = "500 5" if GEO == "old" else A[5] or "525 13"
G = json.loads((HERE / f"gaits-{GEO}.json").read_text())
HIP = "" if GEO == "old" else " hip-30"


def pick(mv):
    """The gait found at this knee angle, or the nearest one with the shin kept at the same slope."""
    for kn in sorted((-141, -125, -110), key=lambda x: abs(x - KNEE)):
        for l in (LIMIT, 2.3):
            g = G.get(f"{mv} {ARM} {BASE} {l}{HIP} {kn}")
            if g:
                return dict(g, lift=g["lift"] + kn - KNEE)


F, B, T = pick("forward"), pick("backward"), pick("turn")
# standing still: the thigh angle at which the foot is right below the lift axis, so holding costs the least
S = F | dict(lift=float(np.interp(KNEE, [-150, -141, -125, -110], [35, 25, 12, 5] if GEO == "old" else [35, 28, 12, 0])), arm=-120)
BIG = -165                                                    # claws raised


def moves(speed=1.0):
    s = stand(S)
    sit = s.copy(); sit[4:8] = SIT_LIFT
    M = {"forward": walk(F, (1, 1), 8, speed), "backward": walk(B, (-1, -1), 8, speed), "left": walk(T, (-1, 1), 8, speed), "right": walk(T, (1, -1), 8, speed)}
    M["stand"] = keys(S, [(5, {})])
    up = SIT_LIFT - S["lift"]
    M["rise"] = keys(S, [(1.0, {6: up, 7: up}), (1.0, {}), (.4, {})], sit)          # middle legs first: all four at once peak 0.4 A higher
    L, R, CL, CR = 8, 9, 10, 11
    M["raise 1"] = keys(S, [(.7, {L: -80}), (.8, {L: BIG}), (1, {L: BIG}), (.8, {})])
    M["raise 2"] = keys(S, [(.7, {L: -80, R: -80}), (.8, {L: BIG, R: BIG}), (1, {L: BIG, R: BIG}), (.8, {})])
    M["wave"] = keys(S, [(.7, {L: -170})] + [(.4, {L: -130}), (.4, {L: -175})] * 4 + [(.7, {})])
    M["pinch 2"] = keys(S, [(.5, {L: -90, R: -90})] + [(.5, {L: -90, R: -90, CL: -60, CR: -60}), (.5, {L: -90, R: -90, CL: 0, CR: 0})] * 5 + [(.5, {})])
    return M


def one(a):
    (q, d), k, g = a
    return run(q, d, k, knee=(KNEE, KNEE), grams=g, com_x=COM)


if __name__ == "__main__":
    with mp.get_context("spawn").Pool(16) as pool:
        for g in GRAMS:
            for _ in (1,):
                M = moves()
                got = pool.map(one, [(m, k, g) for m in M.values() for k in range(N)], chunksize=3)
                print(f"\nknee {KNEE:.0f}, claws {ARM}, {g:.0f} g, centre of mass {COM:.0f} mm forward, gaits found for {LIMIT} A. Amps include {BOARD_A} for the boards.")
                print(f"{'':10}{'upright':>8}{'mean':>6}{'peak':>6}{'worst':>7}{'speed (range)':>24}{'belly':>7}{'claw':>6}{'lift load: usual, worst':>25}")
                for i, m in enumerate(M):
                    r = got[i * N:(i + 1) * N]
                    v = [x["turn" if m in ("left", "right") else "forward"] for x in r]
                    unit = {"forward": "mm/s", "backward": "mm/s", "left": "deg/s", "right": "deg/s"}.get(m)
                    w = [x["rms"][4:8].max() for x in r]
                    print(f"{m:10}{sum(x['up'] > .7 for x in r):>5}/{N}{np.mean([x['mean'] for x in r]) + BOARD_A:6.2f}{np.mean([x['peak'] for x in r]) + BOARD_A:6.2f}{max(x['peak'] for x in r) + BOARD_A:7.2f}"
                          + (f"{np.mean(v):.0f} ({min(v):.0f} to {max(v):.0f}) {unit}" if unit else "").rjust(24)
                          + f"{max(x['belly'] for x in r):7.2f}{max(x['claw'] for x in r):6.2f}{np.mean(w):14.2f}{max(w):11.2f}   up {min(x['up'] for x in r):.2f}", flush=True)
