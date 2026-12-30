"""Every movement of the firmware on 24 varied robots (weight, servo strength, floor grip 0.35 to 1.1, trims).  python check.py [save]"""
import multiprocessing as mp
import sys

from robot import *

MOVES = ["rise", "sit", "stand", "forward", "backward", "left", "right", "dance", "wave", "look_left", "look_right", "look_up", "look_down", "look_around"]
G, ROBOTS = geometry(), 24


def one(a):
    mv, k = a
    q, d = trace(mv, 8)
    return run(G, q, d, k)


if __name__ == "__main__":
    with mp.get_context("spawn").Pool(16) as pool:
        got = pool.map(one, [(m, k) for m in MOVES for k in range(ROBOTS)], chunksize=2)
    lines = [f"Servo current in amps, without the camera board. {G['source']}. {got[0]['grams']:.0f} g.",
             f"{'movement':12}{'upright':>8}{'mean':>7}{'peak':>7}{'worst peak':>12}{'speed, range':>22}{'belly':>7}{'hardest servo':>15}"]
    for i, m in enumerate(MOVES):
        r = got[i * ROBOTS:(i + 1) * ROBOTS]
        key, unit = ("turn", "deg/s") if m in ("left", "right") else ("forward", "mm/s") if m in ("forward", "backward") else (None, "")
        v = [x[key] for x in r] if key else None
        lines.append(f"{m:12}{sum(x['up'] > 0.7 for x in r):>5}/{ROBOTS}{np.mean([x['mean'] for x in r]):7.2f}{np.mean([x['peak'] for x in r]):7.2f}{max(x['peak'] for x in r):12.2f}"
                     + (f"{np.mean(v):8.0f} ({min(v):.0f} to {max(v):.0f}) {unit}".rjust(22) if key else " " * 22) + f"{max(x['belly'] for x in r):7.2f}{max(x['hard'] for x in r):15.2f}")
    lines.append(f"smallest upright value in all of them {min(x['up'] for x in got):.2f} (1 = level, 0.7 = 45 degrees over)")
    print("\n".join(lines))
    if "save" in sys.argv:
        (HERE / "results.txt").write_text("\n".join(lines) + "\n")
