"""Puts the chosen walks into the firmware copy as Gentle walk, with the speed they really reach (24 unseen robots, both simulations averaged, divided by the
guard's mean pace, because the firmware multiplies the two).  python install.py FORWARD BACKWARD TURN"""
import json
import re
import sys
from concurrent.futures import ProcessPoolExecutor

import flow
import judge

if __name__ == "__main__":
    rows = []
    with ProcessPoolExecutor(5) as pool:
        for n, walk in zip(sys.argv[1:4], ("forward", "backward", "turn")):
            g = json.loads((flow.fast.HERE / f"peak-{n}.json").read_text())["gait"] if n != "usual" else flow.table(flow.USUAL, "left" if walk == "turn" else walk).tolist()
            o = judge.one(pool, n, walk); v = [abs(o[s]["turn" if walk == "turn" else "v"]) / o[s]["pace"] for s in flow.SIMS]; g[12] = sum(v) / 2; rows.append("{" + ", ".join(f"{x:.6g}" + ("f" if "." in f"{x:.6g}" else ".0f") for x in g) + "}")
    f = flow.fast.HERE / "firmware-sprint/tiny-snappy-12/gait.h"; s = f.read_text(); a = [m.start() for m in re.finditer(r"^  \{\{", s, re.M)][2]; b = [m.start() for m in re.finditer(r"^  \{\{", s, re.M)][3]
    f.write_text(s[:a] + "  {" + rows[0] + ",   // GENTLE_WALK: the peak of the current was the goal, not speed. Fields as in motion.h\n   " + rows[1] + ",\n   " + rows[2] + "},\n" + s[b:]); print("\n".join(rows))
