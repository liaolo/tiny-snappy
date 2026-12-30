"""results.json -> the table in README.md. A move works at 80 % or more of the 22-motor figure, is reduced at 40 % or more, else lost."""
import json
from pathlib import Path
R = json.loads(Path(__file__).with_name("results.json").read_text())
KEY = dict(forward="forward", backward="forward", left="turn", right="turn", side_left="left", side_right="left")
ARM = dict(zip(("claws_up", "claws_down", "wave", "salute", "swing", "dance"), (          # claw-tip travel against 22 motors
    {"18": .81, "16": .80, "14": .82}, {"18": .81, "16": .80, "14": .82}, {"18": .66, "16": .31, "14": .06}, {"18": .89, "16": .97, "14": .99},
    {"18": .53, "16": .5, "14": .4, "12": .4, "8": .4}, {"18": .82, "16": .59, "14": .4, "12": .4, "8": .4})))   # swing, dance: the legs still do theirs
print("| Motors | Mass | Walks | Turns L/R | Falls | Walking current, mean / peak | Peak torque | Works | Reduced | Lost |\n|---|---|---|---|---|---|---|---|---|---|")
for n, r in R.items():
    k = {"works": [], "reduced": [], "lost": []}
    for mv, ref in R["22"].items():
        x = r[mv]
        if x is None: s = 0
        elif mv in KEY: s = x[KEY[mv]] / ref[KEY[mv]]
        elif mv in ("rise", "sit"): s = 1
        elif mv == "up_forward": s = 0 if n in ("12", "8") else x["forward"] / ref["forward"]
        else: s = 1 if n == "22" else ARM[mv].get(n, 0)
        k["works" if s >= .8 else "reduced" if s >= .4 else "lost"].append(mv)
    fell = sum(x["of"] - x["stayed_up"] for x in r.values() if x); f = r["forward"]
    print(f"| {n} | {f['grams']} g | {f['forward']} mm/s | {r['left']['turn']} / {-r['right']['turn']} rad/s | {fell} of {sum(x['of'] for x in r.values() if x)} | {f['amps']} / {f['amps_peak']} A (worst robot, any move {max(x['amps_worst'] for x in r.values() if x)}) | {f['peak']:.0%} | {len(k['works'])} | {', '.join(k['reduced']) or '-'} | {', '.join(k['lost']) or '-'} |")
