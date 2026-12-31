"""A third start for both robots, same number of tries each: from the best 12-motor walk found (for 16 motors with still knees).  python polish.py walk|turn|step"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor

import bot
import tune

if __name__ == "__main__":
    kind = sys.argv[1]; first = json.loads((bot.HERE / f"walks-12-{kind}.json").read_text())["p"]
    with ProcessPoolExecutor(6) as pool:
        for n in (12, 16):
            f = bot.HERE / f"walks-{n}-{kind}.json"; old = json.loads(f.read_text()); bot.G12[kind] = first
            s, p = tune.cma(n, kind, 3, pool); print(n, kind, "before", round(old["score"], 1), "third start", round(s, 1), flush=True)
            if s > old["score"]: old.update(score=s, p=p.tolist())
            old["starts"].append(s); old["tries"] = 3 * tune.GENS * tune.POP; f.write_text(json.dumps(old))
