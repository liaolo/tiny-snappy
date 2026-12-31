"""Everything again on another version of the design, with one command:
    python retest.py ../../simple12/next-model-2026-12-31-c [quick=NAME] [turn=NAME] [back=NAME] [bank=GRAMS] [gentle=1] [workers=5]
It copies the design to a scratch folder, turns it into shapes and weights with the CAD program (checked by its checksum), works out weight and balance, and
then drives it with the compiled firmware copy: standing up and every movement, today's walk, Gentle walk, Sprint, backward and turning, claws up and claws
down, on 24 robots that no search has used (200 to 223), in both simulations. -> designs/NAME/result.json and result.txt. Nothing in the design is changed."""
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
A = dict(a.split("=") for a in sys.argv[1:] if "=" in a)
CAD = Path(os.environ.get("CAD", "cli.mjs")); SUM = "736472941c73f4c0f8f9a8372db986d527eb1decb98a8362fc7ed3258471a9c5"
WIRES = 25.0


def prepare(src):
    out = HERE / "designs" / src.name / "model-data"
    if (out / "robot12.json").exists() and (out / "robot12.json").stat().st_mtime > max(f.stat().st_mtime for f in src.iterdir()): return
    assert hashlib.sha256(CAD.read_bytes()).hexdigest() == SUM, "not the CAD program that was checked"
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=os.environ.get("SCRATCH")) as t:
        shutil.copytree(src, f"{t}/design"); run = lambda *a: subprocess.run(["node", str(CAD), *a], cwd=t, stdin=subprocess.DEVNULL, capture_output=True, text=True).stdout
        r = run("model.build", "design", '{"json":true}'); D = json.loads(r[r.index("{"):]); D = D.get("parts") or D["result"]["parts"]
        run("model.export", "design", json.dumps({"file": f"{t}/robot12.json"})); shutil.copy(f"{t}/robot12.json", out / "robot12.json")
    (out / "grams12.json").write_text(json.dumps({p["name"]: p["mass"]["value"] for p in D if p.get("mass")}))


def main():
    src = Path(next(a for a in sys.argv[1:] if "=" not in a)).resolve(); prepare(src); name = src.name
    if "bank" in A:                                                    # the same design with a heavier or lighter bank
        new = f"{name}-bank{A['bank']}"; shutil.copytree(HERE / "designs" / name / "model-data", HERE / "designs" / new / "model-data", dirs_exist_ok=True); f = HERE / "designs" / new / "model-data/grams12.json"; G = json.loads(f.read_text()); G["bank"] = float(A["bank"]); f.write_text(json.dumps(G)); name = new
    folder = HERE / "designs" / name; tail = "" if A.get("gentle", "1") == "1" else "-as-now"
    grams = sum(json.loads((folder / "model-data/grams12.json").read_text()).values()); os.environ.update(DESIGN=name, GRAMS=f"{grams:.2f}", GENTLE=A.get("gentle", "1"), OMP_NUM_THREADS="1")
    import fast
    import mujoco
    import numpy as np
    bot = fast.bot; m, _, _ = bot.model(12, 0); d = mujoco.MjData(m); b = bot.Bot(12, m=m, d=d, stall=1.0, trim=np.zeros(16)); bal = {}
    for arms in (-67, -180): q = bot.STAND.copy(); q[:12] = [-27, -27, 25, 25, 28, 28, 28, 28, arms, arms, 0, 0]; b.place(q); bal[arms] = (d.subtree_com[1][0] - d.qpos[b.root]) * 1000
    # the project's simulation wants the balance without the 25 g of wires, which lie in the middle
    os.environ["BALANCE"] = f"{bal[-67] * (grams + WIRES) / grams:.3f}"
    from concurrent.futures import ProcessPoolExecutor

    import flow
    import judge
    import moves
    log = open(folder / f"result{tail}.txt", "w"); out = dict(design=name, grams_without_wires=grams, grams=grams + WIRES, balance_mm_forward={"claws down": bal[-67], "claws up": bal[-180]}, moves={}, walks={})

    def say(*a): print(*a, flush=True); print(*a, file=log, flush=True)
    say(f"\n{name}: {grams:.1f} g of parts, {grams + WIRES:.1f} g with wires; balance {bal[-67]:.2f} mm forward claws down, {bal[-180]:.2f} claws up; gentle {os.environ['GENTLE']}; robots 200 to 223, usual/worst")
    KS = range(200, 224)
    with ProcessPoolExecutor(int(A.get("workers", 5))) as pool:
        for n in ("sit and stand", "claws_up", "pinch", "wave", "dance", "look_up", "look_down"):
            if n not in flow.W.NAMES and n != "sit and stand": continue
            for sim in flow.SIMS:
                R = list(pool.map(moves.whole, [(sim, k, n, 0, 1.0, {}) for k in KS])); P = {p: [float(np.median([r[0].get(p, 0) for r in R])), float(max(r[0].get(p, 0) for r in R))] for p in R[0][0]}; fell = sum(r[1] < .7 for r in R); out["moves"][f"{n} {sim}"] = P | {"fell": fell}
                say(f"{n:13} {sim:7} fell {fell} | " + " | ".join(f"{p} {v[0]:.2f}/{v[1]:.2f} A" for p, v in P.items()))
        q, t, b_ = A.get("quick", "g30a"), A.get("turn", "t30a"), A.get("back", "b30a")
        for walk, names in (("forward", ("usual", q, "sprint")), ("backward", ("usual", b_)), ("turn", ("usual", t))):
            for n in names:
                if n not in ("usual", "sprint") and not (HERE / f"peak-{n}.json").exists(): say(n, "not found yet"); continue
                for arms in (None, -72.0): out["walks"][f"{n} {walk} {'claws up' if arms is None else 'claws down'}"] = judge.one(pool, n, walk, arms=arms, say=say)
    (folder / f"result{tail}.json").write_text(json.dumps(out, indent=1, default=float))


if __name__ == "__main__": main()
