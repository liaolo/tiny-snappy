"""How far each of the 24 simulated 18-motor robots really gets with each movement -> gaits.json.   ../.venv/bin/python gaits.py"""
import json
import multiprocessing as mp
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "motor-comparison"))
import check18  # noqa: E402

if __name__ == "__main__":
    out = {}
    with mp.get_context("spawn").Pool(16) as p:
        for m in ("forward", "backward", "left", "right", "side_left", "side_right"):
            q, d = check18.sequence(m)
            for k, r in enumerate(p.map(check18.go, [(k, q, d, .6, 620) for k in range(24)])):
                out.setdefault(k, {})[m] = [round(r["forward"], 1), round(r["left"], 1), round(r["turn"], 4)]     # mm/s, mm/s, rad/s
    (HERE / "gaits.json").write_text(json.dumps([out[k] for k in range(24)]))
