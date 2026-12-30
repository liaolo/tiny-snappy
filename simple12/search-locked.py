"""Finds walks for the locked look: ../.venv/bin/python search-locked.py "forward|forward high|backward|turn|slide turn" CLEAR(mm) SERVO_AMPS [random starts]
Scored on eight of the varied robots, the thirstiest among them. Saves to gaits-locked.json."""
import importlib.util
import json
import multiprocessing as mp
import sys
from pathlib import Path

spec = importlib.util.spec_from_file_location("check_locked", Path(__file__).with_name("check-locked.py"))
C = importlib.util.module_from_spec(spec); spec.loader.exec_module(C)
import numpy as np

NAME, CLEAR, LIMIT = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
STARTS = int(sys.argv[4]) if len(sys.argv) > 4 else 120
TURN, BACK = "turn" in NAME, NAME == "backward"
ROBOTS = (0, 6, 9, 13, 14, 16, 21, 12)
#               hz   mid  rear reach lift height duty hipRate liftRate arm rearLift rearHeight
LOW = np.array([0.6, -24, 0, 4, 15, 8, 0.5, 80, 100, -180, -15, 0.6])
HIGH = np.array([2.4, -8, 32, 16, 62, 32, 0.7, 450, 400, -165, 15, 2.2])


def tidy(x):
    x = np.clip(x, LOW, HIGH)
    x[3] = min(x[3], x[1] + 26, (x[2] - x[1]) / 2, x[2] + 15)
    x[5] = min(x[5], 85 - x[4])
    return x


def score(x):
    x = tidy(x)
    p = dict(zip(C.NAMES, map(float, x)))
    r = [C.run(*C.walk(p, (1, -1) if TURN and k % 2 else (-1, 1) if TURN else (-1, -1) if BACK else (1, 1), 5), k) for k in ROBOTS]
    v = np.array([abs(i["turn"]) if TURN else (-1 if BACK else 1) * i["forward"] for i in r])
    if TURN: v = np.array([(-1 if k % 2 else 1) * i["turn"] for i, k in zip(r, ROBOTS)])
    peak = max(i["peak"] for i in r)
    foot = float(np.mean([C.steps(i, p["hz"]).min() for i in r]))
    side = 0 if TURN else np.mean([abs(i["left"]) for i in r]) + 2 * np.mean([abs(i["turn"]) for i in r])
    rms = np.mean([i["rms"][4:8].max() for i in r])
    s = (v.mean() + v.min()) / 2 * (3 if TURN else 1) - 400 * max(0, peak - LIMIT) - 12 * max(0, CLEAR - foot) - side / 2 - 60 * max(0, rms - .28) - 500 * sum(i["up"] < .8 for i in r)
    return s, x, (foot, v.mean(), v.min(), peak, rms, side)


if __name__ == "__main__":
    rng = np.random.default_rng(5)
    X = [rng.uniform(LOW, HIGH) for _ in range(STARTS)]
    for n, g in (C.OLD | C.NEW).items():
        x = np.array([g.get(k, 0) for k in C.NAMES]); X.append(x)
        X += [x + rng.normal(0, 1, 12) * (HIGH - LOW) * .1 for _ in range(6)]
    with mp.get_context("spawn").Pool(C.WORKERS) as pool:
        best = sorted(pool.map(score, X), key=lambda r: -r[0])[:12]
        for i in range(9):
            Y = [best[rng.integers(len(best))][1] + rng.normal(0, 1, 12) * (HIGH - LOW) * .11 * .82 ** i for _ in range(64)]
            best = sorted(best + pool.map(score, Y), key=lambda r: -r[0])[:12]
    s, x, r = best[0]
    print(f"{NAME}: {s:.1f}", " ".join(f"{n}={v:.2f}" for n, v in zip(C.NAMES, x)), "| foot lift %.1f mm, speed %.0f (least %.0f), servo peak %.2f A, lift rms %.2f, drift %.1f" % r, flush=True)
    f = C.HERE / "gaits-locked.json"
    g = json.loads(f.read_text()) if f.exists() else {}
    g[NAME] = dict(zip(C.NAMES, map(float, x)))
    f.write_text(json.dumps(g, indent=1))
