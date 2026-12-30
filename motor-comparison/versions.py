"""Which joints each version keeps. Arm joints: 0 turn, 1 lift, 2 elbow, 3 wrist, 4 claw. Angles in degrees, left side."""
import json
from pathlib import Path

import numpy as np

_g = Path(__file__).with_name("gait8.json")
_g = json.loads(_g.read_text()) if _g.exists() else dict(km=-141, kr=-141)

SIGN = {"L": [1, 1, 1, 1, 1], "R": [-1, 1, -1, -1, -1]}


def arms(free, **fixed):
    return dict(free=free, fixed={int(k[1]): np.radians(v) for k, v in fixed.items()}, legs=3)


CANDIDATES = {                                     # the angles come from a search (see README.md)
    "22": arms((0, 1, 2, 3, 4)),
    "18": arms((0, 1, 4), j2=-25, j3=-40),          # no elbow, no wrist
    "16": arms((1, 4), j0=-50, j2=-25, j3=-40),
    "14": arms((1,), j0=-50, j2=-25, j3=-40, j4=-14),
    "12": arms((), j0=-43, j1=-55, j2=7, j3=-82, j4=0),   # claws on the floor: they are its front feet
    "8": arms((), j0=-43, j1=-55, j2=7, j3=-82, j4=0) | dict(legs=2, knee={"M": np.radians(_g["km"]), "R": np.radians(_g["kr"])}),
    # tried and dropped
    "18 lift+elbow+claw": arms((1, 2, 4), j0=-35, j3=-55),
    "18 turn+elbow+claw": arms((0, 2, 4), j1=-165, j3=-24),
    "16 elbow+claw": arms((2, 4), j0=-56, j1=-168, j3=-22),
    "14 claw": arms((4,), j0=-53, j1=-165, j2=-52, j3=-30),
    "12 raised": arms((), j0=-53, j1=-165, j2=-52, j3=-30, j4=-14),
}


def locked(v):
    """{'LF_J3': rad} for both sides."""
    out = {f"{s}F_J{k}": a * SIGN[s][k] for s in "LR" for k, a in v["fixed"].items()}
    if v["legs"] == 2:
        out |= {f"{s}{l}_J2": a * (1 if s == "L" else -1) for s in "LR" for l, a in v["knee"].items()}
    return out
