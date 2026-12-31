"""The bank-friendly walks under doubt.  python race2.py"""
import sys

import race

if __name__ == "__main__":
    C = {}
    for f in ("L3", "L36", *sys.argv[1:]):
        p, pw, o = race.saved(f)
        for nm, q in (("lag 40", {}), ("lag 60", dict(lag=60)), ("lag 40, play 2", dict(play=2.0)), ("heavy motor insides", dict(rotor=5e-4)), ("servos draw 1.5x", dict(hungry=1.5)), ("slippery floor 0.4", dict(grip=.4)),
                      ("steer to guessed line", dict(line_="guess")), ("slide learned once", dict(learn=True)), ("steer by seen marker", dict(line_="seen")), ("no motion chip", dict(chip=False))): C[f"{f} {nm}"] = (p, pw, o | dict(lag=40) | q)
    race.go(C)
