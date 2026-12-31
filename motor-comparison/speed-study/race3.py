"""Every retuned variant, on robots no search has seen.  python race3.py"""
import race
import fast

if __name__ == "__main__":
    C = {}
    for f in "L3 L3again L3feel L3spring L3both L3toe L3toespring L3wide L3B L3C L3D L3E L36 L36again L36spring L36toe L36toespring L5 L5spring LB5 LC5 LD5 LE5 L6V LC6 LD6".split():
        if (fast.HERE / f"sprint-{f}.json").exists(): p, pw, o = race.saved(f); C[f"{f} ({pw})"] = (p, pw, o | dict(lag=40))
    for f in ("L3C", "L3D", "L5", "LC5", "LD5"):
        if (fast.HERE / f"sprint-{f}.json").exists(): p, pw, o = race.saved(f); C[f"{f} ({pw}) draws 1.5x"] = (p, pw, o | dict(lag=40, hungry=1.5))
    race.go(C)
