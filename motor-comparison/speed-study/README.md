# How fast can Tiny Snappy go?

Simulation only. Nothing was built or measured. The locked firmware and design were not changed.
All numbers: 24 varied robots that no search used, 649 g with wires, electronics included, 40 ms motor delay.

| Walk | 2 m, from the crouch | Speed | Average A | Peak A, usual / worst | Time over 3 A / 3.6 A |
|---|---|---|---|---|---|
| L3, my simulation | 15.8 s | 130 mm/s | 2.5 | 3.1 / 3.5 | 3% / 0% |
| L3, project simulation | 15.4 s | 133 mm/s | 2.7 | 3.6 / 4.3 | 20% / 1% |
| L3 at 0.8 pace, project simulation | 20.6 s | 99 mm/s | 2.5 | 3.4 / 4.2 | 9% / 0% |
| L36, my simulation | 9.9 s | 211 mm/s | 3.2 | 3.7 / 4.0 | 79% / 6% |
| L36, project simulation | 9.3 s | 228 mm/s | 3.5 | 4.2 / 5.0 | 95% / 43% |

The outside sprint's 14.3 s includes about 6 s of getting up; its walking part takes about 8 to 9 s.

- `proposal.json`: settings. `firmware-sprint/`: a copy of the firmware that has them as separate ways of walking, see its README.
- `today-vs-sprints.mp4`: today's walk, Gentle walk, Sprint (L3) and the fast sprint (L36).
- `race2.py` doubts (delay, play, draw, floor, steering), `race3.py` / `race3.txt` springs, balance, toes, motors, supplies.
- `suspension.py`: shocks at the lift shaft. `projectsim.py`: the same walks in the project's own simulation. `touch.py`: collisions.

## Which sprint is more stable? L3 (`stable.py`, `stable.txt`)

32 unseen robots, own simulation, 661 g. No robot fell with either.

| | L3 | L36 |
|---|---|---|
| Worst tilt on a flat floor, 3.6 A supply | 10.8 deg | 6.7 deg |
| Worst tilt after a 0.6 N s sideways push | 10.4 deg | 26.1 deg |
| Worst tilt over a 5 mm edge | 11.3 deg | 16.1 deg |
| Body touches the floor or edge there | 0 of 32 | 10 of 32 |
| Speed left with soft toes | 114 of 136 mm/s | 147 of 217 mm/s |

At a 5 mm edge at least one robot of the 32 got stuck with either. L36 is a little calmer on a flat floor.

## The 3 A walk (night of 2026-12-31)

Design `next-model-2026-12-31-f`, 661 g with wires. Peak = mean over 20 ms, electronics included. Forward, 100 unseen robots (400 to 499), usual / worst:

| Walk | Own simulation | Project simulation | Over 3 A, project |
|---|---|---|---|
| Gentle walk | 33 mm/s, 2.19 / 2.53 A | 34 mm/s, 2.39 / 2.92 A | 0 of 100 |
| Usual, robots 500 to 599 | 35 mm/s, 2.50 / 2.98 A | 37 mm/s, 2.80 / 3.87 A | 31 of 100 |

One more robot (of 24, 200 to 223) reached 3.03 A with Gentle walk. Turning, backward, standing up and claws down still pass 3 A in a few robots: `designs/*/result.txt`.

Repeat everything on another design (with `SCRATCH` set to an empty folder of your own):
`SCRATCH=/some/empty/folder ../../.venv/bin/python -B retest.py ../../simple12/next-model-NAME quick=quickforward turn=i32t back=i32b [bank=112]`

The tools' own options and file names still say `quick` for Gentle walk.

- `judge.py`, `judge100.py`: unseen robots. `huntpeak.py`, `blend.py`: the searches. `same.py`: is the usual walk still the same? `crossing.py`, `hips.py`: exact shapes.
- `shock.py`, `shock-*.txt`: springy feet, drops and edges. They replace the shock numbers of `suspension.py`, whose floor is not a true spring.
