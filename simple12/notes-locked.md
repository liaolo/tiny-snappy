# Walking test of the locked look (simulation only)

Nothing here has been built or measured. Shapes, joints and printed weights come from `locked-look-2026-12-29/page-files`, saved as `design-locked.json`.

- `results-locked.txt`: every table. `gaits-locked.json`: the retuned walks (`slide turn` is the one to use for turning). `gaits-draft2.json` still holds the old ones.
- `check-locked.py` makes the tables, `search-locked.py` finds walks, `pinch-gaps-locked.py` maps claw openings. Each starts with how to run it.
- Current = estimate for 12 servos + 0.5 A for the camera board, sound and Wi-Fi + 0.25 A for the screen.

Rules the results rely on: middle hips at most 26 degrees forward; claws up while walking; sit with thighs at 60 degrees up, not 85; 1.5 s per pair of legs when sitting
or getting up; after a walk, leave the crouch one foot at a time; open a claw fully only up to 140 degrees of arm roll (150 leaves 2.4 mm), 18 at most straight up, one claw
at a time, and keep the other shut.

Three more rules, from the full collision check of the design (2026-12-30). Hips: + = foot back, - = foot forward. Lifts: + = thigh up. The same numbers left and right.

1. A middle hip never goes backward past 0 (tested -26 to 0) while a rear hip is below -4 degrees.
2. Above 27 degrees of rear hip, that leg's lift stays at 55 degrees or less. At 27 or below, at 80 or less.
3. Only one claw is open at a time: two open claws hit each other.

`firmware/tiny-snappy-12/motion.h` enforces all three at its very last step, on what goes to the servos, also on the way from one pose to another, and for servos that lag behind.
No command can get around them. `firmware/tests/logic_test.cpp` tests them.
