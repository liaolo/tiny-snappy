# Fewer motors: how it moves

Physics simulation only, nothing built. The final parts' shapes and masses are used, with the removed joints locked and 13.4 g taken off per motor.
Real parts for fewer motors would need redesigning. The exact shapes were checked for touching during all moves: none do, closest 0.5 mm.

| Motors | Mass | Walks | Turns L/R | Falls | Walking current, mean / peak | Peak torque | Works | Reduced | Lost |
|---|---|---|---|---|---|---|---|---|---|
| 22 | 675 g | 54 mm/s | 0.53 / 0.56 rad/s | 0 of 360 | 3.5 / 4.7 A (worst robot, any move 6.6) | 100% | 15 | - | - |
| 18 | 621 g | 51 mm/s | 0.49 / 0.41 rad/s | 0 of 360 | 3.0 / 4.1 A (worst robot, any move 6.1) | 100% | 12 | right, swing, wave | - |
| 16 | 595 g | 47 mm/s | 0.35 / 0.22 rad/s | 0 of 360 | 2.9 / 3.4 A (worst robot, any move 5.6) | 100% | 10 | left, dance, swing | right, wave |
| 14 | 568 g | 49 mm/s | 0.4 / 0.26 rad/s | 0 of 360 | 2.7 / 3.3 A (worst robot, any move 5.4) | 100% | 10 | left, right, dance, swing | wave |
| 12 | 541 g | 51 mm/s | 0.1 / 0.22 rad/s | 0 of 360 | 2.5 / 3.1 A (worst robot, any move 5.0) | 100% | 3 | backward, side_left, dance, swing | left, right, side_right, claws_up, claws_down, up_forward, wave, salute |
| 8 | 487 g | 84 mm/s | 0.64 / 0.63 rad/s | 0 of 192 | 2.9 / 3.4 A (worst robot, any move 4.6) | 100% | 6 | dance, swing | side_left, side_right, claws_up, claws_down, up_forward, wave, salute |

Peak torque is the share of a servo's stall torque in the worst instant of the walk on the as-designed robot; touchdowns reach the limit in every version.
"Works" is 80 % or more of the 22-motor figure, "reduced" 40 % or more. For dance and swing the legs keep their part.

Joints kept in each arm: 18 = turn, lift, claw. 16 = lift, claw. 14 = lift. 12 and 8 = none, claws resting on the floor.
Turn + elbow + claw was tried for 18: without the lift motor the claws are always up, and as they are its front feet it can then hardly turn (0.03 rad/s).
With 14, a claw motor instead of the lift made it fall every time. 8 uses a walk of our own in Sesame's order, found by a search. It is rough,
its feet slide more than a recorded walk's, and its higher speed is not a sign that it walks better.

Files: `film.py` (video), `sim.py` (numbers, `results.json`), `versions.py` (which joints), `gait8.py`, `arms.py`, `model.py`.

## After 18 motors were chosen

The table above only locks joints. The 18-motor robot now has its own movements (`../motion/build_18.py`): longer and higher steps, mirrored turns, and a new
wave, dance and swing. `check18.py` tests them, `extra18.py` tries uneven grip, ledges and ramps, `battery18.py` estimates the runtime, and `film18.py` makes
`tiny-snappy-18-motors.mp4`. Results: [../firmware/tiny-snappy-one/README.md](../firmware/tiny-snappy-one/README.md).

`SAVED=1 check18.py` runs the same test with the saved 18-motor 3D model itself (`saved18.py`: its shapes, weights and joints, 638 g). Results: `saved18.txt`, no
fall in 816 runs. `saved18.py` alone compares that model with the 3D model's figures: centre of mass 12 mm forward and 57 mm up, joint axes within 1 mm.
