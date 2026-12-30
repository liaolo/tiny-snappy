# Where the movements come from

    Snappy's policies and planners, in its own simulator  ->  record.py       ->  raw/*.npz
    raw/*.npz                                             ->  build_clips.py  ->  ../firmware/tiny-snappy/clips.h, servo-map.h

`config.py` has the size (`SCALE`), the weight and the servo's figures; `servo_wiring.py` says which plug each servo is in.
For the 18-servo version, `build_18.py` turns `data/clips.json` into `../firmware/tiny-snappy-one/clips.h`, `servo-map.h` and `data/clips18.json`;
`../motor-comparison/check18.py` tests it on 24 varied robots.

After changing any of them:

```sh
.venv/bin/python motion/build_clips.py     # data/report.json: every joint's use against its servo's reach
tests/run.sh                               # limits, joins between movements, pulses, eyes
.venv/bin/python motion/check_clash.py     # do limbs touch? (boxes the size of the CAD's limbs)
SPEED=0.7 .venv/bin/python motion/check_sim.py      # does it stay up, how fast, how hard do the servos work?
.venv/bin/python motion/check_robust.py    # 24 varied robots at 674 and 700 g: who falls, torque, current
SPEED=0.7 .venv/bin/python motion/check_getup.py    # getting up from its back
```

These three use `tests/build/host_test`, which `tests/run.sh` makes. `TINY_MASS` and `TINY_SCALE` try
another weight or size without editing.

## What build_clips.py does

- Time is scaled by sqrt(SCALE): a smaller body falls and swings that much faster.
- Loops are closed by fitting harmonics to several strides, so the last frame runs into the first.
- What asks for more than 6.28 rad/s (60 % of an MG90S's listed speed) is slowed. The jump still asks for 11.8 for a
  moment, and the player limits it.
- Each servo's middle goes where 180 degrees cover the most used movements.
- Hips are turned a few degrees (`SPREAD`), because small limbs are chunkier than Snappy's.
- With the claws up the middle knees bend 28 degrees more (`UP_STANCE`), which halves the load on the middle hips. The claws-up march is
  slowed to 80 %, and made the same left and right (`RESHAPE`): as recorded it drifts to one side.
- Gaits were recorded at about 60 % of Snappy's full command: at full, Snappy's own limbs touch.

## Recording again

Only needed to change what was recorded; `raw/` is already here. It takes a copy of Snappy's repository in `.work/snappy`:

1. `cp -R reference/snappy-and-harambot .work/snappy`, then `.venv/bin/python motion/fetch_snappy_cad.py .work/snappy` for the
   CAD files that Git LFS leaves out.
2. Build its CAD as its README says, which makes the MuJoCo model in `robots/crab-hd1910-hang/out/mjcf`.
3. The salute and jump policies follow reference motions that are not in the repository. Its own planners make them, in
   `robots/crab-hd1910-hang/analysis/`: `salute.py --user`; `jump_search.py`, then `jump_replay.py vertical --reference jump`. For the
   backflip and barrel roll: `flip_search.py`, then `flip_replay.py --reference`. Create `gym/bundles/crab-hd1910-hang` first.
4. `.venv/bin/python motion/record.py`

The backflip and barrel roll are recorded but not used. The policies fail on the regenerated references, and at this size the
robot ended upside down even with ideal servos.

## Not known

The servo figures are listings (1.8 kg cm, 0.1 s for 60 degrees), and friction, weight and current are estimates. Nothing here has
been measured on a robot.
