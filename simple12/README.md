# 12-servo Snappy: does it work? (simulation only)

Nothing here has been built or measured. The legs, hips and arm positions are the CAD agent's look draft of 29 December 2026; other shapes come from the
18-servo model. Currents are estimates from data-sheet figures and include 0.5 A for the camera board.

- `results.txt`: 24 varied robots per movement (servo strength 70 to 115 %, floor grip 0.35 to 1.1, trims, balance), several weights.
- `knees.png`: how three knee angles look, on the 18-servo model's parts.
- `robot12.py` the model, `search12.py` finds walks (`gaits-cad.json`), `check12.py` tests them. Example, after which the numbers match `results.txt`:
  `../.venv/bin/python check12.py -141 high 525 2.3 0 "525 0"` (knee, claws up, grams, current limit, centre of mass forward, gait set).
- It reads the 18-servo mesh file `b18.json` from the session's scratch folder (`SAVED18=` for another place), and Snappy's model in `.work/`.
- `GEO=old` with `gaits-old.json` is the first round, on the 18-servo leg lengths.

## Second draft

`draft2.json` holds the CAD agent's second draft, every part with its printed weight; `draft2.py` makes the physics model from it. Results: `results-draft2.txt`.

- `GEO=draft2 ../.venv/bin/python check2.py moves main` (also `other`, `thirsty`; `gaps main`; `balance main`). `search12.py` with `GEO=draft2` finds the walks in `gaits-draft2.json`.
- main: feet rise about 6 mm forward, slow turn. other: about 9 mm forward, and a quicker turn that slides its feet.
- Rules the walks rely on: claws held at 160 to 180 while walking, middle hips no further than 26 degrees forward (the drawing allows 30), and it stops in the walking
  crouch, then straightens the rear legs, then the middle ones. Straightening while stepping drew up to 4 A.
