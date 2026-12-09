# Analysis: offline field simulation

These scripts run the real `soccer_brain.py` against a stubbed ROS in a simple 2-D world (no ROS needed). They check the state machine and geometry only: real tyres, ball contact and sensor noise are not modelled.

| File | What it does |
|---|---|
| `field_sim/field_sim.py` | One run on our field layout. Ball, cone and goal positions come from the env vars `BX BY CX CY GX` (metres). |
| `field_sim/grid.py` | Runs `field_sim.py` over a 3x3x3x3 grid of ball and cone positions (81 runs) and reports clean scores, cone hits and out-of-bounds runs. Add `-v` to list failures. |
| `field_sim/variant.py` | Copies a brain file with some constants changed, e.g. `python3 variant.py in.py out.py MIN_TURN_RADIUS=0.5`, to compare settings. |
| `cone_placement_sim.py` | Earlier version of the sim used to sweep cone placements. |

Run from the repository root:
```bash
python3 analysis/field_sim/grid.py soccer_bot/soccer_bot/soccer_brain.py      # slow: 81 runs
BX=1.27 BY=0 CX=2.54 CY=0 GX=3.56 python3 analysis/field_sim/field_sim.py soccer_bot/soccer_bot/soccer_brain.py
```

Result that set `MIN_TURN_RADIUS`: 73/81 clean scores at 0.25 m vs 58/81 at 0.70 m. Remaining failures had the cone 0.5 to 0.75 m straight behind the ball.
