# How the code handles physical measurements we never had

> **Snapshot from Dec 4.** Written for an earlier version of `soccer_brain.py`; line numbers and some values (for example `MIN_TURN_RADIUS`, now 0.25) have changed. Search for the constant name instead. Current values: [TUNING.md](TUNING.md).

**Version read:** `team6_soccer_bot.zip` saved 2026-12-04 06:05 UTC (sha256 starts `89e455b9`). Line numbers are for `soccer_bot/soccer_bot/soccer_brain.py` unless marked `oakd_detector.py`. If the zip has been republished since, search for the constant name or its `#<measure: "...">` tag instead of trusting the line number.

## The short answer

Nobody gave us the cone size, robot length, LiDAR height, goal width and so on. So the code was written in a way that leans on those numbers as little as possible, and every number it does need is a **named placeholder** you overwrite once you measure:

1. **All of them sit in one block at the top**, lines 96–119 (geometry) plus a few in the goal and avoidance blocks (lines 137, 148). Each real-world measurement is tagged `#<measure: "...">`; pure guesses about hardware are tagged `ASSUMPTION`. `FIRST_LAUNCH_CHECKLIST.md` section B is the fill-in sheet for them.
2. **One reference point for everything** (lines 26–29): the origin is the centre of the front axle on the chassis centre line, +x forward, +y left. Every sensor is placed relative to that, so you measure each offset once with a tape measure.
3. **Measure live where possible instead of trusting a constant.** The cone's width and position come from the LiDAR at run time, the ball's distance comes from the OAK-D's stereo depth, and capture is decided by the endstop switch, not by geometry. The constants are mostly fallbacks and filters.
4. **Placeholders were picked to be the size of a typical 1/10-scale course car and a classroom soccer setup**, not from your robot. Treat every value below as a guess until you have replaced it.

## Parameter by parameter

Impact: 🔴 a wrong value can make a mission step fail outright · 🟡 changes behaviour noticeably · 🟢 cosmetic or self-correcting.

### Things you asked about

**LiDAR height off the ground: not in the code at all (🔴 physically).**
The LD19 gives a flat 2D slice, and the code only ever uses x/y in that slice (`lidar_to_robot`, lines 356–360). So there is no height constant to set. But the height decides *what exists* for the robot:
- Goal posts and the cone are only seen if they cross the scan plane. If the LiDAR sits above a short cone, the cone is invisible to LiDAR and avoidance falls back to the camera-only estimate (line 471).
- The cone is narrower at LiDAR height than at its base, so its LiDAR width is smaller than the base width (that is fine, see the cone entry).
- If the LiDAR is lower than the top of the ball, a loose ball on the field shows up as a ~ball-sized LiDAR blob. It could be mistaken for a goal post (posts are any blob ≤ `POST_MAX_WIDTH`, line 510) or followed as the cone after the real cone leaves view (line 481). The ball held in the forks is hidden by `SELF_BOX`.
- How to measure: floor to the middle of the LD19's spinning window. Then check the posts and cone are taller than that, and write it down next to `POST_MAX_WIDTH` on the checklist (line 42 of the checklist already has a blank for it).

**Robot length / distance behind the robot: `SELF_BOX = (-0.30, 0.30, -0.20, 0.20)`, line 108 (🟡).**
This is the only place the robot's length matters. It is a box in the robot frame (x from 0.30 m behind the front axle to 0.30 m ahead, y ±0.20 m). LiDAR hits inside it are thrown away (lines 375–379), so the robot does not "see" its own chassis, wires, forks or the held ball.
- Too small: parts of your own robot (rear bumper, battery, the ball in the forks) appear as obstacles right next to you. Most of the logic ignores things behind the axle, but a blob beside the robot can be picked up as a goal post or as the cone being tracked.
- Too big: a real cone or post that gets very close is deleted from the scan.
- The reverse at the end (`BACK_AWAY`, lines 629–631, `BACK_TIME_S` 1.5 s at line 141) is blind and timed; robot length is not used there, so make sure the space behind is clear.
- How to measure: rear-most point to front axle (negative x), front of the forks plus a held ball (positive x), widest point left and right. Add 2–3 cm each way. Verify in Foxglove: with the robot alone on the floor, no LiDAR blobs should appear touching it.

**Cone dimensions: `CONE_DEFAULT_WIDTH = 0.20`, line 119 (🟢 to 🟡).**
Mostly *not* needed. When the camera sees the cone, `fuse_player` (lines 457–471) finds the LiDAR blob at the same bearing and uses that blob's **measured** width (line 469). The constant is only used:
- when no LiDAR blob matches, so the camera position is used with this width (line 471), and
- as a size filter while tracking the cone on LiDAR alone: blobs wider than 3 × 0.20 = 0.6 m are ignored (line 481).
The avoidance circle radius is `cone width / 2 + ROBOT_HALF_WIDTH + AVOID_MARGIN` (line 491), about 0.41 m with the placeholders. A wrong guess here moves that by half the error, which `AVOID_MARGIN` absorbs.
- Note: the comment on line 119 says "base width" but the checklist says "width at LiDAR height". **Use the width at LiDAR height**, since that is what the LiDAR measures in the normal case.

### Robot and sensor mounting

| Constant (line) | Placeholder | What depends on it | If it's wrong | How to measure |
|---|---|---|---|---|
| `LIDAR_X`, `LIDAR_Y` (97–98) | 0.10, 0.00 m | Shifts every LiDAR point into the robot frame (line 360) | 🟡 Everything shifts by the error. Matters most for the goal stop, which only has a 0.10 m threshold. | Tape from the front axle centre to the LD19's spin centre |
| `LIDAR_FORWARD_DEG`, `LIDAR_CLOCKWISE` (99–100) | 0°, False | Rotates/mirrors the scan (line 359) | 🔴 Wrong = the world is rotated or left/right flipped; goal and cone are in the wrong place | Box 1 m ahead, then to the left; checklist lines 31–32 |
| `CAM_X`, `CAM_Y` (101–102) | 0.15, 0.00 m | Ball/cone/goal positions from the OAK-D (line 435) | 🟢 Positions shift a few cm | Tape to the centre of the OAK-D colour lens |
| `CAM_YAW_DEG` (103) | 0° | Bearing of everything the camera sees (line 430) | 🟡 A few degrees off makes the robot approach the ball off-centre | Ball dead ahead at 1 m; `/soccer/debug` bearing should read ≈0 |
| `CAM_HFOV_DEG` (104) | 69° (ASSUMPTION, OAK-D colour spec) | Bearing from box position, only used when depth is missing (lines 430, 437) | 🟢 Rarely used with the blob, since the OAK-D gives full x/y/z | Leave it unless bearings look stretched |
| Camera height and tilt | not in code | The code treats OAK-D Z as forward distance (line 435) and ignores height. Also decides where the ball leaves the frame (`BOTTOM_ZONE_Y` 0.80, line 670) | 🟡 A steep downward tilt makes distances read slightly long; a different height moves where the ball "leaves at bottom centre" | Push the ball slowly into the forks by hand and note the box bottom edge when it disappears; set `BOTTOM_ZONE_Y` a bit below that |
| `ROBOT_HALF_WIDTH` (107) | 0.16 m | Avoidance radius (line 491) | 🟡 Too small = forks clip the cone | Widest point including forks, divided by 2 |
| `FORK_CENTER_Y` (105) | 0.00 m | Where the robot aims the ball (line 650) | 🟡 Off by more than ~half the fork gap = ball hits a fork arm | Tape from centre line to the middle of the fork gap |
| `FORK_TIP_X` (106) | 0.25 m | **Not used by the logic**; only explains the goal-stop value in the comment at line 138 | 🟢 None directly | Tape from front axle to fork tips |
| Fork gap width | not in code | Capture is decided by the endstop switch, not geometry | n/a | Only needs to be wider than the ball |

### Field objects

| Constant (line) | Placeholder | What depends on it | If it's wrong | How to measure |
|---|---|---|---|---|
| `GOAL_WIDTH` (113), `GOAL_WIDTH_TOL` (114) | 1.00 m ± 0.15 | LiDAR goal detection: two posts this far apart, or one solid object this wide (lines 516, 520) | 🔴 **Pure guess and the biggest risk.** If the real goal is not 0.85–1.15 m, the LiDAR never finds it and the bot circles with "goal not found - searching" | Tape between the inner edges of the posts at LiDAR height |
| `POST_MAX_WIDTH` (115) | 0.15 m | A blob this narrow or narrower can be a post (line 510) | 🔴 Thicker posts are never accepted as posts | Post thickness + 3–5 cm |
| `GOAL_REACHED_RANGE_M` (137) | 0.10 m | Stop when the goal centre is this close to the front axle (line 682) | 🟡 Too big = stops before the ball crosses; too small = drives through or never triggers | Start with `FORK_TIP_X − BALL_DIAMETER/2` minus a little, then tune on the field |
| `BALL_DIAMETER` (112) | 0.20 m | **Only the size of the Foxglove ball marker** (line 807) and the comment at line 138 | 🟢 Cosmetic | Calipers or tape |
| `AVOID_MARGIN` (148) | 0.15 m | Extra clearance in the avoidance radius (line 491) | 🟡 A choice, not a measurement | Raise it if the bot passes too close |
| Cluster gap `gap=0.12` (390) | 0.12 m, hardcoded | LiDAR points further apart than this start a new object | 🟢 Objects closer than 12 cm merge into one | Leave it |
| `DEPTH_MIN_MM` (`oakd_detector.py` 115) | 150 mm | OAK-D gives no depth closer than this | 🟢 Expected: the last stretch into the forks uses "ball left the frame at bottom centre" instead | Leave it |

## Not modelled at all (worth knowing)

- **Turning radius.** The avoidance circle is ~0.41 m with the placeholders. If your car cannot turn that tight at full lock, it will swing wider than planned and the controller pulls it back in over a few seconds. Raise `AVOID_MARGIN` if it clips the cone on the first pass.
- **Car length and wheelbase** are not used except through `SELF_BOX`.

## Priority for tonight

1. `LIDAR_FORWARD_DEG` and `LIDAR_CLOCKWISE` (orientation of the whole world).
2. `GOAL_WIDTH` and `POST_MAX_WIDTH` (goal detection).
3. LiDAR height vs post, cone and ball heights (what the LiDAR can see).
4. `SELF_BOX` (no phantom objects stuck to the robot).
5. `FORK_CENTER_Y`, `ROBOT_HALF_WIDTH`, `GOAL_REACHED_RANGE_M`; the rest can wait.
