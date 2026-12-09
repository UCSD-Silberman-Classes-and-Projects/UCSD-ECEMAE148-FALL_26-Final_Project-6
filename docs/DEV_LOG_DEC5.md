# Team 6 soccer bot: day summary (Dec 4, 5 PM to Dec 5, 6:30 AM PST)

> **Development log, kept for the record.** It describes an on-robot edit chain from Dec 4-5 that the team later abandoned in favour of restarting from the original code (the version in this repo is that restart plus field tuning and the Dec 6 funnel forks). File paths like `soccer_bot_v1/...` and `staging/...` refer to our working folders, not to this repo.

Times are PST. "Current file" = `soccer_bot_v1/latest/soccer_brain.py` (1064 lines, your pasted file with all speeds lowered by 0.05 at 6:20 AM).

## 1. Where things stand

- **Works on the robot:** search, approach, capture (switch press), dribble to goal, and the 1 ft goal stop fired correctly once (5:10 AM log: `DRIBBLE_TO_GOAL -> DELIVERED, goal line within 0.30 m`).
- **Not yet seen on the robot:** the 3 s wait followed by back-away, anything with the cone, and the brake pulse.
- **Current speeds are 0.15 to 0.25.** At 0.15 the car stalled in DRIBBLE earlier tonight, so expect stalls until it goes back up (see section 3).

## 2. What was fixed today, and the catch with each

| # | Fix (time) | What it does | Drawback / trade-off |
|---|---|---|---|
| 1 | First full run (8:30 PM) | Ball steering kp 1.6 to 3.0 so it stopped running over the ball | kp 3.0 later wobbled; replaced by later tuning |
| 2 | Steering trim in `ros_racer_calibration.yaml` (~11 PM) | `straight_steering` -0.22 to -0.18, `steering_offset` -0.11 to -0.09 (backup `~/ros_racer_calibration.yaml.bak`) | Caused a violent jitter in one test and was restored to -0.22 at one point. **Check which value is in the yaml now.** Not part of soccer_brain.py, so it doesn't travel with the code |
| 3 | Ball steer PID 1.26 / 0.01 / 0.15 (12:30 AM), now kp 1.2 | Stopped the drift for a while; sweet spot 1.23 to 1.29 | ki 0.01 does almost nothing: the I term can add at most 0.003 of steering (ki × i_limit 0.3), so it can't cancel a steady left pull. kd 0.15 spikes because the PID runs at 20 Hz on a ~7 fps camera |
| 4 | Fork rebuild (2:30 AM onward) | Tapered wider mouth, passive bar over the side switch, zip-tie flexible guides | Ball can catch on the zip-tie tips (open error 3). LiDAR/fork measurements may be off a few mm |
| 5 | Switch latch during approach (3:10 AM, your request) | Any switch press in APPROACH_BALL counts as captured and goes straight to DRIBBLE; never re-checked | A bump (wall, cone) or a switch already pressed at start also counts as captured. If the ball rolls off later, the bot finishes the run without it. With `SWITCH_DEBOUNCE_S = 0.00`, one noisy reading is enough |
| 6 | Capture window 5.0 s, creep 2.0 s, debounce 0.00 | Shorter wait after a miss | Creeps 2 s then **sits still for 3 s** (the stop-go you saw). Presses slower than 5 s are lost |
| 7 | "Bot never drives forward" (3:47 AM) | Cause was the **LiDAR USB unplugged** (/scan empty, DRIBBLE sends 0/0 when LiDAR is stale) | Not a code fix. Whenever it sits still in DRIBBLE, run `ros2 topic hz /scan` first (should be ~10 Hz) |
| 8 | `captured:=true` start option | Brain parameter: start in DRIBBLE as if holding the ball, to test the goal half alone | Harmless when false. The zip's launch file doesn't pass it; `staging/launch/bringup.launch.py` does |
| 9 | Goalie stop (4:30 AM) | In the final LiDAR-only approach, DELIVERED when anything in its own lane is < 0.40 m ahead, or 3 s after the axolotl leaves the frame | Any object in the lane (post, wall) triggers it. The 3 s timer can declare DELIVERED short of the goal |
| 10 | 1 ft goal range, checked first (4:40 AM) | DELIVERED once the front axle is within 0.30 m of the goal line between the posts, even with the axolotl still in frame | The ball centre sits ~0.13 m ahead of the axle, so at 0.30 m the ball is still ~17 cm short of the line unless the zip-tie guides carry it. Only works when the goal comes from the LiDAR (`goal_src` lidar, lidar+cam or memory) |
| 11 | Steering cap near the goal (4:55 AM) | Steering limited to ±0.30 within 0.80 m of the aim point (angle error blows up up close) | Can't fix a big misalignment in the last 0.8 m; it may clip a post instead |
| 12 | Trust LiDAR goal within 0.8 m (5:10 AM) | Up close, LiDAR goal accepted even if it disagrees with the axolotl bearing | Clutter near the goal could be taken as the goal |
| 13 | Brake pulse (5:16 AM) | 0.25 s of reverse at the start of DELIVERED, because 0 throttle only coasts on the VESC (confirmed only soccer_brain publishes /cmd_vel) | Now 0.15 strength; may be too weak to stop, or too sharp and pop the ball out. Not yet confirmed on the robot |
| 14 | Smaller cone circle (5:43 to 5:52 AM) | `MIN_TURN_RADIUS` 0.70 to 0.20, `AVOID_MARGIN` 0.15 to 0.08, trigger 1.2 | Driven circle is now 0.25 m, almost certainly tighter than the car can turn (real full-lock radius likely 0.6 to 0.7 m, never measured). Steering will sit at full lock and swing wide. Untested |
| 15 | Ball retry 1.0 m / 4.0 s back-off, search after 1.0 s | Backs off further to line up again; gives up on a lost ball sooner | 4 s of reversing is long. Giving up after 1 s means more full-lock-left search snaps (see open error 1) |
| 16 | Doubled file fixed (6:03 AM) | `~/soccer_brain.py` on the Pi had the code pasted twice (2118 lines); the second copy won, so edits seemed not to apply | Check after every copy: `grep -c "^PID_STEER_BALL" <file>` must print 1. Always rebuild, because ROS runs the `install/` copy |

## 3. Open errors

### 3.1 Left drift upon bootup
- **What we know:** wheels sit centred at launch (IDLE sends steer 0) and shift left the moment `cmd start` is sent. Later you saw the drift happen while locked on to the ball (APPROACH_BALL). It came back after the 6:20 AM speed drop.
- **Likely causes, most likely first:**
  1. **SEARCH_BALL full-lock left.** Every run starts in SEARCH_BALL, which steers full left until the ball is seen in 3 frames in a row. If the detection flickers, the wheels snap left first.
  2. **Steady mechanical/trim pull vs a PID with no real I term.** ki 0.01 is effectively 0 (see fix 3), so the car settles with the ball slightly off-centre and slides left. Low speeds (0.15) make trim errors show more.
  3. **Camera yaw** (`CAM_YAW_DEG = 0.0` never measured) or OAK-D depth offset putting the ball's bearing slightly left.
  4. False AVOID_PLAYER (full lock with no cone), seen once earlier tonight.
- **Next check (one run, container tab 2):** `ros2 topic echo /soccer/debug --full-length`, watch `state`, `cmd_steer`, `ball_bearing_deg` (+ = left):
  - `cmd_steer` ~0 but car curves left: trim. Nudge `straight_steering` in small steps and rebuild.
  - `cmd_steer` positive with `ball_bearing_deg` ~0 or negative: PID/camera. Set `CAM_YAW_DEG` to the bearing shown with the ball dead ahead, or try ki 0.3.
  - `state` SEARCH_BALL at the start: the search snap. Send start only after the detector prints `raw: ball` steadily.
- **Separating test:** `ros2 topic pub --times 40 -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.25}}"` with only the VESC launch running. Curves left: mechanical/trim. Straight: code.

### 3.2 Jittering / jerking forward when in blind ball detection state
- **Likely causes:**
  1. **Throttle at the deadband.** When the ball leaves the bottom of the view, CAPTURE_WAIT creeps at `CAPTURE_CREEP_SPEED = 0.15`, and close to the ball the approach runs at `BALL_MIN_SPEED = 0.15`. 0.15 is below what moves the car with the ball, so the motor cogs and lurches.
  2. **Creep then dead stop:** creep 2.0 s, then 0 throttle until 5.0 s, then search (forward/reverse 3-point turns). This reads as stop-go.
  3. **Camera-stale stops:** if the detector skips frames for 0.5 s, approach sends 0/0 for that moment.
  4. Steering D spikes (kd 0.15 on a 7 fps camera) add a twitch.
- **What to try:** `MIN_MOVE_THROTTLE = 0.20`, `CAPTURE_CREEP_SPEED = 0.22` to 0.25; `CAPTURE_CREEP_S = CAPTURE_WINDOW_S` (e.g. 4.0 / 4.0) to remove the dead stop. `ros2 run soccer_bot cmd watch` shows state, thr and notes such as `camera stale` while it jerks.

### 3.3 Ball caught on the end of the flexible fork part loses speed and can't push the passive lever
- **Cause:** mechanical first. The zip-tie tips bend and grab the ball, and at 0.15 creep there's no spare push to get past them and press the lever. CAPTURE_WAIT also drives straight with no steering, so an off-centre ball stays off-centre.
- **Mechanical options:** shorten or stiffen the zip-tie tips, angle them outward as a funnel, tape over the ends so they're smooth, or lighten the lever / move it further in.
- **Code options:** raise `CAPTURE_CREEP_SPEED` (0.22 to 0.25) and `BALL_MIN_SPEED`; better centring so the ball hits the middle (the zip's `BALL_MIN_STEER` was not in your file; measure `CAM_YAW_DEG`).

### 3.4 After the button press: go to goal, stop at 1 ft, wait 3 s, back up. Never seen; it either stops completely or veers off
- **Facts from the logs:** DELIVERED did fire on time once (5:10 AM), but Ctrl-C came 1.3 s later, before the 3 s wait ended, so back-away could not have shown. I found no log that reached `DELIVERED -> BACK_AWAY` or `BACK_AWAY -> DONE`.
- **"Stops completely" candidates:**
  - It *is* in DELIVERED: the 3 s wait is a full stop by design. Wait at least 5 s before stopping the run.
  - LiDAR stale (USB) gives 0/0 in DRIBBLE.
  - Too weak to move with the ball: `DRIBBLE_SPEED 0.20`, `GOAL_SEARCH_SPEED 0.15` (0.15 stalled before), `BACK_SPEED 0.20`.
- **"Veers off" candidates:**
  - Goal not found: dribble turns at 0.6 steer while searching for the goal, which looks like veering away.
  - Goal only from the camera (`goal_src cam`): the 1 ft check is skipped and it keeps steering at the axolotl.
  - Coasting after DELIVERED (before the brake pulse was added).
  - PID_STEER_GOAL is still the original 1.1 / 0 / 0.10, never tuned on the robot. PID tuning can help the approach, but it won't fix the cases above.
- **Next check:** run with `captured:=true` (needs the staging launch file) and the ball held, let it run 10 s past DELIVERED, and grep the launch log for `->`. Watch `goal_src`, `note`, `cmd_throttle` in `/soccer/debug`. If BACK_AWAY appears but the car doesn't move, raise `BACK_SPEED` to 0.25 to 0.30.

### 3.5 Cone hasn't been tested yet
- **Current settings:** clearance radius = cone half-width 0.026 + car half-width 0.137 + `AVOID_MARGIN` 0.08 = 0.24 m. Driven circle = max(0.24, `MIN_TURN_RADIUS` 0.20 + 0.05) = **0.25 m**. Avoiding starts at 1.2 m.
- **Risk:** the car can't drive a 0.25 m circle. Measure first: drive one full-lock circle, halve the diameter, set `MIN_TURN_RADIUS` to that.
- **Test plan:** dry run first and check the cone marker in Foxglove; keep the cone ≥ 1.5 m from the goal line and ≥ 0.5 m from the ball (sim limits); watch for false `AVOID_PLAYER` when no cone is present (the detector has reported `cone` in runs before).

## 4. Every change from the original file to the current one

**Baseline:** `soccer_brain.py` inside `soccer_bot_v1/team6_soccer_bot.zip` (Dec 4, 2:53 AM), the last full package shipped. The very first version (ball kp 1.6) was overwritten and isn't saved anywhere. `staging/soccer_brain_first_success.py` is the file from the first full run (8:30 PM): it equals the zip except kd 0.12 and none of the zip's "false delivered" guards or `BALL_MIN_STEER` (rows marked † below). Your current file came from that older line, so † rows were never on the robot.

**To restore ground-up:** copy either file as `soccer_brain.py` into the container (`docker cp`, then `build_ros2 && source_ros2`). Re-apply the yaml trim separately if needed.

### Settings

| Setting | Original (zip) | Current | Why it changed |
|---|---|---|---|
| MIN_MOVE_THROTTLE | 0.20 | 0.15 | Speeds -0.05 (6:20 AM, your request) |
| SEARCH_SPEED | 0.20 | 0.15 | same |
| BALL_MAX_SPEED | 0.30 | 0.25 | same |
| BALL_MIN_SPEED | 0.20 | 0.15 | same |
| CAPTURE_CREEP_SPEED | 0.20 | 0.15 | same |
| DRIBBLE_SPEED | 0.25 | 0.20 | same |
| AVOID_SPEED | 0.22 | 0.17 | same |
| GOAL_SEARCH_SPEED | 0.20 | 0.15 | same |
| BACK_SPEED | 0.25 | 0.20 | same |
| BALL_CENTER_BAND_DEG / BALL_MIN_STEER † | 5.5° / 0.45 | removed | Never in your file |
| BALL_RETRY_DIST | 0.7 | 1.0 | Your edit: back off from further out |
| BALL_RETRY_BACK_S | 2.0 | 4.0 | Your edit: longer back-off |
| BALL_SEARCH_AFTER_S | 2.0 | 1.0 | Your edit: search sooner |
| CAPTURE_WINDOW_S | 8.0 | 5.0 | Shorter wait after a miss |
| CAPTURE_CREEP_S | 1.5 | 2.0 | Creep longer before stopping |
| SWITCH_DEBOUNCE_S | 0.05 | 0.00 | Short presses were missed |
| GOAL_REACQUIRE_DEG, GOAL_CLOSE_KEEP_S/RANGE, GOAL_NEW_MIN_RANGE, DELIVER_MIN_DRIBBLE_S † | 70 / 8.0 / 1.2 / 0.8 / 3.0 | removed | Never in your file (false-delivered guards) |
| GOAL_REACHED_RANGE_M | 0.10 | 0.30 | 1 ft goal stop |
| BRAKE_S / BRAKE_SPEED | none | 0.25 / 0.15 | Brake pulse (was 0.20, then -0.05) |
| GOAL_CLOSE_M / GOAL_CLOSE_STEER | none | 0.80 / 0.30 | Near-goal steering cap; also used for "trust LiDAR goal up close" |
| GOALIE_STOP_X / FINAL_PUSH_S | none | 0.40 / 3.0 | Goalie stop |
| AVOID_MARGIN | 0.15 | 0.08 | Smaller cone circle |
| AVOID_TRIGGER_RANGE | 1.2 | 1.2 | Went to 0.9, back to 1.2 |
| MIN_TURN_RADIUS | 0.70 | 0.20 | Smaller cone circle (unmeasured) |
| PID_STEER_BALL | kp 3.0, ki 0.0, kd 0.20 (first run: kd 0.12) | kp 1.2, ki 0.01, kd 0.15 | Drift/wobble tuning |
| PID_SPEED_BALL, PID_STEER_GOAL, PID_AVOID, AVOID_RADIUS_GAIN | 0.12 / 1.1, 0, 0.10 / 1.4, 0, 0.10 / 1.5 | unchanged | |

### Code blocks

| Where | Original | Current | Why |
|---|---|---|---|
| `__init__` | params `mode`, `autostart` | adds `captured` (default false) | Test the goal half without the ball |
| `start_run()` | always SEARCH_BALL | `captured:=true` jumps to DRIBBLE_TO_GOAL | same |
| `reset_run()` | has `captured_t`, `goal_cam_chain`, `goal_confirmed` † | removed; adds `final_lidar_t` | Guards never in your file; timer for FINAL_PUSH_S |
| `find_goal_lidar()` | `plausible()` filter, LiDAR-only needs prior camera confirmation, 70° re-acquire limit † | removed; track-gate check only when `final_lidar` | Older line |
| `update_goal()` | agree angle widens up close (up to 35°) †; sets confirmed/chain | fixed 20°, but any LiDAR goal < 0.8 m accepted; records `final_lidar_t` | DELIVERED fired late up close |
| `step()` CAPTURE_WAIT | sets `captured_t` | doesn't | Older line |
| `step()` DELIVERED | 0 throttle for 3 s | reverse at BRAKE_SPEED for first 0.25 s | Car coasted past the stop |
| `approach_ball()` | switch only counted with the ball at bottom centre (goes to CAPTURE_WAIT); BALL_MIN_STEER floor † | any press = captured, straight to DRIBBLE; no steer floor | Your latch request |
| `front_block()` | none | new: nearest LiDAR object in the car's own lane | Goalie stop |
| `dribble()` | DELIVERED only after goal confirmed + camera chain + 3 s dribble, checked after goal search | 1) 1 ft goal check first; 2) goalie stop / 3 s push; 3) steering cap within 0.8 m | Ran over the goalie, stopped short, veered at the goal |
| Formatting | | blank lines added between settings | Editor paste, no effect |

### Outside soccer_brain.py
- `ros_racer_calibration.yaml`: `straight_steering` -0.22 / `steering_offset` -0.11 originally; -0.18 / -0.09 tried; backup `~/ros_racer_calibration.yaml.bak` in the container.
- `staging/launch/bringup.launch.py`: zip launch + `captured` argument.
- Hardware: tapered fork mouth, passive bar over the switch, zip-tie guides.

### Speed history (for reference)
0.20-0.30 (start) → 0.30-0.40 (11 PM) → 0.20-0.30 (1:15 AM) → 0.15-0.25 (2:30 AM, stalled in DRIBBLE) → 0.20-0.30 (3:25 AM) → creep/ball 0.25 (5:52 AM) → your 6 AM file 0.20-0.30 → **0.15-0.25 now** (6:20 AM).
