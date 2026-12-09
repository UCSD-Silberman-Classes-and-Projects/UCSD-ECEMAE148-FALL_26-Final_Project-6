# Tuning notes

Values below are the ones in `soccer_bot/soccer_bot/soccer_brain.py` in this repo (the Dec 6 "funnel forks" version), and what we learned on the robot while getting there.

## Current settings

| Group | Setting | Value | Why |
|---|---|---|---|
| Speeds | `MIN_MOVE_THROTTLE`, `SEARCH_SPEED`, `BALL_MIN_SPEED`, `GOAL_SEARCH_SPEED` | 0.20 | Below about 0.20 the car stalls with the ball; 0.10 does not move it at all |
| | `BALL_MAX_SPEED` | 0.30 | |
| | `DRIBBLE_SPEED`, `BACK_SPEED`, `CAPTURE_CREEP_SPEED` | 0.25 | Slow enough to keep the ball in the forks, strong enough to push it up the funnel |
| | `AVOID_SPEED` | 0.22 | |
| Ball steering | `PID_STEER_BALL` | kp 1.3, ki 0.0, kd 0.15 | kp 3.0 wobbled on the robot |
| | `BALL_CENTER_BAND_DEG` / `BALL_MIN_STEER` | 7.5° / 0.30 | Ball outside the middle of the frame always gets some steering |
| Goal steering | `PID_STEER_GOAL` | kp 1.5, kd 0.10, full lock allowed | Small field: the goal is close, so tight turns are needed |
| Capture | `CAPTURE_CREEP_S` / `CAPTURE_WINDOW_S` | 3.0 s / 8.0 s | Creep long enough to push the ball up the funnel to the switch |
| | `SWITCH_DEBOUNCE_S` | 0.05 s | |
| Avoidance | `MIN_TURN_RADIUS` / `AVOID_MARGIN` | 0.25 m / 0.06 m | Field sim: 73/81 clean layouts at 0.25 vs 58/81 at 0.70 |
| | `PLAYER_MAX_WIDTH` | 0.25 m | A real run matched the cone to a 1.8 m LiDAR object; wider clusters are now ignored |
| Goal | `GOAL_REACHED_RANGE_M` | 0.15 m | Delivered when the front axle is this close to the goal centre |
| | `FRONT_STOP_X` / `FRONT_STOP_GOAL_M` | 0.40 m / 1.2 m | Near the goal, anything in our lane closer than 0.40 m counts as delivered, so the car stops instead of ramming the goal |
| | `BRAKE_S` / `BRAKE_SPEED` | 0.25 s / 0.20 | Zero throttle only coasts on the VESC, so DELIVERED starts with a short reverse pulse |

## Field this was tuned for

20 in (0.508 m) carpet squares. From the start: 2 free rows, a 2x3-square ball zone, a 2x3-square cone zone, 1 row before the goal line (goal line about 3.56 m from the start), and 1 free column each side (field about ±1.27 m wide). Keep the cone at least 0.8 m behind the ball when they are in line.

## Lessons from on-robot tuning

- **Speed changes in small steps.** We went from 0.20-0.30 to 0.30-0.40 and down to 0.15-0.25; 0.15 stalled while dribbling. 0.20-0.30 was the reliable range.
- **Steering trim is outside this repo.** `straight_steering` and `steering_offset` in the course `ros_racer_calibration.yaml`. Back it up before editing.
- **A tiny ki does nothing.** With `i_limit` 0.3, ki 0.01 adds at most 0.003 of steering, so it cannot cancel a steady pull.
- **kd is noisy** because the control loop runs at 20 Hz and the camera at about 7 fps.
- **Check the sensors before the code.** When the car sat still in DRIBBLE, the LiDAR USB was unplugged. Run `ros2 topic hz /scan` (about 10 Hz expected).
- **`ros2 topic echo` truncates** `/soccer/debug`: add `--full-length`.
- **Always rebuild** after editing: ROS runs the copy in `install/`.

## Workflow that worked

1. `mode:=dry` first, check Foxglove (boxes, scan, markers).
2. One change at a time, logged with the time and the result.
3. Keep versions in git branches or commits instead of renamed copies of `soccer_brain.py`.
