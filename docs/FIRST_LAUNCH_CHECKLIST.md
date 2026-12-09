# First-launch checklist (Team 6 soccer bot)

> **Written before the first run (Dec 4).** Defaults quoted here may differ from the current code (for example `MIN_TURN_RADIUS` is now 0.25). Current values: [TUNING.md](TUNING.md).

Fill in every blank, put the number into the named constant (search for its `#<measure: "...">` tag), and keep this sheet with the robot. **Origin** for every robot measurement is the centre of the front axle on the chassis centre line. **+x is forward, +y is left.** Measure in metres.

## A. Software and connection (before touching the car)

| ✔ | Check | How | Value |
|---|---|---|---|
| ☐ | Container starts and ROS 2 is sourced | `docker start finale_fredrick && docker exec -it finale_fredrick bash`, `source_ros2`, `echo $ROS_DISTRO` (jazzy) | distro: ____ |
| ☐ | ROS_DOMAIN_ID set to your team number (not 0) | `echo $ROS_DOMAIN_ID` in every terminal | ____ |
| ☐ | Package builds | `build_ros2` with no errors (if `--symlink-install` fails: `pip3 install --break-system-packages "setuptools<80"`) | |
| ☐ | Offline logic test passes | `python3 src/team6_soccer_bot/soccer_bot/test/sim_smoke_test.py` ends `state=DONE` | |
| ☐ | Model present | `ls /home/projects/shared_models/fredrick_detection.*` shows the `.blob` (and a `.json` if you have one) | .json? Y / N |
| ☐ | Class order right | Detector log `Model ... input WxH labels: [...]`. **Without a .json**, hold up each object and confirm the box label is right; if labels are swapped, fix `FALLBACK_LABELS`. If boxes are nonsense, the model needs anchors (YOLOv5/v7): get the export `.json`. | input: ____ |
| ☐ | Course config | `car_config.yaml`: `ld06: 1`, `oakd: 0`, `vesc_without_odom: 1`. `node_config.yaml`: `camera_nav_calibration: 0`, `camera_nav: 0`. Then `build_ros2`. | |
| ☐ | OAK-D seen in container | `python3 -c "import depthai as d; print(d.Device.getAllAvailableDevices())"` | |
| ☐ | Versions untouched | `python3 -c "import depthai, cv2, numpy; print(depthai.__version__, cv2.__version__, numpy.__version__)"` → `3.12.2 4.10.0 1.26.4` | |
| ☐ | Detector starts | `ros2 run soccer_bot oakd_detector`: log shows `YOLO setup applied: [...]` and `detector XX fps`; `ros2 topic echo /soccer/detections` shows boxes when the ball is in view | fps: ____ |
| ☐ | LiDAR topic and rate | with `all_nodes.launch.py` running: `ros2 topic hz /scan` (LD19 ≈ 10 Hz) and `ros2 topic echo /scan --once \| grep frame_id` | Hz: ____ frame: ____ |
| ☐ | Drive node listening | `ros2 node info /vesc_twist_node` lists `/cmd_vel` as a subscription | |
| ☐ | foxglove_bridge installed | `ros2 pkg prefix foxglove_bridge` (else `apt install -y ros-jazzy-foxglove-bridge`) | |
| ☐ | Foxglove connects | `ws://100.99.8.91:8765` | |
| ☐ | Detector frame rate | detector log `detector XX fps` ≥ 10 | fps: ____ |
| ☐ | Foxglove image rate 15–30 fps | Foxglove topic list / `ros2 topic hz /oakd/rgb/compressed` | fps: ____ |

## B. Physical measurements (`#<measure>` tags in `soccer_brain.py`)

**Already entered (measured 2026-12-04):** goal width 140.6 cm, ball 4 in (10.16 cm), cone at LiDAR height 52.45 mm, fork gap 8.8 cm, fork tips 18.2 cm ahead of the front axle, robot width 27.4 cm, LiDAR 53.6 mm forward / 5.5 mm left, camera 65.15 mm behind / centred / 22 cm high. Also: LiDAR height 13.4 cm (above the ball, so the LiDAR never sees it; the posts and cone must be taller than 13.4 cm), posts 2 in, forks 1.7 cm off the floor and 3.1 mm thick, rear 42 cm behind the front axle. **Still to measure:** `LIDAR_FORWARD_DEG`, `LIDAR_CLOCKWISE`, `CAM_YAW_DEG`, `CAM_HFOV_DEG`, `GOAL_REACHED_RANGE_M`, `MIN_TURN_RADIUS`. The fork gap is narrower than the ball, so the ball rides on the arms. Check that it still reaches and presses the switch.

| ✔ | Constant | What to measure | Value |
|---|---|---|---|
| ☐ | `LIDAR_X`, `LIDAR_Y` | LiDAR spin centre from origin | x: ____ y: ____ |
| ☐ | `LIDAR_FORWARD_DEG` | Put a box 1 m dead ahead and run `ros2 topic echo /scan --once`; find the angle of the shortest ranges. In dry mode `/soccer/debug.nearest_front.bearing_deg` should read about 0. | ____ ° |
| ☐ | `LIDAR_CLOCKWISE` | Move the box to the LEFT. `nearest_front.y` must become **positive**. If it goes negative, set True. | T / F |
| ☐ | `CAM_X`, `CAM_Y` | OAK-D lens centre from origin | x: ____ y: ____ |
| ☐ | `CAM_YAW_DEG` | Ball 1 m dead ahead → `/soccer/debug.ball_bearing_deg` should be about 0. Enter the offset if not (+ = camera points left). | ____ ° |
| ☐ | `FORK_CENTER_Y` | Middle of the fork gap from the centre line | ____ |
| ☐ | `FORK_TIP_X` | Fork tips ahead of origin | ____ |
| ☐ | Fork inner gap | Must be > ball diameter, with a margin | ____ |
| ☐ | `ROBOT_HALF_WIDTH` | Widest point incl. forks / 2 | ____ |
| ☐ | `SELF_BOX` | Box around chassis + forks + **held ball** (x min/max, y min/max). In dry mode with the ball in the forks, nothing should show up as a goal/player marker. | ____ |
| ☐ | `BALL_DIAMETER` | Ball | ____ |
| ☐ | `GOAL_WIDTH` | Inner post-to-post distance | ____ |
| ☐ | `POST_MAX_WIDTH` | Post thickness (+ a few cm). Posts must be tall enough to cross the LiDAR scan plane. | post: ____ LiDAR height: ____ |
| ☐ | `CONE_DEFAULT_WIDTH` | Cone width **at LiDAR height** | ____ |
| ☐ | `AVOID_MARGIN` | Extra clearance you want around the cone | ____ |
| ☐ | `MIN_TURN_RADIUS` (default 0.70 m) | On the floor, drive a slow full circle at full left lock with `ros2 topic pub -r 10 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.1}, angular: {z: -1.0}}"` and measure the circle's radius at the front axle (half the diameter). Repeat at full right lock and enter the larger one. The bot never circles the cone tighter than this + 5 cm. | ____ m |
| ☐ | `GOAL_REACHED_RANGE_M` | Distance from the front axle to the goal line (between the posts) at which the held ball is over the line. Hold the ball in the forks and push the car until the ball just crosses, then measure from the front axle back to the line. Delivered fires anywhere along the line between the posts, not only at the centre. | ____ |
| ☐ | Axolotl placement | Axolotl on the goal line at the goal centre, tall enough for the camera. Note `GOALIE_CLOSE_AREA`: the box area (fraction of the frame) just before it leaves view. | area: ____ |

## C. Drive calibration (car on a stand, wheels off the ground)

| ✔ | Constant | Check | Value |
|---|---|---|---|
| ☐ | Course calibration done | `ros_racer_calibration.yaml` → `vesc_twist_node`: `straight_steering`, `max_left/right_steering`, `zero/min/max_throttle`, `max_potential_rpm` set with the course calibration GUI | |
| ☐ | `STEER_SIGN` (default −1) | With the car still on the stand: `mode:=run`, put a ball to the LEFT, start. Wheels must turn LEFT. If they turn right, set +1. | +1 / −1 |
| ☐ | `THROTTLE_SIGN` | Wheels must spin FORWARD toward the ball (or fix `throttle_polarity` in the course yaml) | +1 / −1 |
| ☐ | Speed range | `ros2 topic pub -r 10 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.2}}"` then `x: 0.3`: the car must move at 0.2, both must be slow, and differ. The code's speeds sit in 0.20–0.30 (0.10 did not move the car on the first run). If `min_throttle` ≈ `max_throttle`, every speed is the same. | |
| ☐ | `MIN_MOVE_THROTTLE` (now 0.20) | On the floor with the ball in the forks: smallest throttle that moves the car | ____ |
| ☐ | Reverse works | `BACK_AWAY` really goes backwards (some ESCs need brake then reverse) | |
| ☐ | Back-away distance | `BACK_SPEED` × `BACK_TIME_S` leaves the ball and clears the goal | ____ m |
| ☐ | Emergency stop | `/soccer/stop` and Ctrl-C both stop the wheels at once | |
| ☐ | Battery | Charged; note voltage, since speeds/PIDs change with it | ____ V |

## D. Capture switch

| ✔ | Check | How | Value |
|---|---|---|---|
| ☐ | Wiring | red → pin 7 (GPIO4, driven HIGH), black → pin 9 (GND), green → pin 11 (GPIO17). Board LED lights when powered. | |
| ☐ | Container sees GPIO | No "GPIO unavailable" error in the brain log | |
| ☐ | Polarity | `ros2 topic echo /soccer/switch_raw`: **false** released, **true** pressed. If inverted, flip `SWITCH_ACTIVE_HIGH`. Measured: the raw pin is HIGH when released, so the default is now `SWITCH_ACTIVE_HIGH = False`. | |
| ☐ | The ball actually presses it | Roll the ball in by hand: it must press the lever every time without bouncing out | 10/10? ____ |
| ☐ | Capture window | Time from the ball leaving the camera view to the switch press at creep speed: well under `CAPTURE_WINDOW_S` (8 s) | ____ s |

## E. Perception (`#<confidence>` tags; run `mode:=dry`, watch Foxglove)

| ✔ | Check | Target |
|---|---|---|
| ☐ | Ball detected steadily at 0.5, 1, 2, 3 m | no flicker; else lower `ball` / raise lighting. Ghosts → raise `ball`. |
| ☐ | Ball leaves at **bottom centre** | Push the car slowly onto the ball: log shows `ball left view at bottom centre`. If not, adjust `BOTTOM_ZONE_Y` / `BOTTOM_ZONE_HALF_W`. |
| ☐ | Cone detected and fused | `/soccer/debug.player.src` = `cam+lidar` at 0.5–2 m, red circle on the cone in the 3D panel |
| ☐ | Goal found by LiDAR | `goal_src` = `lidar+cam` facing the goal from 1–4 m; green marker on the goal centre |
| ☐ | No false goals | Turn away from the goal: `goal_src` must not say `lidar` on walls/chairs. If it does, set `GOAL_ALLOW_SOLID = False` and/or tighten `GOAL_WIDTH_TOL`. |
| ☐ | Axolotl handoff | Drive toward the goal by hand: log shows `Axolotl left the frame up close -> LiDAR-only final approach` |
| ☐ | Lighting | Test in the demo room/time of day; note conditions | ____ |

## F. Field setup for the first real run

- ☐ Clear area at least 2 m beyond each object; no walls or chair legs within `GOAL_WIDTH` ± tol of the goal.
- ☐ Start: ball 1–1.5 m ahead, goal 3–5 m away. The cone can go anywhere (before or after the ball, on or off the line), with two limits from the sim: keep it at least **0.5 m from the ball**, and if it sits in the middle, straight in front of the goal, keep it at least **1.5 m out from the goal line** (off to one side it can be closer). Also keep bags and table legs away from the ball: two objects about a goal-width apart can look like a goal to the LiDAR. The code now ignores such a "goal" unless the axolotl confirmed it, but a clear field is safer. Closer than that there is no room for a car with a 0.7 m turning circle to get round it.
- ☐ One person on the stop command, and one ready to catch the car.
- ☐ First runs at the default (slow) speeds. Raise speeds only after a clean run, then retune `steer_goal` and `avoid_circle`.

## G. Tuning order (after the first clean run)

1. `steer_ball` (kp first; add kd if it wobbles) → 2. `speed_ball` → 3. `steer_goal` (keep it gentle so the ball stays in) → 4. `avoid_circle` + `AVOID_RADIUS_GAIN` → 5. speeds.
