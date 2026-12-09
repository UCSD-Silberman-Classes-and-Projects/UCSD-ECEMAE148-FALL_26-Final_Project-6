# Team 6 Autonomous Soccer Bot (UCSD ECE/MAE 148, Fall 2026)

A ROS 2 robot car that finds a ball, scoops it into forklift-style forks, dribbles it around an opposing "player" cone and delivers it into a goal. Built by Team 6 on a Raspberry Pi 5 with an LD19 LiDAR, an OAK-D camera running a custom YOLO model, and a mechanical endstop switch that detects a captured ball.

> **Demo video:** _TODO: add link_ &nbsp;·&nbsp; **Final presentation:** _TODO: add link_

<!-- TODO: add a photo of the robot here, e.g. ![Team 6 robot](docs/media/robot.jpg) -->

## Contents

- [What it does](#what-it-does)
- [Hardware](#hardware)
- [Wiring](#wiring)
- [Software architecture](#software-architecture)
- [Build and run](#build-and-run)
- [Watching it in Foxglove](#watching-it-in-foxglove)
- [Tuning](#tuning)
- [Offline simulation](#offline-simulation)
- [Known issues and next steps](#known-issues-and-next-steps)
- [Repository layout](#repository-layout)
- [Team and credits](#team-and-credits)

## What it does

The robot runs one state machine:

`IDLE → SEARCH_BALL → APPROACH_BALL → CAPTURE_WAIT → DRIBBLE_TO_GOAL (⇄ AVOID_PLAYER) → DELIVERED → BACK_AWAY → DONE`

1. **Find the ball.** The OAK-D runs the detection model on the camera itself. A steering PID puts the ball in the centre of the fork gap and a speed PID slows down as it gets close.
2. **Capture.** When the ball drops out of the bottom-centre of the frame, the car creeps straight and waits for the endstop switch. One press latches `captured = True` for the rest of the run.
3. **Avoid the player.** The camera finds the cone, which is matched to the nearest LiDAR cluster at the same bearing. If the cone's clearance circle blocks the path to the target, the car traces a circle around it until the cone is beside or behind it, then carries on.
4. **Score.** The LiDAR looks for two goal posts the known goal width apart. The axolotl (goalie marker on the goal line) seen by the camera confirms the direction. Close to the goal the car finishes on LiDAR alone and declares DELIVERED near the goal line or when something is in its lane ahead.
5. **Finish.** A short reverse brake pulse, a 3 s wait, then a pre-coded reverse.

Safety: the car stops if the camera (ball states) or the LiDAR (goal states) goes quiet for 0.5 s, on `cmd stop`, and on Ctrl-C.

## Hardware

| Part | Notes |
|---|---|
| Compute | Raspberry Pi 5, running the UCSD robocar Docker container (ROS 2 Jazzy) |
| LiDAR | LD19 (runs on the course `ld06` driver), publishes `/scan` at about 10 Hz |
| Camera | Luxonis OAK-D, runs the YOLO `.blob` on-device |
| Drive | VESC motor controller driven through `/cmd_vel` (course `vesc_twist_node`) |
| Battery | 4S |
| Capture sensor | Mechanical endstop limit switch inside the forks |
| Forks | Funnel-shaped forks (rebuilt Dec 6): about 19 cm wide at the rod tips, about 8.5 cm at the throat |

**Measured geometry** (origin = centre of the front axle, +x forward, +y left):

| Quantity | Value |
|---|---|
| Robot width | 27.4 cm |
| Rear-most point | 42 cm behind the front axle |
| LiDAR position | 53.6 mm forward, 5.5 mm left, 13.4 cm above the floor |
| Camera lens | 65 mm behind the front axle, centred, 22 cm above the floor |
| Original fork tips / gap | 18.2 cm ahead of the front axle / 8.8 cm gap (before the funnel rebuild) |
| Ball | 4 in (10.16 cm) diameter, below the LiDAR scan plane |
| Cone (player) | 52 mm wide at LiDAR height |
| Goal | 140.6 cm between the posts, posts 2 in thick |

## Wiring

The limit switch plugs straight onto the Pi's GPIO header with female jumpers (no soldering).

| Switch wire | Pi physical pin | Pi function |
|---|---|---|
| Red (power) | Pin 7 | GPIO4, driven HIGH by the code as a 3.3 V supply |
| Black (ground) | Pin 9 | GND |
| Green (signal) | Pin 11 | GPIO17, read by the code |

The switch reads **active-low**: the signal is HIGH when released and LOW when pressed (`SWITCH_ACTIVE_HIGH = False` in `soccer_brain.py`). The container must run with `--privileged` (the UCSD setup does) so it can reach the GPIO.

## Software architecture

One ROS 2 `ament_python` package, `soccer_bot`, with two nodes plus a helper:

| Node / file | Role |
|---|---|
| `oakd_detector` (`soccer_bot/oakd_detector.py`) | Runs the model on the OAK-D. Publishes `/soccer/detections` (JSON: class, confidence, box, optional 3-D position) and an annotated `/oakd/rgb/compressed` preview. |
| `soccer_brain` (`soccer_bot/soccer_brain.py`) | Everything else: LiDAR clustering, goal finding, cone/LiDAR fusion and the avoidance circle, the capture switch on GPIO, the state machine, the PIDs and the drive output on `/cmd_vel`. Publishes `/soccer/state`, `/soccer/captured`, `/soccer/debug` and `/soccer/markers`. |
| `cmd` (`soccer_bot/cmd.py`) | Second-terminal helper: `start`, `stop`, `status`, `watch`, `press`, `release`. |
| `launch/bringup.launch.py` | One launch for a session: course LiDAR + VESC drivers, Foxglove bridge, detector and brain. |

```
 OAK-D ──► oakd_detector ──/soccer/detections──┐
                                                ├─► soccer_brain ──/cmd_vel──► VESC
 LD19 ──► ld06 driver ──────────/scan──────────┤        ▲
 Limit switch ──► GPIO17 ───────────────────────┘        │
                              ros2 run soccer_bot cmd ───┘ (/soccer/start, /soccer/stop)
```

The model file is not in this repository. See [models/README.md](models/README.md).

## Build and run

These steps follow the [UCSD robocar setup guide](https://ucsd-silberman-classes-and-projects.github.io/Markdown-Instructions/index.html#s1): ROS 2 Jazzy inside the course Docker container, workspace `/home/projects/ros2_ws`, and the `build_ros2` / `source_ros2` aliases.

**1. Get the code into the workspace** (inside the container):
```bash
cd /home/projects/ros2_ws/src
git clone https://github.com/UCSD-Silberman-Classes-and-Projects/UCSD-ECEMAE148-FALL_26-Final_Project-6.git team6_soccer_bot
```

**2. Course config** (in `ucsd_robocar_hub2/ucsd_robocar_nav2_pkg/config/`):
- `car_config.yaml`: `ld06: 1`, `oakd: 0` (our detector needs the camera), `vesc_without_odom: 1`, other sensors `0`
- `node_config.yaml`: `all_components: 1`, `camera_nav_calibration: 0`, `camera_nav: 0`

**3. Build** (in one terminal only):
```bash
build_ros2
source_ros2
```

**4. Run.** Terminal 1 starts everything:
```bash
ros2 launch soccer_bot bringup.launch.py mode:=dry   # everything live, wheels held at 0
ros2 launch soccer_bot bringup.launch.py             # real run, waits for "cmd start"
```
Terminal 2 sends commands:
```bash
ros2 run soccer_bot cmd start    # begin a run
ros2 run soccer_bot cmd stop     # stop the wheels now
ros2 run soccer_bot cmd watch    # state, captured, switch, what is seen, every second
```
Launch options: `drivers:=false`, `foxglove:=false`, `autostart:=true`, `blob:=/path/other.blob`.

Do not `pip install` anything inside the container: upgrading depthai, numpy or OpenCV breaks `cv_bridge` and the course nodes.

## Watching it in Foxglove

Connect Foxglove to `ws://100.99.8.91:8765` (our Pi's address; use your own Pi's IP).

- **Image:** `/oakd/rgb/compressed` (boxes with class and confidence)
- **3D:** `/scan` and `/soccer/markers` (goal centre, avoidance circle, ball, state text)
- **Raw Messages:** `/soccer/debug`
- **Plot:** `/cmd_vel.linear.x` and `/cmd_vel.angular.z`

## Tuning

Every tunable value sits at the top of `soccer_bot/soccer_bot/soccer_brain.py` and `oakd_detector.py`, tagged so you can find it:
```bash
grep -n '#<pid'        soccer_bot/soccer_bot/*.py   # PID gains
grep -n '#<confidence' soccer_bot/soccer_bot/*.py   # detection thresholds
grep -n '#<measure'    soccer_bot/soccer_bot/*.py   # physical measurements
```
What we learned on the robot (details in [docs/TUNING.md](docs/TUNING.md)):
- Throttle below about 0.20 does not move the car with the ball; 0.10 does not move it at all. The current code uses 0.20 to 0.30.
- Ball steering kp 3.0 wobbled; kp 1.3 / kd 0.15 is the setting in this version.
- Straight-line trim lives outside this repo, in the course `ros_racer_calibration.yaml` (`straight_steering`, `steering_offset`).
- If the car sits still while dribbling, check `ros2 topic hz /scan` first: an unplugged LiDAR USB looked like a code bug.

## Offline simulation

A 2-D sim with stubbed ROS runs the real `soccer_brain.py` on any laptop (no ROS needed). It checks the state machine and geometry only, not physics.
```bash
python3 soccer_bot/test/sim_smoke_test.py             # cone in the path
python3 soccer_bot/test/sim_smoke_test.py no_cone
```
Field-layout sweeps are in [analysis/](analysis/README.md).

## Known issues and next steps

- The real full-lock turning radius has never been measured. `MIN_TURN_RADIUS = 0.25` is deliberately tighter than the car can turn, so avoidance circles are driven at full lock.
- Avoiding the cone has not been tested on the real field. The sim struggles when the cone sits 0.5 to 0.75 m straight behind the ball.
- The funnel forks' position relative to the front axle was read off a photo, not measured.
- The detector imports `decode_multihead_yolo()` from `/home/projects/model_test/test_oakd.py` in the course container, which is not part of this repo.
- `LIDAR_FORWARD_DEG`, `CAM_YAW_DEG` and `CAM_HFOV_DEG` are best guesses (see [docs/FIRST_LAUNCH_CHECKLIST.md](docs/FIRST_LAUNCH_CHECKLIST.md)).
- Not built: return to start, several players, celebration, status light.

## Repository layout

```
soccer_bot/                 ROS 2 package
  soccer_bot/               nodes: oakd_detector.py, soccer_brain.py, cmd.py
  launch/                   bringup.launch.py (use this), soccer.launch.py (nodes only)
  test/sim_smoke_test.py    offline 2-D sim
  start_foxglove.sh         stand-alone Foxglove bridge
docs/                       tuning notes, physical parameters, first-launch checklist, dev log
analysis/                   field-layout simulation sweeps
models/README.md            where the detection model lives (not committed)
```

## Team and credits

- _TODO: Team member name_ (role)
- _TODO: Team member name_ (role)
- _TODO: Team member name_ (role)
- _TODO: Team member name_ (role)

UCSD ECE/MAE 148, Fall 2026. Thanks to the course staff and the [UCSD robocar framework](https://ucsd-silberman-classes-and-projects.github.io/Markdown-Instructions/index.html#s1) for the drivers and Docker setup.

## License

[MIT](LICENSE)
