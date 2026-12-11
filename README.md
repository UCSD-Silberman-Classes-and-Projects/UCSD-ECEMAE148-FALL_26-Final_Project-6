# Team 6 Autonomous Soccer Bot (UCSD ECE/MAE 148, Fall 2026)
 
A ROS 2 robot car that finds a ball, scoops it into forklift-style forks, dribbles it around an opposing "player" cone and delivers it into a goal. Built by Team 6 on a Raspberry Pi 5 with an LD19 LiDAR, an OAK-D camera running a custom YOLO model, and a mechanical endstop switch that detects a captured ball.
 
> **Demo videos:** [approach and push, trial 1](https://www.youtube.com/watch?v=Zi9zK6TYGpQ) &nbsp;·&nbsp; [trial 2](https://www.youtube.com/watch?v=jkQzGk8CRpk) &nbsp;·&nbsp; [steering around the cone](https://www.youtube.com/watch?v=YCIn0lc04e8) &nbsp;·&nbsp; **Final presentation:** [PDF](docs/final_presentation.pdf) &nbsp;·&nbsp; More in [Resources](#resources)
 
<!-- TODO: add a photo of the robot here, e.g. ![Team 6 robot](docs/media/robot.jpg) -->
 
## Contents
 
- [What it does](#what-it-does)
- [The field](#the-field)
- [Hardware](#hardware)
- [Wiring](#wiring)
- [CAD and laser cutting](#cad-and-laser-cutting)
- [Software architecture](#software-architecture)
- [How the robot sees: LiDAR, camera, model and OpenCV](#how-the-robot-sees-lidar-camera-model-and-opencv)
- [Build and run](#build-and-run)
- [Watching it in Foxglove](#watching-it-in-foxglove)
- [Tuning](#tuning)
- [Offline simulation](#offline-simulation)
- [Known issues and next steps](#known-issues-and-next-steps)
- [Repository layout](#repository-layout)
- [Resources](#resources)
- [Team and credits](#team-and-credits)
 
## What it does
 
The robot runs one state machine:
 
`IDLE → SEARCH_BALL → APPROACH_BALL → CAPTURE_WAIT → DRIBBLE_TO_GOAL (⇄ AVOID_PLAYER) → DELIVERED → BACK_AWAY → DONE`
 
```mermaid
stateDiagram-v2
    direction LR
    [*] --> IDLE
    IDLE --> SEARCH_BALL: cmd start
    SEARCH_BALL --> APPROACH_BALL: ball seen 3 frames in a row
    APPROACH_BALL --> SEARCH_BALL: ball lost / missed up close
    APPROACH_BALL --> CAPTURE_WAIT: ball leaves view at bottom centre
    CAPTURE_WAIT --> SEARCH_BALL: no switch press in 8 s
    CAPTURE_WAIT --> DRIBBLE_TO_GOAL: switch pressed (captured)
    DRIBBLE_TO_GOAL --> AVOID_PLAYER: cone blocks the path
    AVOID_PLAYER --> DRIBBLE_TO_GOAL: cone beside or behind
    DRIBBLE_TO_GOAL --> DELIVERED: at the goal line
    DELIVERED --> BACK_AWAY: after 3 s
    BACK_AWAY --> DONE: 1.5 s reverse
    DONE --> [*]
```
 
1. **Find the ball.** The OAK-D runs the detection model on the camera itself. A steering PID puts the ball in the centre of the fork gap and a speed PID slows down as it gets close.
2. **Capture.** When the ball drops out of the bottom-centre of the frame, the car creeps straight and waits for the endstop switch. One press latches `captured = True` for the rest of the run.
3. **Avoid the player.** The camera finds the cone, which is matched to the nearest LiDAR cluster at the same bearing. If the cone's clearance circle blocks the path to the target, the car traces a circle around it until the cone is beside or behind it, then carries on.
4. **Score.** The LiDAR looks for two goal posts the known goal width apart. The axolotl (goalie marker on the goal line) seen by the camera confirms the direction. Close to the goal the car finishes on LiDAR alone and declares DELIVERED near the goal line or when something is in its lane ahead.
5. **Finish.** A short reverse brake pulse, a 3 s wait, then a pre-coded reverse.
 
Safety: the car stops if the camera (ball states) or the LiDAR (goal states) goes quiet for 0.5 s, on `cmd stop`, and on Ctrl-C.
 
## The field
 
Top view of the field the car plays on: the robot with its forks at the start, the cone (the opposing player to avoid), the ball, the axolotl that marks the goal, and the goal. The camera (OAK-D + model) sees what is in front of the car, and the LiDAR sees all the way around it.
 
![Team 6 field map](docs/media/field_map.png)
 
Measured sizes:
- Field about 2.5 m wide, on a grid of 20 in squares. The goal line is about 3.56 m from the start line.
- Goal mouth 140.6 cm between the posts. The posts are 2 in thick.
- Ball 4 in across. The cone is 52 mm wide at LiDAR height.
- Car 27.4 cm wide. Its rear is 42 cm behind the front axle.
 
The ball and the cone move between trials.
 
Layout rules from our trials:
- Keep the cone at least 0.8 m behind the ball when the two are in line, so the car has room to steer around it with the ball.
- The axolotl stands on the goal line inside the goal mouth. It is the camera's check that a pair of LiDAR posts is the real goal.
- The LiDAR scan plane is 13.4 cm high: it sees the cone and the goal posts but passes over the 4 in ball, so the ball is tracked by the camera only.
 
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
 
### Electrical layout
 
![Team 6 electrical layout](docs/media/electrical_layout.png)
 
Power runs from the 4S battery through the anti-spark switch to an XT60 Y-splitter: one branch feeds the VESC (drive motor), the other an XT30 Y-splitter that feeds the DC-DC converter (USB-C power for the Raspberry Pi) and the servo PDB (steering servo). The VESC and a Wi-Fi dongle plug into the Pi's USB ports, and the LiDAR (through its adapter), OAK-D Lite, GPS and controller connect through a USB hub.
 
### Capture limit switch
 
The limit switch (not drawn in the layout above) plugs straight onto the Pi's GPIO header with female jumpers (no soldering).
 
| Switch wire | Pi physical pin | Pi function |
|---|---|---|
| Red (power) | Pin 7 | GPIO4, driven HIGH by the code as a 3.3 V supply |
| Black (ground) | Pin 9 | GND |
| Green (signal) | Pin 11 | GPIO17, read by the code |
 
The switch reads **active-low**: the signal is HIGH when released and LOW when pressed (`SWITCH_ACTIVE_HIGH = False` in `soccer_brain.py`). The container must run with `--privileged` (the UCSD setup does) so it can reach the GPIO.
 
## CAD and laser cutting
 
### 3D-printed parts (`docs/cad/`)
 
| Part | File | Render |
|---|---|---|
| Camera mount (holds the OAK-D) | [camera_mount.stl](docs/cad/camera_mount.stl) | <img src="docs/cad/renders/camera_mount.png" width="220"> |
| Forklift base (frame and forks together) | [forklift_base.stl](docs/cad/forklift_base.stl) | <img src="docs/cad/renders/forklift_assembly.png" width="220"> |
| Forks only | [forklift_forks_only.stl](docs/cad/forklift_forks_only.stl) | <img src="docs/cad/renders/forks.png" width="220"> |
| Fork frame (back plate) | (part of `forklift_base.stl`) | <img src="docs/cad/renders/fork_frame.png" width="220"> |
 
Click any `.stl` file on GitHub to spin the model in 3D in the browser. The forks on the robot were later widened into a funnel by hand (about 19 cm at the tips, 8.5 cm at the throat), so they differ from the printed design.
 
### Laser-cut base plate (`docs/laser_cut/`)
 
All layers in one file: [base_plate_all_layers.svg](docs/laser_cut/base_plate_all_layers.svg) (3500 × 2000 viewBox). The layers stack and lock together with puzzle-piece fits. Layer pieces, from bottom to top:
 
| Bottom layer | Middle layer | Top layer |
|---|---|---|
| <img src="docs/laser_cut/layers/layer_1_bottom.png" width="260"> | <img src="docs/laser_cut/layers/layer_2_middle.png" width="260"> | <img src="docs/laser_cut/layers/layer_3_top.png" width="260"> |
 
## Software architecture
 
One ROS 2 `ament_python` package, `soccer_bot`, with two nodes plus a helper:
 
| Node / file | Role |
|---|---|
| `oakd_detector` (`soccer_bot/oakd_detector.py`) | Runs the model on the OAK-D. Publishes `/soccer/detections` (JSON: class, confidence, box, optional 3-D position) and an annotated `/oakd/rgb/compressed` preview. |
| `soccer_brain` (`soccer_bot/soccer_brain.py`) | Everything else: LiDAR clustering, goal finding, cone/LiDAR fusion and the avoidance circle, the capture switch on GPIO, the state machine, the PIDs and the drive output on `/cmd_vel`. Publishes `/soccer/state`, `/soccer/captured`, `/soccer/debug` and `/soccer/markers`. |
| `cmd` (`soccer_bot/cmd.py`) | Second-terminal helper: `start`, `stop`, `status`, `watch`, `press`, `release`. |
| `launch/bringup.launch.py` | One launch for a session: course LiDAR + VESC drivers, Foxglove bridge, detector and brain. |
 
 
```mermaid
flowchart LR
    subgraph SENSORS["Sensors"]
        CAM["OAK-D Lite camera<br/>runs the YOLO .blob"]
        LID["LD19 LiDAR<br/>360 deg, ~10 Hz"]
        SW["Endstop switch<br/>GPIO17, active-low"]
    end
    subgraph PERCEPTION["Perception"]
        DET["oakd_detector.py<br/>YOLO decode + OpenCV NMS<br/>per-class confidence"]
        LD["ld06 driver (course)"]
    end
    subgraph BRAIN["soccer_brain.py, 20 Hz"]
        CL["LiDAR clustering"]
        FU["Camera + LiDAR fusion<br/>cone, goal posts, axolotl"]
        SM["State machine"]
        PID["PID steering + speed"]
    end
    subgraph ACT["Actuation"]
        VT["vesc_twist_node (course)"]
        VESC["VESC<br/>drive motor + steering servo"]
    end
    CMD["ros2 run soccer_bot cmd<br/>start / stop / watch"]
    FOX["Foxglove<br/>camera boxes, /scan, markers"]
 
    CAM --> DET -->|"/soccer/detections (JSON)"| FU
    LID --> LD -->|"/scan"| CL --> FU
    SW -->|"GPIO"| SM
    FU --> SM --> PID -->|"/cmd_vel"| VT --> VESC
    CMD -->|"/soccer/start, /soccer/stop"| SM
    DET -->|"/oakd/rgb/compressed"| FOX
    SM -->|"/soccer/state, /soccer/debug, /soccer/markers"| FOX
```
 
The model file is not in this repository. See [models/README.md](models/README.md).
 
## How the robot sees: LiDAR, camera, model and OpenCV
 
The camera knows **what** an object is, and the LiDAR knows **exactly where** it is. The brain combines them.
 
```mermaid
flowchart TB
    subgraph CAMERA["Camera path (oakd_detector.py)"]
        C1["OAK-D Lite image<br/>640 x 640 network input"] --> C2["fredrick_detection.blob<br/>YOLO network runs ON the camera<br/>classes: ball, cone, goal, axolotl"]
        C2 --> C3["Raw outputs to the Pi<br/>decode_multihead_yolo()"]
        C3 --> C4["OpenCV cv2.dnn.NMSBoxes<br/>merges overlapping boxes, IoU 0.5"]
        C4 --> C5["Per-class confidence<br/>ball 0.45, others 0.50"]
        C5 --> C6["/soccer/detections<br/>label, confidence, box"]
        C4 --> C7["OpenCV draws boxes + JPEG<br/>/oakd/rgb/compressed for Foxglove"]
    end
    subgraph LIDAR["LiDAR path (soccer_brain.py)"]
        L1["/scan from the LD19"] --> L2["Points to robot frame<br/>LiDAR 53.6 mm ahead, 5.5 mm left"]
        L2 --> L3["Drop points on our own body"]
        L3 --> L4["Cluster: new object at every 12 cm gap<br/>centre, width, range, bearing"]
    end
    C6 --> B1["Box centre to bearing<br/>55 deg field of view"]
    B1 --> BALL["BALL: camera only<br/>bearing to steering PID kp 1.3 kd 0.15<br/>ball size to distance to speed 0.20-0.30<br/>bottom-centre of frame = capture"]
    B1 --> CONE["CONE: camera bearing +/- 8 deg<br/>picks the nearest LiDAR cluster<br/>LiDAR keeps tracking it beside the car"]
    L4 --> CONE
    B1 --> GOAL["GOAL: two LiDAR posts 140.6 +/- 15 cm apart<br/>must agree with the axolotl bearing<br/>up close: LiDAR-only finish"]
    L4 --> GOAL
```
 
| Object | Seen by | How the brain uses it |
|---|---|---|
| Ball | Camera (the LiDAR passes over it) | Box centre gives the bearing for the steering PID. The box width gives a distance (4 in ball, pinhole model) for the speed PID. When the ball drops out of the bottom-centre of the frame, the car creeps forward and waits for the switch. |
| Cone (opposing player) | Camera, then LiDAR | The camera says "cone at this bearing"; the nearest LiDAR cluster within 8° gives its exact position and width. The LiDAR keeps following it after it leaves the camera's view. If its clearance circle (cone radius + half the car + 6 cm) cuts the path, the car drives around it. |
| Goal | LiDAR, checked by camera | The LiDAR looks for two narrow clusters (posts) 140.6 cm apart. The axolotl's camera bearing must agree within 20°, so a random pair of objects isn't taken for the goal. When the axolotl fills the frame and then leaves it, the car finishes on LiDAR alone. |
| Axolotl | Camera | Goal marker: confirms the direction of the goal. |
 
**Where OpenCV comes in.** The YOLO network runs on the OAK-D itself. The Pi decodes its raw outputs and OpenCV's `cv2.dnn.NMSBoxes` (non-maximum suppression) merges overlapping boxes, so each object is reported once. OpenCV also draws the labelled boxes and JPEG-encodes the preview that Foxglove shows. Team 13 inspired the OpenCV checker idea.
 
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
  cad/                      3D-print STL files + renders
  laser_cut/                base plate SVG + layer pictures
  media/                    electrical layout, field map
  final_presentation.pdf    final presentation
analysis/                   field-layout simulation sweeps
models/README.md            where the detection model lives (not committed)
```
 
## Resources
 
| What | Link |
|---|---|
| Demo 1: approach and push (trial 1) | [YouTube](https://www.youtube.com/watch?v=Zi9zK6TYGpQ) |
| Demo 1: approach and push (trial 2) | [YouTube](https://www.youtube.com/watch?v=jkQzGk8CRpk) |
| Demo 2: steering around the cone | [YouTube](https://www.youtube.com/watch?v=YCIn0lc04e8) |
| Final presentation | [docs/final_presentation.pdf](docs/final_presentation.pdf) |
| Electrical layout | [docs/media/electrical_layout.png](docs/media/electrical_layout.png) (also shown under [Wiring](#wiring)) |
| CAD models (STL + renders) | [docs/cad/](docs/cad/), see [CAD and laser cutting](#cad-and-laser-cutting) |
| Laser-cut base plate (SVG + layer pictures) | [docs/laser_cut/](docs/laser_cut/) |
| Course website (UCSD ECE/MAE 148 instructions) | [Markdown-Instructions](https://ucsd-silberman-classes-and-projects.github.io/Markdown-Instructions/donkeysim.html#s3) |
 
## Team and credits
 
**Team 6**
 
| Name | Major |
|---|---|
| Sydney Peraza | MAE (Mechanical & Aerospace Engineering) |
| Sam Enriquez | ECE (Electrical & Computer Engineering) |
| Aryamaan Choudhury | MAE (Mechanical & Aerospace Engineering) |
| Kinish Sathish | ECE (Electrical & Computer Engineering) |
 
**Software credit:** the ROS 2 code base in this repository (the `soccer_bot` package, the offline simulation and the docs) was written with [Claude](https://www.anthropic.com/claude) by Anthropic. Team 6 set the requirements and design rules, took the measurements, and tested and tuned it on the robot.
 
**Inspiration:** thanks to Team 13 for the OpenCV idea inspiration.
 
UCSD ECE/MAE 148, Fall 2026. Thanks to the course staff, the [course website](https://ucsd-silberman-classes-and-projects.github.io/Markdown-Instructions/donkeysim.html#s3) and the [UCSD robocar framework](https://ucsd-silberman-classes-and-projects.github.io/Markdown-Instructions/index.html#s1) for the instructions, drivers and Docker setup.
 
## License
 
[MIT](LICENSE)
 