#!/usr/bin/env python3
"""
Team 6 Autonomous Soccer Bot -- mission brain (one node does sensing fusion,
the state machine, PID control, the capture switch and the VESC output).

Mission (from the Team 6 spec):
  IDLE -> SEARCH_BALL -> APPROACH_BALL -> CAPTURE_WAIT -> DRIBBLE_TO_GOAL
       (-> AVOID_PLAYER -> DRIBBLE_TO_GOAL) -> DELIVERED (wait) -> BACK_AWAY -> DONE

  * Ball:   OAK-D finds the ball, its position is computed, and the bot steers so
            the ball lands between the forks. When the ball leaves the camera view
            from the bottom-centre of the frame the bot creeps straight and waits up
            to CAPTURE_WINDOW_S for the endstop switch. One press latches
            `captured = True` for the rest of the run.
  * Player: the cone is found by the camera, matched to a LiDAR cluster, and given
            an avoidance radius. If that circle blocks the straight line to the goal
            the bot traces the circle until the cone is directly beside it and the
            goal line is clear, then resumes.
  * Goal:   LiDAR finds the goal (two posts a known width apart, or a solid object of
            that width) and the bot aims at its centre. The axolotl (goalie) seen by
            the OAK-D checks the direction. Once the axolotl gets big and leaves the
            frame the bot finishes on LiDAR only, and the goal counts as reached when
            its centre is within GOAL_REACHED_RANGE_M.
  * Finish: stop, wait DELIVER_WAIT_S, then a pre-coded reverse (no sensors).

Coordinate frame used everywhere in this file ("robot frame"):
  origin = the point every *_X / *_Y offset is measured from. Use the centre of
  the FRONT AXLE on the chassis centre line, and measure everything from there.
  +x forward, +y LEFT, angles in radians, positive = counter-clockwise (left).
  Steering command: +1 = full LEFT, -1 = full RIGHT.  Throttle: +1 fwd, -1 rev.

Hand-tuning markers:   #<pid: "...">   and   #<confidence: "...">
Physical measurements: #<measure: "..."> (see FIRST_LAUNCH_CHECKLIST.md)
Guesses to confirm:    ASSUMPTION
"""

import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String, Bool, Float64
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, Point
from visualization_msgs.msg import Marker, MarkerArray

# =============================================================================
# SETTINGS
# =============================================================================

# ---------------- topics (UCSD robocar stack: /scan in, /cmd_vel out) ---------
TOPIC_SCAN = "/scan"                    # LD19 driver output
TOPIC_DETECTIONS = "/soccer/detections"  # from oakd_detector.py
TOPIC_CMD_VEL = "/cmd_vel"              # OUTPUT_MODE "twist"
TOPIC_VESC_DUTY = "/commands/motor/duty_cycle"   # OUTPUT_MODE "vesc"
TOPIC_VESC_ERPM = "/commands/motor/speed"
TOPIC_VESC_SERVO = "/commands/servo/position"

# ---------------- drive output ------------------------------------------------
# "twist": geometry_msgs/Twist on /cmd_vel for the course's vesc_twist_node
#          (UCSD guide: "accepts /cmd_vel ... that is all that is required").
#          linear.x = throttle (-1..1), angular.z = steering (-1..1).
#          The course calibration uses -1 = LEFT, +1 = RIGHT for steering, the
#          opposite of this file (+1 = left), hence STEER_SIGN = -1 below.
#          Speed limits come from ros_racer_calibration.yaml (vesc_twist_node
#          max_throttle / min_throttle / max_potential_rpm), so throttle here is
#          a fraction of that range. ASSUMPTION: confirm on the stand.
# "vesc":  talk to vesc_driver directly (duty or erpm + servo position).
OUTPUT_MODE = "twist"
STEER_SIGN = -1.0         #<measure: "steer_sign">  -1 for the course twist node (+1 = right there); flip if a ball on the LEFT turns the wheels RIGHT
THROTTLE_SIGN = 1.0       #<measure: "throttle_sign"> flip to -1.0 if +throttle drives BACKWARD
VESC_MOTOR_MODE = "duty"  # "duty" or "erpm"
VESC_MAX_DUTY = 0.20      # duty at throttle = 1.0
VESC_MAX_ERPM = 6000.0    # erpm at throttle = 1.0
SERVO_CENTER = 0.50       #<measure: "servo_center"> servo value that drives straight
SERVO_HALF_RANGE = 0.35   #<measure: "servo_range">  servo travel from centre to full lock
SERVO_MIN, SERVO_MAX = 0.10, 0.90

CONTROL_HZ = 20.0
MAX_STEER = 1.0

# ---------------- speeds (normalized throttle, 0..1) --------------------------
MIN_MOVE_THROTTLE = 0.20  #<measure: "deadband"> smallest throttle that moves the car WITH the ball
SEARCH_SPEED = 0.20       # 0.0 = stand still and wait for the ball
SEARCH_STEER = 0.6        # arc while searching (+ = left)
SEARCH_FWD_S = 1.5        # search = turn on the spot like a 3-point turn: forward at full lock ...
SEARCH_REV_S = 1.5        # ... then reverse at the opposite lock. A car circling forward never sees
                          # a ball inside its own turning circle; this sweeps the camera all the way round.
SEARCH_REAR_CLEAR = 0.40  # skip the reverse half if the LiDAR sees something this close behind
BALL_MAX_SPEED = 0.30
BALL_MIN_SPEED = 0.20
CAPTURE_CREEP_SPEED = 0.20
DRIBBLE_SPEED = 0.25      # keep low: the ball must stay between the forks
AVOID_SPEED = 0.22
GOAL_SEARCH_SPEED = 0.20
GOAL_SEARCH_STEER = 1.0   # small field: turn toward the goal at full lock (was 0.6, a ~1.2 m radius arc)
BACK_SPEED = 0.25         # magnitude; sent as negative throttle

# ---------------- geometry (metres / degrees). Measured by the team 2026-12-04 --
LIDAR_X = 0.0536          #<measure: "lidar_x">   LiDAR centre ahead of origin (measured 53.6 mm)
LIDAR_Y = 0.0055          #<measure: "lidar_y">   LiDAR centre left of origin (measured 5.5 mm)
LIDAR_FORWARD_DEG = 0.0   #<measure: "lidar_forward"> raw scan angle (deg) the LiDAR reports for an object dead ahead
LIDAR_CLOCKWISE = False   #<measure: "lidar_dir"> True if an object on the LEFT shows a NEGATIVE angle
CAM_X = -0.06515          #<measure: "cam_x">     OAK-D lens ahead of origin (measured: 65.15 mm BEHIND)
CAM_Y = 0.00              #<measure: "cam_y">     (measured 0)
LIDAR_HEIGHT = 0.134      #<measure: "lidar_height"> scan plane height (measured 13.4 cm): above the 10.2 cm ball, so the LiDAR never sees the ball
FORK_HEIGHT = 0.017       # fork underside above the floor (measured 1.7 cm), 3.1 mm thick, cradles the ball bottom
CAM_HEIGHT = 0.22         #<measure: "cam_height"> lens height above the floor (measured 22 cm; not used by the logic yet)
CAM_YAW_DEG = 0.0         #<measure: "cam_yaw">   + if camera points left of straight
CAM_HFOV_DEG = 55.0       #<measure: "cam_hfov"> horizontal view angle of the square 640x640 NN image (crop of the sensor). Check: object at the image's right edge -> its real angle x2
CLASS_PLAYER = "cone"     # model class name of the opposing player
FORK_CENTER_Y = 0.00      #<measure: "fork_center_y"> fork gap centre left of origin
FORK_TIP_X = 0.182        #<measure: "fork_tip_x">    fork tips ahead of origin (measured 18.2 cm)
FORK_GAP = 0.088          #<measure: "fork_gap">      gap between the arms (measured 8.8 cm): NARROWER than the ball,
                          # so the ball rides on the arms instead of dropping between them.
                          # Steering aims the ball at the gap centre; aim error must stay under ~4 cm.
ROBOT_HALF_WIDTH = 0.137  #<measure: "half_width">    widest point / 2 (measured 27.4 cm wide)
SELF_BOX = (-0.45, 0.25, -0.16, 0.16)  # rear measured 42 cm behind front axle (+3 cm margin)  #<measure: "self_box"> xmin,xmax,ymin,ymax of the robot+forks+held ball; LiDAR hits inside are ignored
LIDAR_MIN_RANGE = 0.05
LIDAR_MAX_RANGE = 6.0

BALL_DIAMETER = 0.1016    #<measure: "ball_diameter"> (measured 4 in)
GOAL_WIDTH = 1.406        #<measure: "goal_width"> inner distance between the posts (measured 140.6 cm)
GOAL_WIDTH_TOL = 0.15
POST_MAX_WIDTH = 0.10     #<measure: "post_width"> a post cluster is narrower than this (posts measured 2 in = 5.1 cm)
POST_MIN_POINTS = 2
GOAL_ALLOW_SOLID = True   # also accept one object of ~GOAL_WIDTH (e.g. a back panel)
GOAL_MAX_RANGE = 5.0
CONE_DEFAULT_WIDTH = 0.0525  #<measure: "cone_width"> cone width at LiDAR height (measured 52.45 mm)

# ---------------- ball approach / capture -------------------------------------
BALL_CONFIRM_FRAMES = 3   #<confidence: "ball_debounce"> consecutive frames before chasing
BALL_LOST_S = 0.30        # ball missing this long = "left the view"
BALL_CENTER_BAND_DEG = 5.5  #<pid: "steer_ball"> ball outside +/- this (about the middle 20% of the frame) ...
BALL_MIN_STEER = 0.45       #<pid: "steer_ball"> ... always gets at least this much steering toward it
BALL_RETRY_DIST = 0.7      # ball lost off-centre closer than this -> reverse and line up again
BALL_RETRY_BACK_S = 2.0    # how long to reverse straight for that retry
BALL_SEARCH_AFTER_S = 2.0  # ball missing (not at bottom) this long -> search again
BOTTOM_ZONE_Y = 0.80      #<confidence: "bottom_zone"> bbox bottom edge below this fraction of the frame...
BOTTOM_ZONE_HALF_W = 0.20  # ...and centre within +/- this of frame centre = "bottom centre"
CAPTURE_WINDOW_S = 8.0    # spec: 5-10 s wait for the switch
CAPTURE_CHECK_AFTER_S = 0.0  # ignore the switch for this long after entering the wait (0 = check at once)
CAPTURE_CREEP_S = 1.5     # creep straight this long, then stop and keep waiting

# ---------------- goal ----------------------------------------------------------
GOAL_AGREE_DEG = 20.0     #<confidence: "goal_cam_lidar_agree"> LiDAR goal must be within this of the axolotl/goal bearing
GOAL_TRACK_GATE = 0.50    # LiDAR goal may not jump more than this between scans
GOAL_MEMORY_S = 1.0
GOAL_REACQUIRE_DEG = 70.0  # LiDAR-only goal re-acquired after losing it must be within +/- this of straight ahead
GOAL_CLOSE_KEEP_S = 8.0       # after the axolotl left the frame up close, a goal re-found within
GOAL_CLOSE_KEEP_RANGE = 1.2   # this range and time still counts as the real one
GOAL_NEW_MIN_RANGE = 0.8  # a goal closer than this is only accepted if we were already tracking it nearby
DELIVER_MIN_DRIBBLE_S = 3.0  # no "delivered" in the first seconds after capture
GOALIE_CLOSE_AREA = 0.12  #<confidence: "goalie_close"> axolotl bbox area (fraction of frame) that counts as "close"
GOALIE_GONE_S = 0.5       # close axolotl missing this long -> LiDAR-only final approach
GOAL_REACHED_RANGE_M = 0.10  #<measure: "goal_reached"> goal centre (between the posts) this close to origin = delivered.
                             # The held ball's centre sits ~(FORK_TIP_X - BALL_DIAMETER/2) ahead of origin, so any value
                             # below that means the ball is already past the goal line.
DELIVER_WAIT_S = 3.0      # spec: 3-5 s
BACK_TIME_S = 1.5         # pre-coded reverse duration

# ---------------- player avoidance --------------------------------------------
PLAYER_FUSE_DEG = 8.0     #<confidence: "player_fuse"> camera cone bearing vs LiDAR cluster bearing
PLAYER_FUSE_RANGE = 0.5   # camera depth vs LiDAR range
PLAYER_TRACK_GATE = 0.35  # LiDAR-only tracking jump limit per scan
PLAYER_LOST_S = 1.0
AVOID_MARGIN = 0.06       #<measure: "avoid_margin"> extra clearance added to the radius
AVOID_TRIGGER_RANGE = 1.2  # only start circling when the cone is this close (raised automatically for wide circles)
MIN_TURN_RADIUS = 0.25    # small field (Dec 5): deliberately tighter than the car can turn (~0.6-0.7 m), so the cone
                          # circle is driven at full lock. Field sim: 0.25 = 73/81 clean vs 0.70 = 58/81.
                          # The traced circle around the cone can't be tighter than this, so the circle
                          # radius used is max(clearance radius, MIN_TURN_RADIUS + 0.05).
GOAL_AIM_OFFSETS = (0.0, 0.15, -0.15, 0.3, -0.3, 0.45, -0.45)  # m along the goal line (mouth half-width 0.70): aim at a clear point
WATCH_GOAL_EARLY = True   # look for the goal while still chasing the ball
AVOID_TOWARD_GOAL = True  # pass the cone on the side the goal is on
AIM_NEAR_SIDE = True      # pick the clear aim point closest to the bot's own position along the goal line
AVOID_EXIT_BEARING_DEG = 45.0      # cone at least this far to the side ...
AVOID_EXIT_NO_GOAL_DEG = 110.0     # ... or this far if the goal is not visible
PATH_CONE_MARGIN_DEG = 5.0        # cone counts as "in the path" only within camera half-FOV + this
AVOID_MIN_S = 0.5
AVOID_MAX_S = 12.0

# ---------------- timeouts / safety -------------------------------------------
CAMERA_TIMEOUT_S = 0.5
LIDAR_TIMEOUT_S = 0.5

# ---------------- capture switch (Pi 5 header) --------------------------------
SWITCH_SIGNAL_GPIO = 17   #<measure: "switch_pin"> BCM number (physical pin 11)
SWITCH_POWER_GPIO = 4     # BCM 4 (physical pin 7) driven HIGH as 3.3 V supply; None if wired to a 3V3 pin
SWITCH_ACTIVE_HIGH = False #<measure: "switch_polarity"> measured on the robot: signal is HIGH when released, LOW when pressed
SWITCH_PULL = None        # None = the endstop board has its own pull resistor; True = Pi pull-up; False = pull-down
SWITCH_DEBOUNCE_S = 0.05

# ---------------- PID gains ----------------------------------------------------
# PID(kp, ki, kd, out_min, out_max, i_limit)
#<pid: "steer_ball">  steering from ball bearing (rad) -> steer
PID_STEER_BALL = dict(kp=1.3, ki=0.0, kd=0.15, out_min=-MAX_STEER, out_max=MAX_STEER, i_limit=0.3)  # your on-robot sweet spot (3.0 wobbled)
#<pid: "speed_ball">  throttle from ball distance (m) -> throttle
PID_SPEED_BALL = dict(kp=0.12, ki=0.0, kd=0.0, out_min=BALL_MIN_SPEED, out_max=BALL_MAX_SPEED, i_limit=0.1)
#<pid: "steer_goal">  steering from goal bearing (rad) while dribbling; keep gentle so the ball stays in
PID_STEER_GOAL = dict(kp=1.5, ki=0.0, kd=0.10, out_min=-1.0, out_max=1.0, i_limit=0.3)  # small field: full lock allowed toward the goal
#<pid: "avoid_circle"> steering from cone-bearing error (rad) while tracing the circle
PID_AVOID = dict(kp=1.4, ki=0.0, kd=0.10, out_min=-MAX_STEER, out_max=MAX_STEER, i_limit=0.3)
#<pid: "avoid_radius"> how hard the bot corrects distance-to-circle error (rad per metre)
AVOID_RADIUS_GAIN = 1.5
# =============================================================================


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class PID:
    def __init__(self, kp, ki, kd, out_min, out_max, i_limit):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_min, self.out_max, self.i_limit = out_min, out_max, i_limit
        self.reset()

    def reset(self):
        self.i = 0.0
        self.prev = None
        self.t = None

    def __call__(self, err):
        now = time.monotonic()
        dt = 0.0 if self.t is None else max(1e-3, now - self.t)
        if dt > 0:
            self.i = clamp(self.i + err * dt, -self.i_limit, self.i_limit)
        d = 0.0 if (self.prev is None or dt == 0) else (err - self.prev) / dt
        self.prev, self.t = err, now
        return clamp(self.kp * err + self.ki * self.i + self.kd * d, self.out_min, self.out_max)


class CaptureSwitch:
    """Endstop on the Pi 5 header via gpiozero/lgpio. Falls back to the
    /soccer/capture_override topic if GPIO is not reachable (e.g. docker without
    /dev/gpiochip*)."""

    def __init__(self, logger):
        self.dev = None
        self.power = None
        self.override = False
        self.raw_since = None
        try:
            from gpiozero import DigitalInputDevice, OutputDevice
            if SWITCH_POWER_GPIO is not None:
                self.power = OutputDevice(SWITCH_POWER_GPIO, initial_value=True)
            if SWITCH_PULL is None:
                self.dev = DigitalInputDevice(SWITCH_SIGNAL_GPIO, pull_up=None,
                                              active_state=SWITCH_ACTIVE_HIGH)
            else:
                self.dev = DigitalInputDevice(SWITCH_SIGNAL_GPIO, pull_up=SWITCH_PULL)
            logger.info(f"Capture switch on GPIO{SWITCH_SIGNAL_GPIO} "
                        f"(power GPIO{SWITCH_POWER_GPIO}, active_high={SWITCH_ACTIVE_HIGH})")
        except Exception as e:
            logger.error(f"GPIO unavailable ({e}). Capture switch = /soccer/capture_override only.")

    def raw(self):
        if self.override:
            return True
        if self.dev is None:
            return False
        if SWITCH_PULL is None:
            return bool(self.dev.is_active)
        level = bool(self.dev.value)  # with a Pi pull resistor, value is the raw level
        return level if SWITCH_ACTIVE_HIGH else not level

    def pressed(self):
        """Debounced."""
        r = self.raw()
        now = time.monotonic()
        if not r:
            self.raw_since = None
            return False
        if self.raw_since is None:
            self.raw_since = now
        return now - self.raw_since >= SWITCH_DEBOUNCE_S


class SoccerBrain(Node):
    def __init__(self):
        super().__init__("soccer_brain")
        self.declare_parameter("mode", "run")        # "run" or "dry" (no motor output)
        self.declare_parameter("autostart", False)    # else wait for /soccer/start
        self.mode = self.get_parameter("mode").value
        self.autostart = self.get_parameter("autostart").value

        # sensors
        self.create_subscription(LaserScan, TOPIC_SCAN, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, TOPIC_DETECTIONS, self.on_dets, 10)
        self.create_subscription(Bool, "/soccer/start", self.on_start, 10)
        self.create_subscription(Bool, "/soccer/stop", self.on_stop, 10)
        self.create_subscription(Bool, "/soccer/capture_override", self.on_override, 10)

        # outputs
        if OUTPUT_MODE == "vesc":
            self.pub_motor = self.create_publisher(
                Float64, TOPIC_VESC_ERPM if VESC_MOTOR_MODE == "erpm" else TOPIC_VESC_DUTY, 10)
            self.pub_servo = self.create_publisher(Float64, TOPIC_VESC_SERVO, 10)
        else:
            self.pub_twist = self.create_publisher(Twist, TOPIC_CMD_VEL, 10)
        self.pub_state = self.create_publisher(String, "/soccer/state", 10)
        self.pub_debug = self.create_publisher(String, "/soccer/debug", 10)
        self.pub_captured = self.create_publisher(Bool, "/soccer/captured", 10)
        self.pub_switch = self.create_publisher(Bool, "/soccer/switch_raw", 10)
        self.pub_markers = self.create_publisher(MarkerArray, "/soccer/markers", 10)

        self.switch = CaptureSwitch(self.get_logger())

        self.pid_steer_ball = PID(**PID_STEER_BALL)
        self.pid_speed_ball = PID(**PID_SPEED_BALL)
        self.pid_steer_goal = PID(**PID_STEER_GOAL)
        self.pid_avoid = PID(**PID_AVOID)

        # sensor state
        self.scan_t = 0.0
        self.scan_frame = "base_laser"
        self.clusters = []
        self.cam_t = 0.0
        self.dets = {}            # label -> best detection (robot frame)
        self.ball_streak = 0

        self.reset_run()
        self.state = "IDLE"
        self.state_t = time.monotonic()
        if self.autostart:
            self.start_run("autostart")

        self.create_timer(1.0 / CONTROL_HZ, self.step)
        self.create_timer(0.1, self.publish_debug)
        self.get_logger().info(f"soccer_brain up. mode={self.mode} output={OUTPUT_MODE}. "
                               f"Publish true on /soccer/start to go.")

    # ------------------------------------------------------------------ run mgmt
    def reset_run(self):
        self.captured = False
        self.last_ball = None
        self.last_ball_t = 0.0
        self.goal = None          # (x, y) robot frame
        self.goal_t = 0.0
        self.goal_src = "none"
        self.goal_side = 1.0
        self.goal_guess = None
        self.goal_guess_side = None  # side of the best LiDAR goal candidate before the camera confirmed it
        self.captured_t = 0.0
        self.goal_cam_chain = False  # current LiDAR goal is the one the camera last agreed with
        self.goal_confirmed = False  # LiDAR goal has agreed with the axolotl/goal camera at least once
        self.goal_dir = None      # unit vector along the goal line (from the two posts), robot frame
        self.aim = None           # point in the goal mouth currently aimed at
        self.avoid_return = "DRIBBLE_TO_GOAL"
        self.goalie_close_t = None
        self.final_lidar = False
        self.player = None        # dict(x, y, w, t, src)
        self.cone_side = 1.0
        self.backup_until = 0.0
        self.search_steer = SEARCH_STEER   # arc used by SEARCH_BALL (turned toward the ball after an avoid)
        self.cmd = (0.0, 0.0)
        self.note = ""
        for p in ("pid_steer_ball", "pid_speed_ball", "pid_steer_goal", "pid_avoid"):
            if hasattr(self, p):
                getattr(self, p).reset()

    def start_run(self, why):
        self.reset_run()
        self.set_state("SEARCH_BALL", why)

    def on_start(self, msg):
        if not msg.data:
            return
        if self.state not in ("IDLE", "STOPPED", "DONE"):
            return          # run already going (cmd start publishes a few times): don't reset it
        self.start_run("start topic")

    def on_stop(self, msg):
        if msg.data:
            self.set_state("STOPPED", "stop topic")

    def on_override(self, msg):
        self.switch.override = bool(msg.data)

    def set_state(self, s, why=""):
        if s != self.state:
            self.get_logger().info(f"[{self.state} -> {s}] {why}")
        self.state = s
        self.state_t = time.monotonic()
        self.pub_state.publish(String(data=s))

    def in_state_for(self):
        return time.monotonic() - self.state_t

    # ------------------------------------------------------------------ LiDAR
    @staticmethod
    def lidar_to_robot(r, a):
        """raw scan (range, angle) -> robot frame. a_robot = s * (a_raw - forward)."""
        s = -1.0 if LIDAR_CLOCKWISE else 1.0
        a = s * (a - math.radians(LIDAR_FORWARD_DEG))
        return LIDAR_X + r * math.cos(a), LIDAR_Y + r * math.sin(a)

    @staticmethod
    def robot_to_lidar(x, y):
        """robot frame -> scan frame (for Foxglove markers). a_raw = s * a_robot + forward."""
        s = -1.0 if LIDAR_CLOCKWISE else 1.0
        dx, dy = x - LIDAR_X, y - LIDAR_Y
        r, a = math.hypot(dx, dy), s * math.atan2(dy, dx) + math.radians(LIDAR_FORWARD_DEG)
        return r * math.cos(a), r * math.sin(a)

    def on_scan(self, msg):
        self.scan_t = time.monotonic()
        self.scan_frame = msg.header.frame_id or self.scan_frame
        pts = []
        a = msg.angle_min
        x0, x1, y0, y1 = SELF_BOX
        for r in msg.ranges:
            if LIDAR_MIN_RANGE < r < LIDAR_MAX_RANGE and math.isfinite(r):
                x, y = self.lidar_to_robot(r, a)
                if not (x0 < x < x1 and y0 < y < y1):
                    pts.append((x, y))
                else:
                    pts.append(None)
            else:
                pts.append(None)
            a += msg.angle_increment
        self.clusters = self.cluster(pts)
        self.update_player_lidar()

    @staticmethod
    def cluster(pts, gap=0.12):
        """Split the ordered scan into clusters wherever neighbours are > gap apart."""
        groups, cur = [], []
        for p in pts:
            if p is None:
                continue
            if cur and math.hypot(p[0] - cur[-1][0], p[1] - cur[-1][1]) > gap:
                groups.append(cur)
                cur = []
            cur.append(p)
        if cur:
            groups.append(cur)
        # the scan wraps around: join last and first group if they touch
        if len(groups) > 1:
            a, b = groups[-1][-1], groups[0][0]
            if math.hypot(a[0] - b[0], a[1] - b[1]) <= gap:
                groups[0] = groups.pop() + groups[0]
        out = []
        for g in groups:
            cx = sum(p[0] for p in g) / len(g)
            cy = sum(p[1] for p in g) / len(g)
            w = math.hypot(g[0][0] - g[-1][0], g[0][1] - g[-1][1])
            out.append({"x": cx, "y": cy, "w": w, "n": len(g),
                        "r": math.hypot(cx, cy), "b": math.atan2(cy, cx)})
        return out

    def lidar_ok(self):
        return time.monotonic() - self.scan_t < LIDAR_TIMEOUT_S

    # ------------------------------------------------------------------ camera
    def on_dets(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        self.cam_t = time.monotonic()
        best = {}
        for det in d.get("dets", []):
            x0, y0, x1, y1 = det["bbox"]
            cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
            bearing_img = -(cx - 0.5) * math.radians(CAM_HFOV_DEG) + math.radians(CAM_YAW_DEG)
            pos = None
            xyz = det.get("xyz")
            if xyz and xyz[2]:
                if xyz[0] is not None:     # full spatial: X right, Z forward
                    pos = (CAM_X + xyz[2], CAM_Y - xyz[0])
                else:                      # depth only: rebuild lateral from bbox
                    pos = (CAM_X + xyz[2], CAM_Y + xyz[2] * math.tan(bearing_img))
            if pos is None and det["label"] == "ball" and (x1 - x0) > 0.01:
                # no depth: pinhole estimate from the ball's apparent width
                ang = (x1 - x0) * math.radians(CAM_HFOV_DEG)
                rng = (BALL_DIAMETER / 2) / math.tan(ang / 2)
                pos = (CAM_X + rng * math.cos(bearing_img), CAM_Y + rng * math.sin(bearing_img))
            item = {"label": det["label"], "conf": det["conf"], "bbox": det["bbox"],
                    "cx": cx, "cy": cy, "area": (x1 - x0) * (y1 - y0),
                    "pos": pos,
                    "bearing": math.atan2(pos[1], pos[0]) if pos else bearing_img,
                    "dist": math.hypot(*pos) if pos else None}
            if det["label"] not in best or item["conf"] > best[det["label"]]["conf"]:
                best[det["label"]] = item
        self.dets = best
        self.ball_streak = self.ball_streak + 1 if "ball" in best else 0
        if CLASS_PLAYER in best:
            self.fuse_player(best[CLASS_PLAYER])

    def cam_ok(self):
        return time.monotonic() - self.cam_t < CAMERA_TIMEOUT_S

    def det(self, label):
        return self.dets.get(label) if self.cam_ok() else None

    # ------------------------------------------------------------------ player
    def fuse_player(self, cam):
        """Camera says 'cone at this bearing' -> pick the LiDAR cluster there."""
        best, best_k = None, float("inf")
        for c in self.clusters:
            db = abs(wrap(c["b"] - cam["bearing"]))
            if db > math.radians(PLAYER_FUSE_DEG) or c["x"] <= 0:
                continue
            if cam["dist"] is not None and abs(c["r"] - cam["dist"]) > PLAYER_FUSE_RANGE:
                continue
            k = db + 0.5 * c["r"]   # same bearing: the nearest object is the one the camera sees in front
            if self.player is not None and \
                    math.hypot(c["x"] - self.player["x"], c["y"] - self.player["y"]) < PLAYER_TRACK_GATE:
                k -= 0.2            # small preference for the cluster we are already tracking
            if k < best_k:
                best, best_k = c, k
        now = time.monotonic()
        if best is not None:
            self.player = {"x": best["x"], "y": best["y"], "w": max(best["w"], 0.05), "t": now, "src": "cam+lidar"}
        elif cam["pos"] is not None:
            self.player = {"x": cam["pos"][0], "y": cam["pos"][1], "w": CONE_DEFAULT_WIDTH, "t": now, "src": "cam"}

    def update_player_lidar(self):
        """Keep following the cone with LiDAR after it leaves the camera (to the side)."""
        if self.player is None:
            return
        now = time.monotonic()
        best, best_d = None, PLAYER_TRACK_GATE
        for c in self.clusters:
            d = math.hypot(c["x"] - self.player["x"], c["y"] - self.player["y"])
            if d < best_d and c["w"] < 3 * CONE_DEFAULT_WIDTH:
                best, best_d = c, d
        if best is not None:
            self.player.update(x=best["x"], y=best["y"], w=max(best["w"], 0.05), t=now)
            if self.player["src"] == "cam":
                self.player["src"] = "cam+lidar"
        elif now - self.player["t"] > PLAYER_LOST_S:
            self.player = None

    def player_radius(self):
        """Clearance radius: the bot's path must stay at least this far from the cone centre."""
        return self.player["w"] / 2 + ROBOT_HALF_WIDTH + AVOID_MARGIN

    def trace_radius(self):
        """Radius actually driven around the cone (the car can't turn tighter than MIN_TURN_RADIUS)."""
        return max(self.player_radius(), MIN_TURN_RADIUS + 0.05)

    def path_blocked(self, gx, gy):
        """Does the player's circle cut the straight line origin -> (gx, gy)?"""
        if self.player is None:
            return False
        px, py = self.player["x"], self.player["y"]
        dp = math.hypot(px, py)
        L2 = gx * gx + gy * gy
        trigger = max(AVOID_TRIGGER_RANGE, self.trace_radius() + 0.5)
        if px <= 0 or dp > trigger or L2 < 1e-6 or dp > math.sqrt(L2):
            return False
        # Design rule: only a cone in front of us (inside the camera's view) can block.
        # Once it is off to the side or behind (LiDAR only), keep going.
        if abs(math.atan2(py, px)) > math.radians(CAM_HFOV_DEG / 2 + PATH_CONE_MARGIN_DEG):
            return False
        t = clamp((px * gx + py * gy) / L2, 0.0, 1.0)
        return math.hypot(px - t * gx, py - t * gy) < self.player_radius()

    # ------------------------------------------------------------------ goal
    def find_goal_lidar(self, hint_bearing):
        player_xy = (self.player["x"], self.player["y"]) if self.player else None
        cands = []
        posts = [c for c in self.clusters
                 if c["w"] <= POST_MAX_WIDTH and c["n"] >= POST_MIN_POINTS and c["r"] < GOAL_MAX_RANGE]
        if player_xy:
            posts = [c for c in posts if math.hypot(c["x"] - player_xy[0], c["y"] - player_xy[1]) > 0.25]
        for i in range(len(posts)):
            for j in range(i + 1, len(posts)):
                a, b = posts[i], posts[j]
                sep = math.hypot(a["x"] - b["x"], a["y"] - b["y"])
                if abs(sep - GOAL_WIDTH) <= GOAL_WIDTH_TOL:
                    cands.append(((a["x"] + b["x"]) / 2, (a["y"] + b["y"]) / 2,
                                  ((b["x"] - a["x"]) / sep, (b["y"] - a["y"]) / sep)))
        if GOAL_ALLOW_SOLID:
            for c in self.clusters:
                if abs(c["w"] - GOAL_WIDTH) <= GOAL_WIDTH_TOL and c["r"] < GOAL_MAX_RANGE:
                    cands.append((c["x"], c["y"], None))
        recent = self.goal is not None and time.monotonic() - self.goal_t < GOAL_MEMORY_S

        def plausible(g):
            # two objects ~GOAL_WIDTH apart on either side of us (bag + table) look like a goal
            # right on top of us. Only believe a very close goal if we tracked it getting close.
            if math.hypot(g[0], g[1]) >= GOAL_NEW_MIN_RANGE:
                return True
            return recent and math.hypot(self.goal[0], self.goal[1]) < GOAL_NEW_MIN_RANGE + 0.5 and \
                math.hypot(g[0] - self.goal[0], g[1] - self.goal[1]) < GOAL_TRACK_GATE

        cands = [g for g in cands if plausible(g)]
        if not cands:
            return None

        def cost(g):
            b = math.atan2(g[1], g[0])
            k = 0.0
            if hint_bearing is not None:
                k += 3.0 * abs(wrap(b - hint_bearing))
            if recent:
                k += 2.0 * math.hypot(g[0] - self.goal[0], g[1] - self.goal[1])
            if hint_bearing is None and not recent:
                k += abs(b) + 0.2 * math.hypot(g[0], g[1])   # prefer straight ahead
            return k

        if hint_bearing is None and not recent:
            # LiDAR-only, nothing tracked: before the camera has ever confirmed the goal, don't trust
            # LiDAR alone; after that, only re-acquire a goal that is in front of us (not clutter behind)
            if not self.goal_confirmed:
                # not trusted yet, but its side tells the goal search which way to turn
                best = min(cands, key=cost)
                self.goal_guess = (best[0], best[1])
                self.goal_guess_side = 1.0 if best[1] >= 0 else -1.0
                return None
            cands = [g for g in cands if abs(math.atan2(g[1], g[0])) < math.radians(GOAL_REACQUIRE_DEG)]
            if not cands:
                return None
            # unverified until the camera agrees again, unless we only just lost it up close
            # (axolotl already left the frame) and it is still right in front of us
            g_near = min(cands, key=lambda g: math.hypot(g[0], g[1]))
            self.goal_cam_chain = self.final_lidar and self.goalie_close_t is not None and \
                time.monotonic() - self.goalie_close_t < GOAL_CLOSE_KEEP_S and \
                math.hypot(g_near[0], g_near[1]) < GOAL_CLOSE_KEEP_RANGE
            cands = [g_near] if self.goal_cam_chain else cands
        g = min(cands, key=cost)
        if recent and hint_bearing is None and \
                math.hypot(g[0] - self.goal[0], g[1] - self.goal[1]) > GOAL_TRACK_GATE:
            return None
        return g

    def update_goal(self):
        """Fuse LiDAR goal with the axolotl/goal camera check. Returns bearing or None."""
        now = time.monotonic()
        goalie = self.det("axolotl")
        cam_goal = self.det("goal")

        # axolotl getting big then leaving the frame -> LiDAR-only final approach
        if goalie is not None:
            if goalie["area"] >= GOALIE_CLOSE_AREA or goalie["bbox"][3] > 0.97:
                self.goalie_close_t = now
        elif self.goalie_close_t is not None and not self.final_lidar and \
                now - self.goalie_close_t > GOALIE_GONE_S:
            self.final_lidar = True
            self.get_logger().info("Axolotl left the frame up close -> LiDAR-only final approach")

        hint = None
        if not self.final_lidar:
            if goalie is not None:
                hint = goalie["bearing"]
            elif cam_goal is not None:
                hint = cam_goal["bearing"]

        g = self.find_goal_lidar(hint) if self.lidar_ok() else None
        if g is not None:
            gb = math.atan2(g[1], g[0])
            # the axolotl can sit anywhere in the goal mouth: up close the mouth spans a wide angle
            agree = max(math.radians(GOAL_AGREE_DEG), min(math.atan2(GOAL_WIDTH / 2 + 0.1, math.hypot(g[0], g[1])), math.radians(35.0)))
            if hint is None or abs(wrap(gb - hint)) <= agree:
                self.goal, self.goal_t = (g[0], g[1]), now
                self.goal_dir = g[2]
                self.goal_src = "lidar" if hint is None else "lidar+cam"
                if hint is not None:
                    self.goal_confirmed = True
                    self.goal_cam_chain = True
                self.goal_side = 1.0 if gb >= 0 else -1.0
                return gb
        if hint is not None:            # LiDAR disagrees or found nothing: trust the goalie
            self.goal_src = "cam"
            self.goal_side = 1.0 if hint >= 0 else -1.0
            if cam_goal is not None and cam_goal["pos"] is not None:
                self.goal, self.goal_t = cam_goal["pos"], now
                self.goal_dir = None
            return hint
        if self.goal is not None and now - self.goal_t < GOAL_MEMORY_S:
            self.goal_src = "memory"
            return math.atan2(self.goal[1], self.goal[0])
        self.goal_src = "none"
        return None

    # ------------------------------------------------------------------ main loop
    def step(self):
        s = self.state
        steer, thr = 0.0, 0.0
        self.note = ""
        sw = self.switch.pressed()

        if s in ("IDLE", "STOPPED", "DONE"):
            pass

        elif s == "SEARCH_BALL":
            if not self.cam_ok():
                self.note = "camera stale"
            elif time.monotonic() < self.backup_until:      # retry: reverse straight first
                self.note = "backing off to line up again"
                if self.rear_clear():
                    thr = -SEARCH_SPEED
                else:
                    self.backup_until = 0.0
            elif self.ball_streak >= BALL_CONFIRM_FRAMES:
                self.pid_steer_ball.reset()
                self.search_steer = SEARCH_STEER
                self.set_state("APPROACH_BALL", "ball confirmed")
            else:
                steer, thr = self.search_motion()

        elif s == "APPROACH_BALL":
            steer, thr = self.approach_ball(sw)

        elif s == "CAPTURE_WAIT":
            t = self.in_state_for()
            if t < CAPTURE_CREEP_S:
                thr = CAPTURE_CREEP_SPEED       # straight: keeps the last trajectory
            if t >= CAPTURE_CHECK_AFTER_S and sw:
                self.captured = True            # latched for the rest of the run
                self.captured_t = time.monotonic()
                self.pid_steer_goal.reset()
                self.set_state("DRIBBLE_TO_GOAL", "switch pressed -> ball captured")
            elif t > CAPTURE_WINDOW_S:
                self.set_state("SEARCH_BALL", "no switch press in capture window")

        elif s == "DRIBBLE_TO_GOAL":
            steer, thr = self.dribble()

        elif s == "AVOID_PLAYER":
            steer, thr = self.avoid()

        elif s == "DELIVERED":
            if self.in_state_for() >= DELIVER_WAIT_S:
                self.set_state("BACK_AWAY", "wait done")

        elif s == "BACK_AWAY":            # pre-coded, no sensors
            if self.in_state_for() < BACK_TIME_S:
                thr = -BACK_SPEED
            else:
                self.set_state("DONE", "backed away - sequence complete")

        if WATCH_GOAL_EARLY and s in ("SEARCH_BALL", "APPROACH_BALL", "CAPTURE_WAIT") and self.lidar_ok():
            self.update_goal()      # small field: lock on to the goal (axolotl + posts) before we hold the ball

        self.cmd = (steer, thr)
        self.drive(steer, thr)
        self.pub_captured.publish(Bool(data=self.captured))
        self.pub_switch.publish(Bool(data=self.switch.raw()))

    def search_motion(self):
        """Rotate roughly on the spot toward self.search_steer's side (forward/reverse at full lock)."""
        side = 1.0 if self.search_steer >= 0 else -1.0
        t = self.in_state_for() % (SEARCH_FWD_S + SEARCH_REV_S)
        if t < SEARCH_FWD_S or not self.rear_clear():
            return side * MAX_STEER, SEARCH_SPEED
        return -side * MAX_STEER, -SEARCH_SPEED

    def rear_clear(self):
        x_back = SELF_BOX[0]
        for c in self.clusters:
            if x_back - SEARCH_REAR_CLEAR < c["x"] < 0.0 and abs(c["y"]) < ROBOT_HALF_WIDTH + 0.15:
                return False
        return True

    def approach_ball(self, sw):
        now = time.monotonic()
        ball = self.det("ball")
        if not self.cam_ok():
            self.note = "camera stale"
            return 0.0, 0.0
        if ball is not None:
            self.last_ball, self.last_ball_t = ball, now
            # aim the ball at the centre of the fork gap
            if ball["pos"] is not None:
                err = math.atan2(ball["pos"][1] - FORK_CENTER_Y, ball["pos"][0])
            else:
                err = ball["bearing"]
            # player between us and the ball? go around it first (skip if the ball
            # itself is inside the clearance circle: then there is no clear path anyway)
            if self.player is not None and ball["pos"] is not None and self.lidar_ok():
                bx, by = ball["pos"]
                ball_near_cone = math.hypot(bx - self.player["x"], by - self.player["y"]) < self.player_radius()
                if not ball_near_cone and self.path_blocked(bx, by):
                    self.start_avoid(bx, by, "APPROACH_BALL")
                    return self.cmd[0], AVOID_SPEED
            steer = self.pid_steer_ball(err)
            if abs(err) > math.radians(BALL_CENTER_BAND_DEG) and abs(steer) < BALL_MIN_STEER:
                steer = math.copysign(BALL_MIN_STEER, err)   # off-centre: always turn properly
            thr = self.pid_speed_ball(ball["dist"]) if ball["dist"] is not None else BALL_MIN_SPEED
            if sw and self.ball_in_bottom_centre(ball):
                self.set_state("CAPTURE_WAIT", "switch already pressed at bottom centre")
            return steer, thr
        gone = now - self.last_ball_t
        if self.last_ball is not None and gone >= BALL_LOST_S and self.ball_in_bottom_centre(self.last_ball):
            self.set_state("CAPTURE_WAIT", "ball left view at bottom centre")
            return 0.0, CAPTURE_CREEP_SPEED
        if self.last_ball is not None and gone >= BALL_LOST_S and \
                self.last_ball["dist"] is not None and self.last_ball["dist"] < BALL_RETRY_DIST:
            # missed the forks up close: back off straight to get room to line up again
            self.search_steer = math.copysign(SEARCH_STEER, self.last_ball["bearing"])
            self.backup_until = now + BALL_RETRY_BACK_S
            self.set_state("SEARCH_BALL", "ball left view off-centre up close -> back off and retry")
            return 0.0, 0.0
        if gone >= BALL_SEARCH_AFTER_S:
            self.set_state("SEARCH_BALL", "ball lost (not at bottom centre)")
            return 0.0, 0.0
        steer, _ = self.cmd
        return steer, BALL_MIN_SPEED   # brief dropout: hold course slowly

    @staticmethod
    def ball_in_bottom_centre(b):
        return b["bbox"][3] >= BOTTOM_ZONE_Y and abs(b["cx"] - 0.5) <= BOTTOM_ZONE_HALF_W

    def goal_aim(self):
        """Point in the goal mouth to aim at: the centre, or the nearest point along the
        goal line whose straight path is not blocked by the player's circle."""
        if self.goal is None:
            return None
        gx, gy = self.goal
        if self.goal_dir is not None:
            ux, uy = self.goal_dir
        else:                                   # unknown: assume the line faces us
            r = math.hypot(gx, gy) or 1.0
            ux, uy = -gy / r, gx / r
        offsets = GOAL_AIM_OFFSETS
        if self.goal_dir is not None and AIM_NEAR_SIDE:
            # small field: prefer the clear point of the mouth nearest our own position along the
            # goal line, so the bot needs the least turning (it can't swing back to the centre in 1 m)
            here = -(gx * ux + gy * uy)
            offsets = sorted(GOAL_AIM_OFFSETS, key=lambda o: abs(o - here))
        for off in offsets:
            ax, ay = gx + off * ux, gy + off * uy
            if not self.line_hits_player(ax, ay):
                return (ax, ay)
        return (gx, gy)

    def line_hits_player(self, gx, gy):
        """Pure geometry: does the straight line origin -> (gx, gy) pass within the player's radius?"""
        if self.player is None:
            return False
        px, py = self.player["x"], self.player["y"]
        L2 = gx * gx + gy * gy
        if L2 < 1e-6:
            return False
        t = clamp((px * gx + py * gy) / L2, 0.0, 1.0)
        return math.hypot(px - t * gx, py - t * gy) < self.player_radius()

    def on_goal_line(self):
        """Origin within GOAL_REACHED_RANGE_M of the goal line, between the posts (minus a margin)."""
        gx, gy = self.goal
        if math.hypot(gx, gy) <= GOAL_REACHED_RANGE_M:
            return True
        if self.goal_dir is None:
            return False
        ux, uy = self.goal_dir
        along = -(gx * ux + gy * uy)            # where we are along the line, from the centre
        perp = abs(-gx * uy + gy * ux)          # distance from the line
        return perp <= GOAL_REACHED_RANGE_M and abs(along) <= GOAL_WIDTH / 2 - ROBOT_HALF_WIDTH - 0.05

    def start_avoid(self, tx, ty, back_to):
        px, py = self.player["x"], self.player["y"]
        if math.hypot(px, py) < 1.5 * self.trace_radius():
            # close: there is no room for a big swing, so dodge to the side that is
            # already further from the cone (cone right of our nose -> pass left of it)
            self.cone_side = 1.0 if py > 0 else -1.0
            # small field: if we know where the goal is, pass on the cone's goal side instead
            g = self.goal if (self.goal is not None and time.monotonic() - self.goal_t < 3.0) else self.goal_guess
            if AVOID_TOWARD_GOAL and g is not None:
                self.cone_side = 1.0 if math.atan2(g[1], g[0]) < math.atan2(py, px) else -1.0
        else:
            cross = tx * py - ty * px
            self.cone_side = 1.0 if cross > 0 else -1.0   # cone left of the path -> keep it on our left
        self.avoid_return = back_to
        self.pid_avoid.reset()
        self.set_state("AVOID_PLAYER",
                       f"player blocks path, clearance {self.player_radius():.2f} m, circle "
                       f"{self.trace_radius():.2f} m, passing {'right' if self.cone_side > 0 else 'left'} of it")

    def dribble(self):
        if not self.lidar_ok():
            self.note = "lidar stale"
            return 0.0, 0.0
        gb = self.update_goal()
        if gb is None:
            self.note = "goal not found - searching"
            side = self.goal_side if self.goal_confirmed or self.goal_guess_side is None else self.goal_guess_side
            return GOAL_SEARCH_STEER * side, GOAL_SEARCH_SPEED

        # goal seen by the camera only: the stored LiDAR point is stale, aim along the camera bearing
        self.aim = self.goal_aim() if self.goal_src != "cam" else None
        if self.aim is not None and self.goal_src in ("lidar", "lidar+cam", "memory") and self.goal_confirmed and \
                self.goal_cam_chain and time.monotonic() - self.captured_t >= DELIVER_MIN_DRIBBLE_S and self.on_goal_line():
            self.set_state("DELIVERED", f"on the goal line, aim point {math.hypot(*self.aim):.2f} m away")
            return 0.0, 0.0

        tx, ty = self.aim if self.aim is not None else \
            (AVOID_TRIGGER_RANGE * math.cos(gb), AVOID_TRIGGER_RANGE * math.sin(gb))
        if self.path_blocked(tx, ty):
            self.start_avoid(tx, ty, "DRIBBLE_TO_GOAL")
            return self.cmd[0], AVOID_SPEED
        bearing = math.atan2(ty, tx) if self.aim is not None else gb
        return self.pid_steer_goal(bearing), DRIBBLE_SPEED

    def avoid_target(self):
        """Where the bot wants to go once past the player (robot frame), or None."""
        if self.avoid_return == "APPROACH_BALL":
            ball = self.det("ball")
            return ball["pos"] if ball is not None and ball["pos"] is not None else None
        if self.update_goal() is None or self.goal_src == "cam":
            return None
        self.aim = self.goal_aim()
        return self.aim

    def avoid(self):
        back = self.avoid_return
        if not self.lidar_ok():
            self.note = "lidar stale"
            return 0.0, 0.0
        if self.player is None:
            self.set_state(back, "player track lost")
            return 0.0, AVOID_SPEED
        target = self.avoid_target()
        px, py = self.player["x"], self.player["y"]
        d, phi = math.hypot(px, py), math.atan2(py, px)
        R = self.trace_radius()
        # desired cone bearing: 90 deg to the side, pulled in/out by the radius error
        phi_des = self.cone_side * (math.pi / 2 - clamp(AVOID_RADIUS_GAIN * (d - R), -0.6, 0.6))
        steer = self.pid_avoid(wrap(phi - phi_des))

        t = self.in_state_for()
        beside = abs(phi) >= math.radians(AVOID_EXIT_BEARING_DEG)
        if back == "APPROACH_BALL":
            # the ball is behind the cone: if we lose it, look for it on the cone's side
            self.search_steer = self.cone_side * MAX_STEER
            if t >= AVOID_MIN_S and target is not None and not self.path_blocked(*target):
                self.set_state(back, "ball in view with a clear path")
                self.pid_steer_ball.reset()
                return steer, AVOID_SPEED
        if t >= AVOID_MIN_S and beside:
            if target is not None and not self.path_blocked(*target):
                self.set_state(back, "past the player, path clear")
                self.pid_steer_goal.reset()
                self.pid_steer_ball.reset()
            elif abs(phi) >= math.radians(AVOID_EXIT_NO_GOAL_DEG):
                self.set_state(back, "player behind the side")
                self.pid_steer_goal.reset()
                self.pid_steer_ball.reset()
        if t > AVOID_MAX_S:
            self.set_state(back, "avoid timeout")
        return steer, AVOID_SPEED

    # ------------------------------------------------------------------ output
    def drive(self, steer, thr):
        steer = clamp(steer, -MAX_STEER, MAX_STEER)
        thr = clamp(thr, -1.0, 1.0)
        if 0 < abs(thr) < MIN_MOVE_THROTTLE:
            thr = math.copysign(MIN_MOVE_THROTTLE, thr)
        if self.mode != "run" or self.state in ("IDLE", "STOPPED", "DONE"):
            steer, thr = 0.0, 0.0
        steer *= STEER_SIGN
        thr *= THROTTLE_SIGN
        if OUTPUT_MODE == "vesc":
            motor = thr * (VESC_MAX_ERPM if VESC_MOTOR_MODE == "erpm" else VESC_MAX_DUTY)
            self.pub_motor.publish(Float64(data=float(motor)))
            servo = clamp(SERVO_CENTER + steer * SERVO_HALF_RANGE, SERVO_MIN, SERVO_MAX)
            self.pub_servo.publish(Float64(data=float(servo)))
        else:
            t = Twist()
            t.linear.x = float(thr)
            t.angular.z = float(steer)
            self.pub_twist.publish(t)

    def stop_motors(self):
        for _ in range(3):
            self.mode = "dry"
            self.drive(0.0, 0.0)

    # ------------------------------------------------------------------ debug / Foxglove
    def publish_debug(self):
        ball = self.det("ball")
        dbg = {
            "state": self.state, "mode": self.mode, "note": self.note,
            "captured": self.captured, "switch_raw": self.switch.raw(),
            "cmd_steer": round(self.cmd[0], 3), "cmd_throttle": round(self.cmd[1], 3),
            "cam_ok": self.cam_ok(), "lidar_ok": self.lidar_ok(),
            "seen": {k: round(v["conf"], 2) for k, v in self.dets.items()} if self.cam_ok() else {},
            "ball_bearing_deg": round(math.degrees(ball["bearing"]), 1) if ball else None,
            "ball_dist_m": round(ball["dist"], 2) if ball and ball["dist"] else None,
            "goal_src": self.goal_src, "final_lidar": self.final_lidar,
            "goal_xy": [round(v, 2) for v in self.goal] if self.goal else None,
            "player": {k: (round(v, 2) if isinstance(v, float) and k != "t" else v)
                       for k, v in self.player.items() if k != "t"} if self.player else None,
            "player_radius": round(self.player_radius(), 2) if self.player else None,
            "nearest_front": self.nearest_front(),
        }
        self.pub_debug.publish(String(data=json.dumps(dbg)))
        self.pub_state.publish(String(data=self.state))
        self.publish_markers()

    def nearest_front(self):
        """Calibration helper: nearest LiDAR cluster within +/-30 deg of straight ahead."""
        front = [c for c in self.clusters if abs(c["b"]) < math.radians(30)]
        if not front:
            return None
        c = min(front, key=lambda c: c["r"])
        return {"x": round(c["x"], 2), "y": round(c["y"], 2), "bearing_deg": round(math.degrees(c["b"]), 1)}

    def publish_markers(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        def mk(mid, mtype, x, y, sx, sy, sz, rgba, text=""):
            m = Marker()
            m.header.frame_id = self.scan_frame
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = "soccer", mid, mtype, Marker.ADD
            lx, ly = self.robot_to_lidar(x, y)
            # ROS message float fields must get real Python floats (ints crash rclpy)
            m.pose.position.x, m.pose.position.y = float(lx), float(ly)
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
            m.color.r, m.color.g, m.color.b, m.color.a = (float(c) for c in rgba)
            m.text = str(text)
            m.lifetime.nanosec = 300_000_000
            return m

        if self.goal:
            arr.markers.append(mk(1, Marker.SPHERE, *self.goal, 0.25, 0.25, 0.25, (0.1, 0.9, 0.1, 0.9)))
        if self.player:
            r = self.player_radius()
            arr.markers.append(mk(2, Marker.CYLINDER, self.player["x"], self.player["y"], 2 * r, 2 * r, 0.05, (0.9, 0.1, 0.1, 0.35)))
        ball = self.det("ball")
        if ball and ball["pos"]:
            arr.markers.append(mk(3, Marker.SPHERE, *ball["pos"], BALL_DIAMETER, BALL_DIAMETER, BALL_DIAMETER, (1.0, 0.5, 0.0, 0.9)))
        txt = f"{self.state}{' CAPTURED' if self.captured else ''} {self.note}"
        arr.markers.append(mk(4, Marker.TEXT_VIEW_FACING, 0.0, 0.0, 0.0, 0.0, 0.15, (1, 1, 1, 1), txt))
        if self.goal:
            line = mk(5, Marker.LINE_STRIP, 0.0, 0.0, 0.03, 0.0, 0.0, (0.1, 0.9, 0.1, 0.8))
            line.pose.position.x = line.pose.position.y = 0.0
            for (x, y) in ((0.0, 0.0), self.goal):
                lx, ly = self.robot_to_lidar(x, y)
                line.points.append(Point(x=float(lx), y=float(ly), z=0.0))
            arr.markers.append(line)
        self.pub_markers.publish(arr)


def main():
    rclpy.init()
    node = SoccerBrain()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop_motors()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
