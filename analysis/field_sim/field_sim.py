"""Offline 2-D smoke test of soccer_brain.py with stubbed ROS (any laptop, no ROS needed).

   python3 test/sim_smoke_test.py            # cone in the way
   python3 test/sim_smoke_test.py no_cone

Checks the state machine and geometry only. It is NOT a physics sim: real ball,
tyre and sensor behaviour will differ."""
import os
import sys, types, math, json, importlib.util

# ---------------- ROS stubs ----------------
class Msg:
    def __init__(self, **kw):
        self.__dict__.update(kw)

def mkmsg(name, **defaults):
    def init(self, **kw):
        for k, v in defaults.items():
            setattr(self, k, v() if callable(v) else v)
        self.__dict__.update(kw)
    return type(name, (), {"__init__": init})

class Header:
    def __init__(self):
        self.frame_id = ""; self.stamp = None

def vec(): return Msg(x=0.0, y=0.0, z=0.0)
String = mkmsg("String", data=""); Bool = mkmsg("Bool", data=False); Float64 = mkmsg("Float64", data=0.0)
LaserScan = mkmsg("LaserScan", header=Header, angle_min=0.0, angle_increment=0.0, ranges=list)
Twist = mkmsg("Twist", linear=vec, angular=vec)
Point = mkmsg("Point", x=0.0, y=0.0, z=0.0)
class Marker:
    SPHERE = 2; CYLINDER = 3; TEXT_VIEW_FACING = 9; LINE_STRIP = 4; ADD = 0
    def __init__(self):
        self.header = Header(); self.pose = Msg(position=vec(), orientation=Msg(w=0.0)); self.scale = vec()
        self.color = Msg(r=0, g=0, b=0, a=0); self.points = []; self.lifetime = Msg(nanosec=0)
MarkerArray = mkmsg("MarkerArray", markers=list)

SIM_T = [0.0]
LOG = []
class Logger:
    def info(self, m): LOG.append(f"{SIM_T[0]:6.2f}s INFO {m}"); print(LOG[-1])
    def warn(self, m): print(f"{SIM_T[0]:6.2f}s WARN {m}")
    def error(self, m): print(f"{SIM_T[0]:6.2f}s ERR  {m}")

class Pub:
    def __init__(self, topic): self.topic = topic; self.last = None
    def publish(self, m): self.last = m

class Node:
    def __init__(self, name):
        self.subs = {}; self.pubs = {}; self.timers = []; self.params = {}
    def declare_parameter(self, n, v): self.params[n] = v
    def get_parameter(self, n): return Msg(value=self.params[n])
    def create_subscription(self, t, topic, cb, q): self.subs[topic] = cb
    def create_publisher(self, t, topic, q): p = Pub(topic); self.pubs[topic] = p; return p
    def create_timer(self, period, cb): self.timers.append([period, cb, 0.0])
    def get_logger(self): return Logger()
    def get_clock(self): return Msg(now=lambda: Msg(nanoseconds=int(SIM_T[0] * 1e9), to_msg=lambda: None))
    def destroy_node(self): pass

def add_mod(name, **attrs):
    m = types.ModuleType(name); m.__dict__.update(attrs); sys.modules[name] = m
add_mod("rclpy", init=lambda: None, ok=lambda: False, shutdown=lambda: None, spin=lambda n: None)
add_mod("rclpy.node", Node=Node); add_mod("rclpy.qos", qos_profile_sensor_data=None)
add_mod("std_msgs"); add_mod("std_msgs.msg", String=String, Bool=Bool, Float64=Float64)
add_mod("sensor_msgs"); add_mod("sensor_msgs.msg", LaserScan=LaserScan)
add_mod("geometry_msgs"); add_mod("geometry_msgs.msg", Twist=Twist, Point=Point)
add_mod("visualization_msgs"); add_mod("visualization_msgs.msg", Marker=Marker, MarkerArray=MarkerArray)

BRAIN = next((a for a in sys.argv[1:] if a.endswith(".py")),
             os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "soccer_bot", "soccer_brain.py"))
spec = importlib.util.spec_from_file_location("brain", BRAIN)
brain = importlib.util.module_from_spec(spec); spec.loader.exec_module(brain)
brain.time = types.SimpleNamespace(monotonic=lambda: SIM_T[0])

# ---------------- world ----------------
B = brain
rob = [0.0, 0.0, 0.0]
ball = [float(os.environ.get("BX", "1.5")), float(os.environ.get("BY", "0.0"))]; BALL_R = B.BALL_DIAMETER / 2
cone = (float(os.environ.get("CX", "2.5")), float(os.environ.get("CY", "0.0")), B.CONE_DEFAULT_WIDTH / 2)
GX = float(os.environ.get("GX", "3.556"))
goal_c = (GX, 0.0)
posts = [(GX, -B.GOAL_WIDTH / 2, 0.025), (GX, B.GOAL_WIDTH / 2, 0.025)]
axo = (GX + float(os.environ.get("AXO_BACK", "0.15")), 0.0, 0.08)
attached = [False]
ball0 = tuple(ball)
scenario = next((a for a in sys.argv[1:] if not a.endswith(".py")), "cone_on_path")
if scenario == "no_cone":
    cone = (3.0, 3.0, cone[2])

def to_robot(px, py):
    dx, dy = px - rob[0], py - rob[1]; c, s = math.cos(-rob[2]), math.sin(-rob[2])
    return dx * c - dy * s, dx * s + dy * c

def circles():
    # the LiDAR (13.4 cm high) is above the ball, so the ball is not in the scan
    out = [cone, axo] + posts
    if os.environ.get("WALLS"):
        W = float(os.environ["WALLS"])
        out += [(x * 0.1, s * W, 0.03) for x in range(-10, 45) for s in (-1, 1)]
    if os.environ.get("CLUTTER"):   # e.g. a bag and a table leg ~GOAL_WIDTH apart either side of the ball
        out += [(ball0[0], ball0[1] + 0.7, 0.03), (ball0[0], ball0[1] - 0.7, 0.03)]
    return out

def scan():
    lx, ly = B.LIDAR_X, B.LIDAR_Y
    c, s = math.cos(rob[2]), math.sin(rob[2])
    ox, oy = rob[0] + lx * c - ly * s, rob[1] + lx * s + ly * c
    ranges = []
    for i in range(360):
        a = rob[2] + math.radians(i)
        dx, dy = math.cos(a), math.sin(a); best = float("inf")
        for (cx, cy, r) in circles():
            fx, fy = ox - cx, oy - cy
            b = fx * dx + fy * dy; cc = fx * fx + fy * fy - r * r; disc = b * b - cc
            if disc >= 0:
                t = -b - math.sqrt(disc)
                if t > 0: best = min(best, t)
        ranges.append(best)
    return LaserScan(header=Msg(frame_id="base_laser"), angle_min=0.0, angle_increment=math.radians(1), ranges=ranges)

def cam():
    dets = []
    objs = [("cone", cone[:2], 0.2), ("axolotl", axo[:2], 0.25)]
    if not attached[0]:
        objs.append(("ball", ball, 0.2))
    for label, (px, py), size in objs:
        x, y = to_robot(px, py); x -= B.CAM_X
        if x <= 0.05: continue
        bearing = math.atan2(y, x)
        if abs(bearing) > math.radians(B.CAM_HFOV_DEG / 2): continue
        if label == "ball" and x < 0.30: continue          # below the camera view
        if label == "axolotl" and x < 0.55: continue       # too big / out of frame
        cx = 0.5 - bearing / math.radians(B.CAM_HFOV_DEG); half = 0.5 * size / x * 1.2
        if label == "ball":   # true apparent size, so the brain's pinhole range is right
            half = math.atan2(BALL_R, math.hypot(x, y)) / math.radians(B.CAM_HFOV_DEG)
        ymax = min(1.0, 0.5 + 0.15 / x) if label == "ball" else 0.5 + half
        dets.append({"label": label, "conf": 0.9, "bbox": [cx - half, ymax - 2 * half, cx + half, ymax],
                     "xyz": None if os.environ.get("NOSTEREO") else [-y, 0.0, x]})
    return String(data=json.dumps({"t": SIM_T[0], "w": 416, "h": 416, "dets": dets}))

node = B.SoccerBrain()
node.switch.dev = None      # ignore a real switch if this runs on the Pi
node.subs["/soccer/start"](Bool(data=True))
DT = 0.05; next_scan = next_cam = 0.0
min_cone_clear = 9.0
max_y = 0.0; max_x = -9.0
hit_cone = False
while SIM_T[0] < float(os.environ.get("TMAX", "60")) and node.state != "DONE":
    if SIM_T[0] >= next_scan: node.subs["/scan"](scan()); next_scan += 0.1
    if SIM_T[0] >= next_cam: node.subs["/soccer/detections"](cam()); next_cam += 1 / 15
    for t in node.timers:
        if SIM_T[0] >= t[2]: t[1](); t[2] += t[0]
    tw = node.pubs["/cmd_vel"].last
    v = tw.linear.x * 2.5 if tw else 0.0
    st = -tw.angular.z if tw else 0.0   # course vesc_twist_node: +angular.z = RIGHT
    rob[2] += v * math.tan(st * float(os.environ.get("MAXSTEER", "0.45"))) / 0.33 * DT
    rob[0] += v * math.cos(rob[2]) * DT; rob[1] += v * math.sin(rob[2]) * DT
    bx, by = to_robot(*ball)
    if not attached[0] and bx < B.FORK_TIP_X and abs(by - B.FORK_CENTER_Y) < B.FORK_GAP / 2 and bx > -0.1:
        attached[0] = True; print(f"{SIM_T[0]:6.2f}s SIM ball entered forks")
    if attached[0]:
        c, s = math.cos(rob[2]), math.sin(rob[2]); fx = B.FORK_TIP_X - 0.12
        if node.state != "BACK_AWAY" and node.state != "DONE":
            ball[:] = [rob[0] + fx * c, rob[1] + fx * s]
    node.switch.override = attached[0] and node.state not in ("BACK_AWAY", "DONE")
    # clearance between the cone and the robot's footprint (rectangle incl. forks)
    cxr, cyr = to_robot(cone[0], cone[1])
    dx = max(-0.42 - cxr, 0.0, cxr - B.FORK_TIP_X); dy = max(abs(cyr) - B.ROBOT_HALF_WIDTH, 0.0)
    d = math.hypot(dx, dy) - cone[2]
    if attached[0]:   # held ball sticks out in front of the forks
        bx_, by_ = to_robot(*ball); d = min(d, math.hypot(cxr - bx_, cyr - by_) - cone[2] - BALL_R)
    min_cone_clear = min(min_cone_clear, d)
    c_, s_ = math.cos(rob[2]), math.sin(rob[2])
    for (fx_, fy_) in ((B.FORK_TIP_X, B.ROBOT_HALF_WIDTH), (B.FORK_TIP_X, -B.ROBOT_HALF_WIDTH), (-0.42, B.ROBOT_HALF_WIDTH), (-0.42, -B.ROBOT_HALF_WIDTH)):
        max_y = max(max_y, abs(rob[1] + fx_ * s_ + fy_ * c_)); max_x = max(max_x, rob[0] + fx_ * c_ - fy_ * s_)
    if d < 0 and not hit_cone:
        hit_cone = True; print(f"{SIM_T[0]:6.2f}s SIM HIT cone in state {node.state}")
    if not attached[0] and math.hypot(ball[0] - cone[0], ball[1] - cone[1]) > 0 and False: pass
    if os.environ.get("TRACE") and abs(SIM_T[0] / 0.5 - round(SIM_T[0] / 0.5)) < 1e-6:
        print(f"T {SIM_T[0]:5.1f} {node.state:16s} rob=({rob[0]:.2f},{rob[1]:.2f},{math.degrees(rob[2]):.0f}) cmd=({node.cmd[0]:.2f},{node.cmd[1]:.2f}) goal={node.goal_src} note={node.note}")
    SIM_T[0] += DT

# rclpy rejects ints in float fields: check what we published
def floats(*vals): return all(isinstance(v, float) for v in vals)
bad = []
for m in node.pubs["/soccer/markers"].last.markers:
    if not floats(m.color.r, m.color.g, m.color.b, m.color.a, m.scale.x, m.scale.y, m.scale.z,
                  m.pose.position.x, m.pose.position.y) or not all(floats(p.x, p.y, p.z) for p in m.points):
        bad.append(m.id)
tw = node.pubs["/cmd_vel"].last
if not floats(tw.linear.x, tw.angular.z): bad.append("cmd_vel")
print("float-type check:", "OK" if not bad else f"FAILED {bad}")
print(f"END state={node.state} t={SIM_T[0]:.1f}s robot=({rob[0]:.2f},{rob[1]:.2f}) "
      f"ball=({ball[0]:.2f},{ball[1]:.2f}) cone_clearance={min_cone_clear:.2f} hit_cone={hit_cone} captured={node.captured}")
print(f"FIELD max_abs_y={max_y:.2f} max_x={max_x:.2f}")
print(f"BALLPOS {ball[0]:.3f} {ball[1]:.3f}")
print("ball-goal dist", round(math.hypot(ball[0] - goal_c[0], ball[1] - goal_c[1]), 2))
