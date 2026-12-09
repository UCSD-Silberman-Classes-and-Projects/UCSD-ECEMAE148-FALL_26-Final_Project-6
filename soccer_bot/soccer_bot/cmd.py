#!/usr/bin/env python3
"""Second-tab helper so you don't need long `ros2 topic` commands.

  ros2 run soccer_bot cmd start        # begin a run
  ros2 run soccer_bot cmd stop         # stop the wheels now
  ros2 run soccer_bot cmd status       # one snapshot of /soccer/debug (state, captured, switch, what's seen)
  ros2 run soccer_bot cmd watch        # status every second (Ctrl-C to quit)
  ros2 run soccer_bot cmd press        # fake a capture-switch press (bench testing)
  ros2 run soccer_bot cmd release      # undo the fake press
"""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

PUBS = {"start": ("/soccer/start", True), "stop": ("/soccer/stop", True),
        "press": ("/soccer/capture_override", True), "release": ("/soccer/capture_override", False)}


def show(d):
    seen = ", ".join(f"{k} {v}" for k, v in (d.get("seen") or {}).items()) or "nothing"
    print(f"state={d['state']} mode={d['mode']} captured={d['captured']} switch={d['switch_raw']} "
          f"cam_ok={d['cam_ok']} lidar_ok={d['lidar_ok']} | sees: {seen} | goal={d['goal_src']} "
          f"| ball_dist={d.get('ball_dist_m')} ball_bearing={d.get('ball_bearing_deg')} "
          f"| steer={d['cmd_steer']} thr={d['cmd_throttle']} {d.get('note') or ''}")
    if d.get("nearest_front"):
        print(f"   nearest LiDAR object ahead: {d['nearest_front']}")


def main():
    what = sys.argv[1] if len(sys.argv) > 1 else "status"
    rclpy.init()
    node = Node("soccer_cmd")
    if what in PUBS:
        topic, val = PUBS[what]
        pub = node.create_publisher(Bool, topic, 10)
        t0 = time.time()
        while pub.get_subscription_count() == 0 and time.time() - t0 < 3.0:
            rclpy.spin_once(node, timeout_sec=0.1)
        for _ in range(3):
            pub.publish(Bool(data=val))
            rclpy.spin_once(node, timeout_sec=0.05)
        print(f"sent {what}" + ("" if pub.get_subscription_count() else "  (WARNING: soccer_brain is not running)"))
    elif what in ("status", "watch"):
        last = {}
        node.create_subscription(String, "/soccer/debug", lambda m: last.update(d=json.loads(m.data)), 10)
        try:
            while True:
                last.clear()
                t0 = time.time()
                while "d" not in last and time.time() - t0 < 3.0:
                    rclpy.spin_once(node, timeout_sec=0.1)
                if "d" in last:
                    show(last["d"])
                else:
                    print("no /soccer/debug - is the bringup running?")
                if what == "status":
                    break
                time.sleep(1.0)
        except KeyboardInterrupt:
            pass
    else:
        print(__doc__)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
