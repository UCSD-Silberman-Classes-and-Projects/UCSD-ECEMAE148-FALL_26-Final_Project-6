"""ONE launch for a whole session (one terminal tab):
   course drivers (LD19 LiDAR -> /scan, vesc_twist_node <- /cmd_vel)
 + Foxglove bridge on port 8765  (connect to ws://100.99.8.91:8765)
 + oakd_detector + soccer_brain

  ros2 launch soccer_bot bringup.launch.py mode:=dry     # first runs: motors held at 0
  ros2 launch soccer_bot bringup.launch.py               # real run, then in tab 2: ros2 run soccer_bot cmd start

Optional switches: drivers:=false  foxglove:=false  autostart:=true  stereo:=true  subtype:=yolov8  conf:=0.2
The course drivers come from ucsd_robocar_nav2_pkg/all_nodes.launch.py, so
car_config.yaml (ld06: 1, oakd: 0, vesc_without_odom: 1) and node_config.yaml
(camera_nav_calibration: 0, camera_nav: 0) decide what it starts.
"""
import os
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def find(pkg, rel):
    try:
        path = os.path.join(get_package_share_directory(pkg), rel)
        return path if os.path.isfile(path) else None
    except PackageNotFoundError:
        return None


def generate_launch_description():
    ld = LaunchDescription([
        DeclareLaunchArgument("mode", default_value="run"),
        DeclareLaunchArgument("autostart", default_value="false"),
        DeclareLaunchArgument("drivers", default_value="true"),
        DeclareLaunchArgument("foxglove", default_value="true"),
        DeclareLaunchArgument("blob", default_value="/home/projects/shared_models/fredrick_detection.blob"),
        DeclareLaunchArgument("stereo", default_value="false"),  # true = try OAK-D depth (failed on 3.12 so far)
        SetEnvironmentVariable("SOCCER_STEREO", LaunchConfiguration("stereo")),
        DeclareLaunchArgument("subtype", default_value="yolov11"),   # YOLO decoder: yolov11, yolov8, yolov5, none
        SetEnvironmentVariable("SOCCER_YOLO_SUBTYPE", LaunchConfiguration("subtype")),
        DeclareLaunchArgument("conf", default_value=""),             # debug: one threshold for every class, e.g. 0.2
        SetEnvironmentVariable("SOCCER_DEBUG_CONF", LaunchConfiguration("conf")),
        SetEnvironmentVariable("SOCCER_BLOB", LaunchConfiguration("blob")),
    ])

    drivers = find("ucsd_robocar_nav2_pkg", "launch/all_nodes.launch.py")
    if drivers:
        ld.add_action(IncludeLaunchDescription(AnyLaunchDescriptionSource(drivers),
                                               condition=IfCondition(LaunchConfiguration("drivers"))))
    else:
        ld.add_action(LogInfo(msg="[bringup] ucsd_robocar_nav2_pkg all_nodes.launch.py not found - no LiDAR/VESC"))

    fox = find("foxglove_bridge", "launch/foxglove_bridge_launch.xml")
    if fox:
        ld.add_action(IncludeLaunchDescription(
            AnyLaunchDescriptionSource(fox),
            launch_arguments={"port": "8765"}.items(),
            condition=IfCondition(LaunchConfiguration("foxglove"))))
        ld.add_action(LogInfo(msg="[bringup] Foxglove: ws://100.99.8.91:8765"))
    else:
        ld.add_action(LogInfo(msg="[bringup] foxglove_bridge not found - no Foxglove"))

    ld.add_action(Node(package="soccer_bot", executable="oakd_detector", name="oakd_detector", output="screen"))
    ld.add_action(Node(package="soccer_bot", executable="soccer_brain", name="soccer_brain", output="screen",
                       parameters=[{"mode": LaunchConfiguration("mode"),
                                    "autostart": LaunchConfiguration("autostart")}]))
    return ld
