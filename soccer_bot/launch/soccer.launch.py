"""Starts the two Team 6 nodes. LiDAR + VESC drivers are started separately
(course launch), Foxglove bridge in a second terminal (start_foxglove.sh).

  ros2 launch soccer_bot soccer.launch.py                 # drives (after /soccer/start)
  ros2 launch soccer_bot soccer.launch.py mode:=dry       # everything runs, motors held at 0
  ros2 launch soccer_bot soccer.launch.py autostart:=true # no start message needed
  ros2 launch soccer_bot soccer.launch.py blob:=/path/other.blob
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="run"),
        DeclareLaunchArgument("autostart", default_value="false"),
        DeclareLaunchArgument("blob", default_value="/home/projects/shared_models/fredrick_detection.blob"),
        SetEnvironmentVariable("SOCCER_BLOB", LaunchConfiguration("blob")),
        Node(package="soccer_bot", executable="oakd_detector", name="oakd_detector", output="screen"),
        Node(package="soccer_bot", executable="soccer_brain", name="soccer_brain", output="screen",
             parameters=[{"mode": LaunchConfiguration("mode"),
                          "autostart": LaunchConfiguration("autostart")}]),
    ])
