#!/usr/bin/env bash
# Run in a SECOND terminal inside finale_fredrick:
#   docker exec -it finale_fredrick bash
#   bash /home/projects/ros2_ws/src/team6_soccer_bot/soccer_bot/start_foxglove.sh
# Then in Foxglove: Open connection -> Foxglove WebSocket -> ws://100.99.8.91:8765
# Keeps the display load off the terminal running the detector/brain.
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
for f in /home/projects/*/install/setup.bash /home/projects/ros2_ws/install/setup.bash; do
  [ -f "$f" ] && source "$f"
done
if ! ros2 pkg prefix foxglove_bridge >/dev/null 2>&1; then
  echo "foxglove_bridge missing. Install once with:"
  echo "  apt update && apt install -y ros-${ROS_DISTRO:-jazzy}-foxglove-bridge"
  exit 1
fi
echo "Connect Foxglove to ws://100.99.8.91:8765  (Pi IPs here: $(hostname -I))"
ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765 \
  topic_whitelist:="['/oakd/rgb/compressed','/scan','/soccer/.*','/cmd_vel','/tf','/tf_static']"
