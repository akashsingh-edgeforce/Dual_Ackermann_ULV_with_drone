#!/usr/bin/env bash
# Source ROS 2 + the workspace, then run whatever command was passed (default: bash).
set -e
source /opt/ros/humble/setup.bash
if [ -f /root/ackermann_ws/install/setup.bash ]; then
  source /root/ackermann_ws/install/setup.bash
fi
# make the drone mesh (model://) resolvable regardless of how the ws was built
export IGN_GAZEBO_RESOURCE_PATH="/root/ackermann_ws/install/ackermann_bot_description/share/ackermann_bot_description/models:${IGN_GAZEBO_RESOURCE_PATH}"
exec "$@"
