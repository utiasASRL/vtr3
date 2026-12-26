#!/bin/bash
# Source ROS 2 and VT&R3, then run the command.
source /opt/ros/humble/setup.bash
source /opt/vtr3/src/main/install/setup.bash
exec "$@"
