#!/usr/bin/env bash
# Source ROS Noetic and the catkin workspace, then run the given command.
set -e
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source /catkin_ws/devel/setup.bash
exec "$@"
