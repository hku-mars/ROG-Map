#!/bin/bash
# Source ROS Noetic and the ROG-Map workspace, then run the given command.
set -e
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source /rog_ws/devel/setup.bash
exec "$@"
