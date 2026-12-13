#!/usr/bin/env bash
set -eo pipefail
cd /home/jetson/rinbo_ros_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-99}"
# Load the installed release so deployment and rollback affect the next process.
export PYTHONPATH="$PWD/install/rinbo_control/lib/python3.10/site-packages${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 -m rinbo_control.panel_server "$@"
