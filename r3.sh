#!/usr/bin/env bash
set -e
umask 077
cd "$(dirname "$(readlink -f "$0")")"
source tools/robot_ros_env.bash "$PWD"
export ROS_DOMAIN_ID=99 PYTHONPATH="$PWD/src/rinbo_control:$PYTHONPATH"
exec /usr/bin/python3 -u tools/runaway/r3_trial.py "$@"
