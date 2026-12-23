#!/usr/bin/env bash
set -eo pipefail
cd /home/jetson/rinbo_ros_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-99}"
# UDP only: Fast DDS shared memory can freeze a process for 333 ms when another one starts.
if [[ -z ${FASTRTPS_DEFAULT_PROFILES_FILE:-} ]]; then
  if [[ -r "$PWD/config/dds/udp_only.xml" ]]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/config/dds/udp_only.xml"
  else
    echo '找不到 config/dds/udp_only.xml，ROS 會改用共享記憶體，Bridge 可能短暫卡住。' >&2
  fi
fi
# Load the installed release so deployment and rollback affect the next process.
export PYTHONPATH="$PWD/install/rinbo_control/lib/python3.10/site-packages${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 -m rinbo_control.panel_server "$@"
