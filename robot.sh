#!/usr/bin/env bash
set -eo pipefail
launcher=$(realpath -e -- "${BASH_SOURCE[0]}")
workspace=${launcher%/*}

if [[ ${1:-} == tools ]]; then
  shift
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-99}"
  export PYTHONPATH="$workspace/src/rinbo_control${PYTHONPATH:+:$PYTHONPATH}"
  exec /usr/bin/python3 -m rinbo_control.operator_tools "$@"
fi

# argparse handles combinations and errors. Help and rehearsal only use source files.
offline=false
for arg in "$@"; do
  case "$arg" in
    -h|--help|--demo|recent|sd) offline=true; break ;;
  esac
done

if [[ $offline == false ]]; then
  source "$workspace/tools/robot_ros_env.bash" "$workspace"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-99}"
export PYTHONPATH="$workspace/src/rinbo_control${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 -m rinbo_control.console "$@"
