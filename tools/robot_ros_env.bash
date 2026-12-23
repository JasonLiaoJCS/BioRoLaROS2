# Source with the absolute workspace path as the first argument.
if [[ ! -r /opt/ros/humble/setup.bash || ! -r /opt/ros/humble/local_setup.bash ]]; then
  echo '找不到 ROS 2 Humble。請先安裝；可用 ./robot.sh --demo 練習選單。' >&2
  return 1
fi
if [[ ! -r "$1/install/setup.bash" || ! -r "$1/install/local_setup.bash" ]]; then
  printf '工作區缺少啟動檔。請在 %s 編譯工作區，或用 ./robot.sh --demo 練習選單。\n' "$1" >&2
  return 1
fi
# colcon normally loads Humble automatically. Older builds may omit that prefix.
if ! grep -Fxq 'COLCON_CURRENT_PREFIX="/opt/ros/humble"' "$1/install/setup.bash"; then
  source /opt/ros/humble/setup.bash
fi
source "$1/install/setup.bash"
# UDP only: Fast DDS shared memory can freeze a process for 333 ms when another one starts.
if [[ -z ${FASTRTPS_DEFAULT_PROFILES_FILE:-} ]]; then
  if [[ -r "$1/config/dds/udp_only.xml" ]]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="$1/config/dds/udp_only.xml"
  else
    echo '找不到 config/dds/udp_only.xml，ROS 會改用共享記憶體，Bridge 可能短暫卡住。' >&2
  fi
fi
