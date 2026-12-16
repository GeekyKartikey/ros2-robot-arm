#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
root=$(pwd -P)
export ARM_DESK_DIR="$root/scripts/desk"
export IGN_GUI_PLUGIN_PATH="$root/build/arm-desk"
export GZ_GUI_PLUGIN_PATH="$IGN_GUI_PLUGIN_PATH"
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1 IGN_PARTITION=robot_arm_manual_96
export GZ_PARTITION="$IGN_PARTITION" IGN_IP=127.0.0.1 GZ_IP=127.0.0.1
export ROS_LOG_DIR="$root/log/manual/ros" QT_QPA_PLATFORM=xcb
export PATH="$PATH:/mnt/c/WINDOWS/System32/WindowsPowerShell/v1.0"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LP_NUM_THREADS=3
mkdir -p "$ROS_LOG_DIR"
source /opt/ros/humble/setup.bash
source "$root/install/setup.bash"
test "$(ros2 pkg prefix robot_arm_bringup)" = "$root/install/robot_arm_bringup"
cd "$root/log/manual"
exec 9>>session.lock
if ! flock -n 9; then
  echo "The arm is already running. Switch to its Gazebo window."
  exit 2
fi
cmake -S "$ARM_DESK_DIR" -B "$IGN_GUI_PLUGIN_PATH"
cmake --build "$IGN_GUI_PLUGIN_PATH" --parallel 2
nodes=$(ros2 node list --no-daemon)
if [ -n "$nodes" ]; then
  echo "ROS domain 96 is busy. Close the other arm session first."
  exit 1
fi
echo "Opening the manual robot arm in Gazebo Fortress. Close Gazebo to stop."
setsid env --default-signal=INT ros2 launch robot_arm_bringup reference_arm_sim.launch.py gui:=true >manual.log 2>&1 9>&- &
sim=$!
cleanup() {
  rc=$?
  trap - EXIT INT HUP TERM
  set +e
  kill -INT "$sim" 2>/dev/null
  for sig in NONE TERM KILL; do
    if [[ "$sig" != NONE ]]; then kill -s "$sig" -- "-$sim" 2>/dev/null || break; fi
    for i in {1..35}; do kill -0 -- "-$sim" 2>/dev/null || break 2; sleep .2; done
  done
  wait "$sim" 2>/dev/null
  if (( rc != 0 )); then tail -30 manual.log; fi
  echo "Arm session stopped (status $rc)."
  exit "$rc"
}
trap cleanup EXIT
trap 'exit 0' HUP INT TERM
echo "$$" >session.pid
for i in {1..90}; do
  kill -0 "$sim" 2>/dev/null || exit 1
  viewer=$(sed -nE 's/.*\[ign-[0-9]+\]: process started with pid \[([0-9]+)\].*/\1/p' manual.log | sed -n '2p')
  if [[ -n "$viewer" ]]; then break; fi
  sleep 1
done
test -n "$viewer" || { echo "Viewer startup timed out."; exit 1; }
echo "Use the keys in Gazebo, with the window in focus."
echo "J1-J6   Q W E R T Y (+)  /  A S D F G H (-)"
echo "F5 keyboard   F6/F7/F8 joystick pairs   Space stop"
while kill -0 "$viewer" 2>/dev/null; do
  kill -0 "$sim" 2>/dev/null || exit 1
  sleep 1
done
if grep -Eq 'process has died.*ign gazebo -g|Failed to instantiate QML|Failed to load default config|Traceback' manual.log; then exit 1; fi
