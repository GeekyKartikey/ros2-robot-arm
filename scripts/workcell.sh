#!/bin/bash
# The workcell never launches a physical driver or opens a serial port.
set -eo pipefail
cd "$(dirname "$0")/.."
root=$(pwd -P)
gui=true
if [[ "${1:-}" == --headless ]]; then gui=false; shift; fi
if (( $# != 0 )) && [[ $# != 4 || "$1" != --target ]]; then
  echo "Usage: bash scripts/workcell.sh [--headless] [--target X Y Z]" >&2
  exit 2
fi
source /opt/ros/humble/setup.bash
source "$root/install/setup.bash"
test "$(ros2 pkg prefix robot_arm_bringup)" = "$root/install/robot_arm_bringup"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=91 IGN_IP=127.0.0.1 GZ_IP=127.0.0.1
export IGN_PARTITION="workcell_$$" GZ_PARTITION="workcell_$$"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LP_NUM_THREADS=4 QT_QPA_PLATFORM=xcb
unset IGN_RELAY ARM_DESK_DIR
mkdir -p log/workcell
exec 9>>log/workcell/session.lock
flock -n 9 || { echo 'Another workcell is active.' >&2; exit 1; }
log=$(mktemp -d "$root/log/workcell/run-XXXXXX")
export ROS_LOG_DIR="$log/ros"
mkdir -p "$ROS_LOG_DIR"
echo "Workcell logs in $log"
nodes=$(ros2 node list --no-daemon --spin-time 1)
[[ -z "$nodes" ]] || { echo 'ROS domain 91 is in use.' >&2; exit 1; }
setsid env --default-signal=INT ros2 launch robot_arm_bringup workcell.launch.py "gui:=$gui" >"$log/launch.log" 2>&1 9>&- &
server=$!
cleanup() {
  rc=$?
  trap - INT HUP EXIT TERM
  set +e
  # ROS launch propagates SIGINT. Signal the whole group only for orphan cleanup.
  kill -INT "$server" 2>/dev/null
  for i in {1..60}; do kill -0 -- "-$server" 2>/dev/null || break; sleep .2; done
  if kill -0 -- "-$server" 2>/dev/null; then
    echo 'Simulator did not stop in time.' >&2
    kill -TERM -- "-$server" 2>/dev/null
    sleep 1
    kill -KILL -- "-$server" 2>/dev/null
    rc=1
  fi
  wait "$server"
  if grep -Eq 'Segmentation fault|process has died.*exit code -(11|6)|Traceback' "$log/launch.log"; then rc=1; fi
  if ((rc)); then tail -28 "$log/launch.log" >&2; fi
  exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
if [[ $gui == true ]]; then
  timeout 70 ign topic -e -n 1 -t /gui/camera/pose >/dev/null
  sleep 2
fi
python3 -u scripts/workcell.py "$@" 9>&- | tee "$log/motion.log"
if [[ $gui == true ]]; then sleep 3; fi
