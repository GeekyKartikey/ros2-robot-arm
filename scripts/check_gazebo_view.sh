#!/usr/bin/env bash
# CI only. Run inside an isolated virtual display after sourcing the overlay.
set -eo pipefail
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=93 IGN_PARTITION="view_$$"
export LIBGL_ALWAYS_SOFTWARE=1
ros2 launch robot_arm_bringup reference_arm_sim.launch.py gui:=true > gazebo-view.log 2>&1 &
launcher=$!
trap 'kill -INT "$launcher" 2>/dev/null || true; tail -60 gazebo-view.log' EXIT

# The viewer starts only after the controller spawner succeeds.
timeout 90 xdotool search --sync --onlyvisible --name 'Gazebo|Fortress|Ignition'
sleep 8
import -window root gazebo-view.png
# Read just the YAML goal, never execute commands from the Markdown.
goal=$(sed -n "/^ros2 action send_goal /,/^}'$/p" docs/quickstart.md | sed "1s/^[^']*'//;s/'$//")
timeout 45 ros2 action send_goal /arm_trajectory_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "$goal" | tee gazebo-action.log
grep -q 'SUCCEEDED' gazebo-action.log
xdotool search --onlyvisible --name 'Gazebo|Fortress|Ignition'
