# Hardware-free quickstart

This learning path uses the existing six-joint simulated reference arm. It requires no STM32, motor, physical joystick, Windows COM port, or graphical display. Native Ubuntu 22.04 and Ubuntu 22.04 under WSL2 are the target environments. Installation needs internet access; the installed simulation can run locally offline.

## 1. Prepare a Humble workspace

Follow the signed ROS apt repository setup in the [official Humble instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) and the repository's [Ubuntu setup guide](ubuntu_setup.md). Install the development and Fortress dependencies as described there. Do not use Gazebo Classic or mix ROS distributions.

From a fresh Bash shell:

```bash
git clone https://github.com/nlmehmet/ros2-robot-arm.git
cd ros2-robot-arm
source /opt/ros/humble/setup.bash
# Initialize rosdep only if it has not already been initialized.
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update --rosdistro humble
sudo apt install ros-humble-ros-gz ros-humble-gz-ros2-control ros-humble-ros2controlcli
rosdep install --from-paths src --ignore-src --rosdistro humble --skip-keys ament_python -r -y
bash scripts/armctl.sh build
bash scripts/armctl.sh doctor
```

Stop at the first error. The doctor requires an installed workspace overlay, so run it after the build. See [Ubuntu setup](ubuntu_setup.md) for prerequisite packages, discovery and troubleshooting. Use one checkout, not a nested workspace.

## Gazebo window

After step 1, use this standalone simulation on Ubuntu Desktop or Windows 11 with WSLg. Stop other arm sessions first. In **both terminals**, start at the repository root and run the following setup. Use the same unused domain and partition in each.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=93 IGN_PARTITION=arm_view_93
```

**Terminal A** starts Fortress with the six-axis arm and no joystick.

```bash
ros2 launch robot_arm_bringup reference_arm_sim.launch.py gui:=true
```

The window opens after controller startup. Double-click `reference_arm` in the Entity Tree to focus the camera. The small box at the origin belongs to the physics test. The arm is at x = 2 m. Keep simulation time running.

**Terminal B** checks readiness. Confirm that both controllers are active before sending the simulated motion.

```bash
ros2 control list_controllers
```

This goal turns the base, moves all six joints, then returns to zero. Watch the arm and check for a successful action result.

```bash
ros2 action send_goal /arm_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory '{
  trajectory: {
    joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
    points: [
      {positions: [0.2, 0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 2}},
      {positions: [-0.1, 0.1, -0.1, 0.1, -0.1, 0.1], time_from_start: {sec: 5}},
      {positions: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 8}}
    ]
  }
}'
```

Closing the viewer leaves the server running. Reconnect with `ign gazebo -g` from terminal B. Stop the whole session with Ctrl+C in terminal A. If graphics fail, check `echo "$DISPLAY"` and try `LIBGL_ALWAYS_SOFTWARE=1 ign gazebo -g` from terminal B. On a machine without a desktop, use step 2 instead.

## 2. Explore the ROS graph without hardware

In terminal A, at the checkout root:

```bash
bash scripts/armctl.sh start --headless
```

Wait for startup to complete. In terminal B, from the same checkout:

```bash
bash scripts/armctl.sh status
```

The helper uses a local ROS domain and Ignition partition; keep the same settings in both terminals. Inspect the six joint names, controller status, simulation clock and feedback. An empty graph or missing feedback means startup has not succeeded. Stop terminal A with Ctrl+C before the next exercise.

## 3. Run a measured motion exercise

This existing integration runner starts and stops its own simulation. Do not run it while another arm simulation is active on the selected domain.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
# Choose an unused ROS domain; 93 is an example.
python3 src/robot_arm_bringup/test/phase2b_trajectory.py --domain 93
```

Expected behavior (not a new test result): first the runner moves joint_1 to 0.20 rad and checks feedback within 0.02 rad; then it exercises a six-joint goal, invalid goals and command bounds. It reports launch logs and fails if acceptance checks fail. Read the [trajectory test guide](phase2b_control.md) for the full contract.

For fault recovery and cancellation exercises, follow the [Phase 3 guide](phase3_motion_tests.md). For synthetic joystick input, follow the [Phase 4 guide](phase4_sim_joystick.md). These do not require a physical controller.

## 4. Validate and share results

```bash
python3 -m unittest discover -s tests -v
bash scripts/armctl.sh test
```

Report the exact commit, host and ROS/Gazebo versions, observed result, failures and skips. A structural check is not a simulation acceptance test. Report reproducible problems through the [issue tracker](https://github.com/nlmehmet/ros2-robot-arm/issues), removing secrets, local usernames and device identifiers from logs. See [CONTRIBUTING](../CONTRIBUTING.md).

## Next steps

- Learn the package boundaries in [architecture](architecture.md).
- Compare your results with the existing [engineering evidence](engineering_audit.md).
- Add physical joystick input only after the software-only path works; use the [STM32 guide](stm32_joystick_firmware.md) and [Turkish operator guide](joystick_operator_tr.md).

All motion is simulated. The reference model's illustrative masses, dimensions and limits are not validated real hardware specifications. This is not a real motor-control or hardware safety tutorial.
