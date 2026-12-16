# Six-axis pick and place

The workcell uses a six-axis arm, two prismatic fingers and an 85 g flanged part. The arm moves the part 340 mm between trays. It uses measured joint feedback and reads the part pose from Fortress after each critical move. All motion takes place inside Gazebo.

![Recorded transfer in Fortress](media/workcell.gif)

## Run it

Use Ubuntu 22.04, ROS 2 Humble and Gazebo Fortress with the [workspace dependencies](ubuntu_setup.md). On an existing setup, install these additional packages.

```bash
sudo apt install ros-humble-moveit-ros-move-group ros-humble-moveit-planners-ompl \
  ros-humble-moveit-kinematics ros-humble-moveit-simple-controller-manager \
  ros-humble-joint-state-publisher
bash scripts/armctl.sh build
bash scripts/workcell.sh
```

The window opens, the task starts automatically, and the launcher closes the simulation after the final check. The launcher reserves localhost ROS domain 91, uses a new Gazebo partition, and writes launch and motion logs under `log/workcell/`. Run one task at a time. No COM port, joystick or network service is needed.

| Command | Behavior |
| --- | --- |
| `bash scripts/workcell.sh --headless` | Run the full contact and placement test without a viewer |
| `bash scripts/workcell.sh --target 0.455 -0.170 0.295` | Move the tool center to one XYZ position in meters, pointing down |
| `bash scripts/manual_arm.sh` | Open the separate six-joint manual simulator |

An unreachable or colliding target, partial straight-line path, rejected action, missed grasp or misplaced part fails the task. Ctrl+C closes the session. Each new run starts from a fresh world.

## How the motion works

1. The client reads the starting part pose and imports the bench, divider, trays and part collision shapes from the same SDF as the simulator. A deliberately folded pose must report a collision with the bench. That pose is never sent to the arm.
2. MoveIt solves the approach with KDL and plans a collision-checked joint path with OMPL RRTConnect. The remaining arm moves use the Cartesian path service with a 6 mm sampling step and collision checking. The program rejects partial paths.
3. The client keeps the planned joint positions, assigns segment times and submits position-only goals to the guarded controller. The gripper has a separate trajectory controller. Both run through Gazebo's single ros2_control manager.
4. The jaws move inward 26 mm each. The ledges under the flange lift the part through simulated contact. The attached object in MoveIt represents the carried collision geometry only. The simulator keeps a free rigid body under gravity throughout the task.
5. During landing, only the part and destination pad may touch in the planning scene. The client restores the check after release. The bench, divider and arm stay collision-checked. The final measurement occurs after withdrawal.

## Acceptance and evidence

| Check | Requirement |
| --- | --- |
| Initial center | Within 3 mm of (0.455, −0.170, 0.170) m |
| Lift | Within 12 mm of the expected raised center |
| Transfer | Within 14 mm of the expected center above the second tray |
| Final center | Within 12 mm of (0.455, 0.170, 0.170) m after release and withdrawal |
| Joint tracking | Final errors below 0.0005 rad per arm joint and 0.3 mm per finger |
| Cleanup | The launch group exits without forced termination |

The recording above comes from the local WSL2 Fortress viewer. It shows the motion in sequence, with a tighter crop after approach and captions timed to the motion log. The part rose from 0.170000 to 0.283496 m and finished at (0.455075, 0.170019, 0.169999) m. The center error was 0.08 mm in this simulated run. This result describes one fixture and one rigid-body model. No physical positioning accuracy or repeatability has been established.

The workcell uses the full illustrative link masses and inertias, example joint effort limits of 24, 32, 18, 8, 6 and 3 N·m, and a damping coefficient of 0.06. Each modeled finger weighs 64 g. The wrist mass includes its housing and palm as an approximation. The reference demo retains its original quarter-scale masses. Motor dynamics, structural compliance, manufacturing tolerances and real contact properties still require physical measurements. The planner knows the modeled scene only. It receives no depth-sensor updates. On Humble, the occupancy monitor can log an absent 3D sensor plugin at startup. The bench collision test checks that the explicit planning scene is active.

## Manual controls

The standalone Qt panel uses the reference arm and domain 96. Install the GUI development dependencies on the WSL host, then run the launcher from the checkout.

```bash
sudo apt install cmake g++ libignition-gui6-dev libignition-plugin-dev qtdeclarative5-dev \
  qml-module-qtquick-controls2 qml-module-qtquick-layouts
bash scripts/manual_arm.sh
```

![Arm control panel during the local window test](media/arm-desk.png)

Click the Gazebo window. Hold Q W E R T Y to increase joints 1–6 or A S D F G H to decrease them. Space stops jogging. F5 selects the keyboard. F6, F7 and F8 select the three STM32 pairs. The Windows relay opens only when joystick input is selected. Releasing the button, switching modes or losing focus ends a jog. A new press requires a centered release. The amber stripes on the base and wrist make axial rotation visible.

The joystick now issues 50 ms waypoints. With valid feedback, ending an active jog can replace its last waypoint with a single 20 ms hold at the measured position. The existing 250 ms input watchdog still governs a silent link. A button-release test and a link-loss test measure different behaviors.

In eight full-deflection shoulder releases through a virtual serial device, the previous 200 ms commands left about 4.5° of settled travel. After the change the largest sampled excursion was 0.091° and each settled error was below 0.01°. The corresponding peak tip displacement estimate is about 1.5 mm for the straight 0.92 m downstream chain. Measurements start at the button transition observed on the ROS input topic. Sampling can miss shorter transients. The regression checks both peak and settled displacement.

The paired-input test runs as part of the colcon suite. To exercise the panel driver without USB hardware, start a fresh headless reference simulation in a free ROS domain 97. Use the same overlay and domain for both terminals.

```bash
# Terminal 1
source install/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97 IGN_PARTITION=arm_panel_test ros2 launch robot_arm_bringup reference_arm_sim.launch.py
# Terminal 2
source install/setup.bash
cd scripts/desk
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97 python3 verify.py
```

Close the first launch after the checks finish. The test uses a local pseudo-terminal. The physical joystick was unavailable for this validation.
