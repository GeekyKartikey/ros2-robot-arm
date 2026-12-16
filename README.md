# ROS 2 Robot Arm

[![ROS 2 Humble / Gazebo CI](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/ros-humble-simulation.yml/badge.svg?branch=main)](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/ros-humble-simulation.yml)
[![STM32 firmware CI](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/stm32-validation.yml/badge.svg?branch=main)](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/stm32-validation.yml)
[![Operator tools CI](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/operator-tools.yml/badge.svg?branch=main)](https://github.com/nlmehmet/ros2-robot-arm/actions/workflows/operator-tools.yml)

**Move a part between two trays with a six-axis robot arm in Gazebo Fortress.**
MoveIt 2 plans the approach and Cartesian paths. A two-finger gripper lifts an 85 g part through simulated contact. The program measures where the part lands after release.

![Gazebo pick and place with a 340 mm transfer](docs/media/workcell.gif)

### Try the arm

After [installing the dependencies](docs/workcell.md#run-it) and building the workspace, choose one command.

| Command | Task |
| --- | --- |
| `bash scripts/workcell.sh` | Watch the autonomous pick and place |
| `bash scripts/workcell.sh --headless` | Check the grasp, transfer, release and final position |
| `bash scripts/workcell.sh --target 0.455 -0.170 0.295` | Plan to an XYZ target in meters |
| `bash scripts/manual_arm.sh` | Drive all six joints with the keyboard or STM32 joystick |

[See the controls, measured results and modeling assumptions](docs/workcell.md). The target is Ubuntu 22.04 in Windows 11 WSL2 with ROS 2 Humble and Gazebo Fortress.
The firmware provides input only. All actuators are simulated. The badges show main-branch history.

## Who this project is for

This repository is a reproducible learning reference for robotics students,
educators and ROS 2 developers exploring six-axis simulation, standard trajectory
interfaces, embedded joystick input and fault recovery. The hardware-free
path lets readers study the same simulation without purchasing a robot or STM32.

- **New to the project?** Follow the [hardware-free quickstart](docs/quickstart.md).
- **Teaching or learning ROS 2?** Work through the measured [motion and fault exercises](docs/phase3_motion_tests.md).
- **Exploring embedded input?** Read the [STM32 serial protocol](docs/stm32_joystick_protocol.md) and the synthetic test documentation.
- **Want to contribute?** See [CONTRIBUTING](CONTRIBUTING.md) and the [issue tracker](https://github.com/nlmehmet/ros2-robot-arm/issues).

This is a simulation-first educational project, not a production robot driver.
The repository documents local and hosted validation evidence separately;
independent classroom adoption and third-party usage have not been established here.

## Set up and start

Install the Humble, Fortress, ros2_control and RViz2 packages listed in the
[Ubuntu setup guide](docs/ubuntu_setup.md). For physical input use an STM32F103C8T6,
a 3.3 V two-axis joystick with a normally open switch, and a USB data cable.
See the [wiring and firmware guide](docs/stm32_joystick_firmware.md) and
[serial protocol](docs/stm32_joystick_protocol.md). Keep the STM32 owned by
Windows while using its COM port. The tested port was COM3.
Center the joystick and release the deadman before plugging in the STM32.
Keep the stick still during the board’s startup calibration.

From the WSL checkout:

```bash
bash scripts/armctl.sh build
bash scripts/armctl.sh doctor
bash scripts/armctl.sh console --windows-com COM3 --modes
```

Use `bash scripts/armctl.sh start --windows-com COM3` for one terminal with
base and shoulder control. Use `bash scripts/armctl.sh start --headless`
for simulation without a device or display. Once installed, the model,
serial relay and operator tools work offline. Stop with **Q** in the
three-terminal console or **Ctrl+C** in the foreground terminal.

### Windows desktop shortcuts

Run the desired commands from WSL. Each manages one named shortcut.

| Shortcut | Setup command | Opens |
| --- | --- | --- |
| ROS 2 Robot Arm | `python3 scripts/create_windows_launcher.py` | One terminal, headless Gazebo and RViz2 |
| ROS 2 Robot Arm - 3 Terminals | `python3 scripts/create_windows_launcher.py --three-terminals` | COM3, simulation and operator terminals plus RViz2 |
| ROS 2 Robot Arm - Kaynak Dosyalar | `python3 scripts/create_windows_launcher.py --source-files` | The current WSL checkout in Windows File Explorer |

### Joystick modes

| Mode | Operator terminal | RViz2 shortcut | X axis | Y axis |
| --- | --- | --- | --- | --- |
| 1 (default) | **1** | **F6** | `joint_1` base yaw | `joint_2` shoulder pitch |
| 2 | **2** | **F7** | `joint_3` elbow pitch | `joint_4` roll |
| 3 | **3** | **F8** | `joint_5` wrist pitch | `joint_6` tool roll |

In the three-terminal session, native Qt shortcuts in the focused RViz2
window call the same atomic mode service as terminal **1–3**. Center the
joystick, release the deadman, then press it with the stick still centered before
moving. Each mode change requires a fresh release and press. On a loss of
communication the bridge locks. After the link returns, use **R** or
`bash scripts/armctl.sh rearm` and wait for a fresh released sample. The
watchdog, trajectory guard and model limits are simulation safeguards.
See the [Turkish operator and presentation guide](docs/joystick_operator_tr.md).

## Architecture

The diagram shows the STM32 reference path. The [autonomous workcell](docs/workcell.md) runs in a separate simulation with a planning-only MoveIt node and separate arm and finger controllers.

```mermaid
flowchart LR
  J["STM32 + physical X/Y + deadman"] -->|"USB CDC, Windows COM3"| W["PowerShell reader"]
  W -->|"WSL interop, local PTY"| B["ROS 2 STM32 bridge"]
  B -->|"Joy + fault state"| T["Simulation joystick teleop"]
  K["Terminal 1–3"] --> O["Operator supervisor"]
  O -->|"Validated mode parameters"| T
  V -->|"F6–F8, same mode service"| T
  T -->|"Bounded JointTrajectory"| C["Guarded ros2_control controller"]
  U["URDF/Xacro"] --> G["Gazebo Fortress server"]
  C --> G
  G -->|"Joint states and clock"| T
  G -->|"Joint states"| V["RViz2 Orbit view, 15 FPS target"]
  G --> O
  B --> O
```

## Demonstration and evidence

[Watch the existing measured simulation telemetry animation and see its capture conditions](docs/simulation_demo.md).
The animation is generated from virtual STM32 input and measured Gazebo joint states, not a live video.

![Actual RViz reference model rendering](docs/media/rviz-reference.png)

![Local WSL2 RViz2 capture with Move Camera active and live Gazebo joint feedback](docs/media/rviz-wsl2-operator.png)

The local screenshot shows Move Camera selected and RViz2 displaying 15 fps
while rendering the live WSL2 simulation. The preceding image is an
actual 1280 × 800 static reference-pose screenshot from
[hosted visualization CI](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46492980382).
The [simulation telemetry GIF](docs/media/stm32-joint-feedback.gif) uses
[measured Gazebo feedback](docs/media/stm32-joint-feedback.json) from a
[virtual STM32 serial test](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46489065781).
The [tracking chart](docs/media/simulation-tracking-evidence.svg) summarizes a
[hosted ROS integration run](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46478676562).
These visuals retain their original capture conditions.

On the WSL2 host, the physical STM32 joystick drove all six simulated joints.
Base and shoulder moved independently in all four directions and together
diagonally. The elbow traversed −39.83° to +62.53° in a separate physical test.
Native RViz2 accepted 14 physical F6/F7/F8 presses across three desktop starts.
A held deadman blocked movement across mode selection. A fresh centered
press after release then moved J5 +22.79°. See the
[engineering audit](docs/engineering_audit.md) for physical and PTY checks,
COM3 recovery evidence, stability results and limitations.

## Workspace

The repository root is the colcon workspace. `src/` contains:

- `robot_arm_description` — ament_cmake package with the illustrative six-joint Xacro model and its RViz configuration. Measured geometry and meshes are planned.
- `robot_arm_bringup` — ament_cmake; reference arm launch composition and environment configuration.
- `robot_arm_control` — ament_cmake; simulation trajectory controller, input bridge and host transport tests; no physical actuator backend.
- `robot_arm_teleop` — ament_python; joystick command translation for the reference arm simulation.
- `robot_arm_interfaces` — ament_cmake; reserved message/service/action contracts, with no generated interfaces yet.

See [architecture](docs/architecture.md), [development phases](docs/development_plan.md), [reference model](docs/reference_robot_model.md), [Ubuntu installation and validation](docs/ubuntu_setup.md), and [engineering rules](AGENTS.md).

## Offline telemetry analysis (no ROS or hardware required)

Analyze the existing measured simulation trace using only Python 3:

```bash
python3 scripts/analyze_joint_trace.py docs/media/stm32-joint-feedback.json
```

The reusable analyzer reports sampling intervals, per-joint range, net motion,
sampled travel and finite-difference speed. It validates input and supports
JSON output for downstream tools. See the [telemetry analysis tutorial](docs/telemetry_analysis.md)
for the input schema, limitations and learning exercise.

## Offline validation

From the repository root, with Python 3 installed:

```bash
python3 -m unittest discover -s tests -v
```

These tests validate package metadata, local dependency boundaries, install rules, Python packaging, and the reference model's structure. A Xacro expansion test runs only if xacro is available. They do not replace a ROS build.

## Target machine setup

Install ROS 2 Humble using the official Ubuntu deb instructions at <https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html>. Keep repository signatures and TLS verification enabled. Then install the workspace development tools:

```bash
sudo apt update
sudo apt install build-essential cmake python3-setuptools python3-colcon-common-extensions python3-rosdep ros-humble-ros-base
# Run once per machine, only if rosdep has not already been initialized:
sudo rosdep init
rosdep update
```

With this checkout as the current directory:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble --skip-keys ament_python -r -y
colcon list
colcon build --symlink-install --event-handlers console_direct+
source install/setup.bash
ros2 pkg prefix robot_arm_description
ros2 pkg prefix robot_arm_bringup
ros2 pkg prefix robot_arm_control
ros2 pkg prefix robot_arm_teleop
ros2 pkg prefix robot_arm_interfaces
python3 -m unittest discover -s tests -v
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

All five packages must build and resolve from this workspace's install directory. Colcon exercises the installed headless TF and Fortress launches, including trajectory faults and synthetic joystick input. Run the root structural suite separately.

Install the simulator integration as documented in the Ubuntu guide (the hosted CI uses the current Humble-compatible packages):

```bash
sudo apt install ros-humble-ros-gz ros-humble-gz-ros2-control ros-humble-ros2controlcli
```

See the [reference arm launch guide](src/robot_arm_bringup/launch/README.md) for Phase 1B bringup. Fortress is the Gazebo Sim generation paired with ROS 2 Humble; Humble-era integration packages and APIs may retain Ignition/`ign` names. See the Ubuntu guide for package availability checks before installing. Physical devices and GUI tools are not required for the headless simulation checks.

## Known limitations

- If the STM32 rejects its startup center, Windows can open COM3 while
  receiving zero bytes. Reconnect USB with the stick centered and the
  deadman released, then start a new operator session.
- Intermittent Windows COM3 read cancellations (`0x800703E3`) during
  operation remain unresolved. After a link interruption, motion requires
  explicit rearm and a fresh deadman press. See the
  [COM3 investigation](docs/engineering_audit.md#com3-reliability-and-rclpy-report).
- The illustrative geometry and quarter-mass simulation are unsuitable for
  selecting real motors or qualifying a physical arm. Physical actuation
  is outside scope.
- Static screenshots and telemetry are available. A recorded live
  classroom presentation is still pending.
- Review third-party notices and media rights before release. Do not redistribute
  compiled firmware until its LGPL obligations and USB VID/PID are resolved.

## Automated firmware and workspace checks

The GitHub-hosted validation workflow runs structural Python checks with the package parser and Xacro available, and the C/C++ host firmware test. A separate job cross-compiles the firmware against the pinned libopencm3 revision and prints artifact hashes. No physical board or motor actuation is involved. Physical USB enumeration and hardware acceptance remain separate checks.

## Open-source maintenance

The repository includes an [Apache-2.0 license](LICENSE). The maintainer is
[@nlmehmet](https://github.com/nlmehmet); the ROS package metadata uses the
public GitHub no-reply commit identity, not a support mailbox. Use the
[issue tracker](https://github.com/nlmehmet/ros2-robot-arm/issues) for contact.
See [third-party dependency and distribution notes](docs/third_party.md).
See [contribution guidelines](CONTRIBUTING.md), [security reporting](SECURITY.md)
and [development phases](docs/development_plan.md). The next practical priorities
are independent reproduction of the hardware-free workflow, COM3 reliability,
and a reviewed release with reproducible evidence. Report results and limitations
rather than assuming successful installation or adoption.

Help reproduce the project on a clean host in [issue #20](https://github.com/nlmehmet/ros2-robot-arm/issues/20), investigate COM3 in [issue #21](https://github.com/nlmehmet/ros2-robot-arm/issues/21), or follow [release preparation in issue #22](https://github.com/nlmehmet/ros2-robot-arm/issues/22).
