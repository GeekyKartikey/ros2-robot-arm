# Project scope

The demonstration targets ROS 2 Humble and Gazebo Fortress on Ubuntu 22.04 in
Windows WSL2. It uses a six-joint illustrative URDF/Xacro, a physical
STM32F103C8T6 USB joystick, and an offline Windows COM to WSL relay.
The simulator never actuates physical motors.

| Required behavior | Implementation |
| --- | --- |
| Independent and simultaneous X/Y | Three paired modes covering six joints; base and shoulder are the default |
| Operator access | Terminal 1–3, native Qt F6–F8 in the focused RViz2 window for the three-terminal session, and three existing desktop shortcuts |
| Display | Headless Fortress by default, optional native Fortress viewer, RViz2 Move Camera and Orbit with a 15 FPS target |
| Safety | Deadman, neutral release, deliberate press, input watchdog, guarded trajectories, and explicit rearm |
| Availability | Offline after installation; Windows-only input support remains separate from native Linux TTY and PTY tests |

Both input paths use the same local ROS mode-selection service. Windows interop
handles desktop startup and the COM3 relay. Mode selection in RViz2 uses Qt.
The optional panel remains opt-in. Use the [operator guide](docs/joystick_operator_tr.md)
and [engineering audit](docs/engineering_audit.md) for evidence and remaining
acceptance gates. Physical actuation, custom hardware interfaces and deployment services remain outside this release.

The [simulation workcell](docs/workcell.md) adds a full-mass arm profile, two
prismatic fingers, a free payload, collision-checked inverse kinematics,
Cartesian targets and automated pick and place. Its acceptance test requires
a detected bench collision, verified lift and transfer, an in-tolerance final
part position and clean shutdown. The reference panel and its build files
ship with the repository. Its release test checks peak and settled motion.

Read-only analysis of saved simulated joint feedback is supported as an offline learning and reproducibility tool. It does not alter commands, runtime interfaces, firmware or physical actuation scope.
