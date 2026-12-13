# Security and safe operation

## Scope

The project is a ROS 2 Humble / Gazebo Fortress educational simulation with optional STM32 joystick input. It does not drive physical motors. The illustrative model and simulated trajectory limits are not certified safety controls.

The main branch is the development target. There is no published supported-release or security-response schedule asserted by this policy.

## Reporting a vulnerability

Prefer GitHub's [private vulnerability reporting page](https://github.com/nlmehmet/ros2-robot-arm/security/advisories/new) if private reporting is enabled. If that option is unavailable, open an issue requesting a private contact channel from [@nlmehmet](https://github.com/nlmehmet); do not include exploit details, credentials, or sensitive logs in that public request.

In a private report, include the affected commit, platform, prerequisites, minimal safe reproduction, impact and potential mitigation. Use only your own local simulation or an authorized test environment. Avoid exposing a ROS graph to untrusted networks or testing against other people's devices. Do not post sensitive details before coordinating disclosure.

Ordinary reproducible bugs without security-sensitive details can be reported in the [issue tracker](https://github.com/nlmehmet/ros2-robot-arm/issues).

## Operational boundaries

- Use the local-only discovery settings provided by the operator tools.
- Preserve explicit deadman release and rearm, watchdogs, controller bounds and fault handling.
- Never bypass apt signatures or TLS verification.
- Do not connect the simulation command path to real actuators or treat it as hardware-qualified.
- See [known limitations and engineering evidence](docs/engineering_audit.md).
