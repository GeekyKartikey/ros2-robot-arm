# Third-party dependencies and distribution notes

This repository's root LICENSE and ROS package manifests identify Apache-2.0. External packages retain their own licenses. The list below identifies major dependencies from the current build documentation; it is not an exhaustive license audit or an assertion of ownership of every source or media file.

| Dependency | Use | Source / license information |
| --- | --- | --- |
| ROS 2 Humble and ament/colcon ecosystem | Workspace and ROS runtime | [ROS 2](https://docs.ros.org/en/humble/), individual package metadata |
| Gazebo Fortress and ros_gz | Simulation and bridge | [Gazebo Sim](https://github.com/gazebosim/gz-sim), [ros_gz](https://github.com/gazebosim/ros_gz) |
| ros2_control and controllers | Standard controller integration | [ros2_control](https://github.com/ros-controls/ros2_control), [ros2_controllers](https://github.com/ros-controls/ros2_controllers) |
| RViz2 and Qt | Visualization and native mode shortcuts | [RViz](https://github.com/ros2/rviz), [Qt licensing](https://www.qt.io/licensing/) |
| libopencm3 | Linked into the optional STM32 firmware | [Pinned source revision](https://github.com/libopencm3/libopencm3/tree/a3977e14519e4cff8d1feb96445655465797908b); see [firmware guide](stm32_joystick_firmware.md) for LGPL distribution requirements |

The [firmware Makefile](../firmware/stm32_joystick/Makefile) pins libopencm3; the dependency is built outside tracked source. The current USB identifier 1209:0001 is a development identifier. Do not publish prebuilt firmware ELF/HEX/BIN, linked dependency archives or firmware bundles until applicable license notices, source/relinking obligations and assigned USB VID/PID have been reviewed.

A proposed source-only GitHub release should contain the repository's tagged source archives, existing license and accurate release notes, not additional binary artifacts. The maintainer must still review rights for all included source and media, preserve any required attribution, and record the decision before tagging. CI firmware compilation does not establish redistribution rights.

For attribution corrections or licensing questions, contact the maintainer through [GitHub issues](https://github.com/nlmehmet/ros2-robot-arm/issues). For a security-sensitive issue follow [SECURITY.md](../SECURITY.md).
