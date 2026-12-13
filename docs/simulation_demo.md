# Simulation telemetry demonstration

The existing virtual STM32 joystick integration test drives the real Gazebo Fortress simulation via the ROS serial bridge, guarded controller and simulated joint feedback. The optional `ROBOT_ARM_CAPTURE_TRACE=1` mode records a bounded series of timestamped joint state values, sampled from actual `/joint_states` data. The full CI suite also checks unique ROS graph nodes, publisher routing and advancing simulation time.

The test writes a compact `DEMO_TRACE_JSON` record only after the simulation regression has passed its motion, timeout and reconnect assertions. Trace samples are in seconds and radians; no artificial interpolation or physical hardware claims are made. The record can be used for a telemetry-based animated visualization. A telemetry animation is not a Gazebo GUI recording or RViz screenshot.

The existing controller and firmware code are unchanged. The new graph regression and trace capture require their own CI pass before integration.

## Existing public evidence

![Animation from measured simulated joint feedback](media/stm32-joint-feedback.gif)

- [Measured telemetry data](media/stm32-joint-feedback.json) and [source integration run](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46489065781): virtual STM32 serial input; simulated motion only.
- [Tracking evidence](media/simulation-tracking-evidence.svg) and [source ROS integration run](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46478676562).
- [Hosted static RViz rendering](media/rviz-reference.png) and [source visualization run](https://github.com/nlmehmet/ros2-robot-arm/actions/runs/46492980382).
- [Local WSL2 RViz screenshot](media/rviz-wsl2-operator.png) and [engineering audit](engineering_audit.md): separate local physical joystick input evidence, not a continuous recording.

## Record a real demonstration

A full recording remains open in [issue #22](https://github.com/nlmehmet/ros2-robot-arm/issues/22). Record on the actual Ubuntu/WSL2 host using a local screen recorder. Show the checkout commit, successful startup, six-joint feedback, and shutdown. If a physical joystick is available, show the three mode selections, centered release/press and a safe rearm sequence with simulation only. Otherwise show the hardware-free trajectory exercise from the [quickstart](quickstart.md), and label it accordingly. Remove personal information from the recording before publication. Do not combine synthetic telemetry with live video in a way that implies physical validation.

For quantitative inspection without ROS, see the [offline joint telemetry analyzer](telemetry_analysis.md).
