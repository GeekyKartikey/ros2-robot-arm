# Contributing to ROS 2 Robot Arm

Contributions that make the simulation easier to reproduce, understand, test and maintain are welcome. The project targets Ubuntu 22.04, ROS 2 Humble and Gazebo Fortress, including WSL2. No physical actuators are supported.

## Start here

1. Read the [project scope](PROJECT_SCOPE.md) and [engineering rules](AGENTS.md).
2. Reproduce the [hardware-free quickstart](docs/quickstart.md) or the relevant existing test before changing behavior.
3. Search [existing issues](https://github.com/nlmehmet/ros2-robot-arm/issues) and [pull requests](https://github.com/nlmehmet/ros2-robot-arm/pulls). For a new bug, provide a minimal reproducer; for a substantial change, discuss scope first.
4. Fork the repository, create a focused branch, and submit a pull request against main. Explain the motivation, changes, compatibility and validation evidence.

## Useful first contributions

- Reproduce the no-device setup on a clean Ubuntu 22.04 or WSL2 host; clarify any confusing prerequisites.
- Improve a tutorial or error message using actual command output.
- Add a regression for an observed simulation or synthetic serial failure.
- Investigate the documented COM3 interruption without weakening deadman, timeout or rearm behavior.

These are suggested contributions, not claims of existing external adoption or assigned work.

## Validation

From the checkout root:

```bash
python3 -m unittest discover -s tests -v
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install --event-handlers console_direct+
source install/setup.bash
colcon test --base-paths src --event-handlers console_direct+
colcon test-result --verbose
```

See [Ubuntu setup](docs/ubuntu_setup.md) for prerequisite installation. Run the tests relevant to your change. Report passed, failed, skipped and unavailable checks separately. Hosted CI does not replace physical-device validation. For docs-only changes, check commands, paths and links against the current implementation.

## Review expectations

- Preserve standard ROS interfaces, SI units, joint limits, watchdogs and explicit rearming.
- Keep hardware actuation outside the supported scope. Do not relax safety checks to make a test pass.
- Do not commit secrets, generated build outputs, proprietary material or private logs.
- Use small, reviewable patches and update affected documentation and tests.
- Disclose relevant limitations and whether tests were run locally or in CI.
- Respect the existing [Apache-2.0 license](LICENSE) and third-party notices; only submit material you have permission to contribute.

For ordinary maintenance questions, use the issue tracker or contact the repository maintainer [@nlmehmet](https://github.com/nlmehmet). For a potential security vulnerability, follow [SECURITY.md](SECURITY.md) instead of posting exploit details publicly.
