# v1.0.0 university demonstration

Prepared release notes for a proposed **source-only** GitHub demonstration release. No tag, release, firmware binary distribution or ROS build-farm release is claimed by this document.

## Highlights

- Six-joint ROS 2 Humble and Gazebo Fortress simulation for Ubuntu 22.04 on
  Windows WSL2. The STM32F103C8T6 joystick controls the simulated arm through
  the local Windows COM3 relay. Physical actuation remains outside scope.
- Three joint pairs with independent and simultaneous X/Y input. Select a
  pair with **1–3** in the operator terminal or native **F6–F8** in the
  focused RViz2 window. Both paths use the same ROS mode service. The
  Windows global hotkey helper was removed.
- Three desktop shortcuts for fixed-pair operation, the selectable
  three-terminal session, and the WSL source directory. RViz2 retains its
  Orbit view, Move Camera tool and 15 FPS target. The installed workspace
  runs locally offline.
- Centered deadman release and fresh press, the input watchdog, trajectory
  limits and explicit rearm stay in force after a COM3 interruption.

## Verification

- The native RViz2 implementation accepted 14 physical F6/F7/F8 presses
  across three starts of the same launcher, including focus changes.
  Operator snapshots captured 13 resulting modes. One intermediate change
  occurred between samples. The operator subsequently confirmed the
  shortcuts during actual use.
- A held deadman blocked movement across native mode selection. After
  release and a fresh centered press, physical joystick input moved
  simulated J5 +22.79°.
- Physical joystick acceptance covered all six joints and independent and
  diagonal base/shoulder input. The synthetic PTY regression provides the
  separate all-joint bidirectional tests. A supervised COM3 session ran
  621.4 seconds without a logged interruption.

## Open-source onboarding

The [hardware-free quickstart](quickstart.md) enables learning without a physical robot or STM32. Contributions and security reports have documented paths. Maintainer identity and repository URLs are present in ROS package metadata. The public no-reply email is a GitHub commit identity, not a monitored contact address. Use the issue tracker.

## Before publication

- Confirm GitHub Actions on the exact release commit: [Actions](https://github.com/nlmehmet/ros2-robot-arm/actions). Record actual outcomes and any failures or skips.
- Existing measured telemetry and RViz screenshots are available in the [demo evidence guide](simulation_demo.md). Record the full presentation separately; intermittent COM3 faults remain documented. Use explicit rearm after recovery.
- Review [third-party distribution notes](third_party.md) and rights for source and media. Exclude compiled firmware, linked dependency binaries and generated artifacts from the release. The USB development identifier is not suitable for distribution.
- Once the gates are satisfied, create the v1.0.0 tag and source-only GitHub release. Package versions remain development versions; this is a repository demonstration milestone rather than a ROS package registry release.
- Track open work in [issue #22](https://github.com/nlmehmet/ros2-robot-arm/issues/22).

Independent adoption is not yet established. Invite reproducibility reports via [issue #20](https://github.com/nlmehmet/ros2-robot-arm/issues/20). No physical actuation is supported.
