# Changelog

## Unreleased · proposed v1.0.0 university demonstration

- Added a dependency-free, read-only joint telemetry analyzer, documented input schema and offline regression tests.

- Added hardware-free onboarding, contribution and security policies, and issue/PR templates.
- Added verified public GitHub maintainer identity and repository links to ROS package metadata. The no-reply address is not a support mailbox.
- Documented the distinction between measured telemetry animation, RViz screenshots and a pending live recording. Added source-only release and third-party dependency notes.

- Stabilized the local Windows COM3 to WSL operator workflow with bounded
  retries, fault diagnostics and explicit rearming.
- Added three terminal views and safe selection of three joint pairs. Mode 1
  defaults to independent and simultaneous base and shoulder control.
- Replaced the Windows global hotkey helper with native RViz2 Qt shortcuts.
  F6–F8 select the three joint pairs from the focused RViz2 window through
  the same ROS mode service as terminal 1–3. Physical input was verified
  across three starts and focus changes.
- Made the existing project-folder shortcut reproducible and saved the
  RViz2 Move Camera tool and Orbit view at a 15 FPS target.
- Documented real joystick and synthetic PTY evidence separately. Long-term
  COM3 stability, the full presentation recording and release review remain
  open. No firmware image or release has been published.

See the [prepared v1.0.0 release notes](docs/release_v1.0.0_draft.md).
