# Changelog

All notable changes to this project are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project uses
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.1.1] - 2026-12-24

### Security
- Remove the Pillow dependency (GHSA-rr9w-vmjp-9cg9, no patched version at release time) by
  using Skia for the text overlay and PNG encoding, and imageio-ffmpeg directly for video.

### Changed
- Keep the render command, output locations, RGB stills and H.264 video format unchanged;
  use the platform font for text (Arial/Helvetica preferred on macOS).
- Add synthetic regression tests for RGB/PNG, overlay text and the video writer interface.
- No changes to the simulation model or cell controller.

## [0.1.0] - 2026-11-25

First tagged release. A MuJoCo physics simulation of a ceiling-mounted 2-axis parallel robot
(modelled on the Autonox DuoPod RVS2-1000-3kg) moving 3 kg cartons from an infeed conveyor to the
conveyor beside it: closed-chain kinematics, 1 kHz servo control with feed-forward torque, a vacuum
gripper, sensor-driven cell control, and a pytest suite of physics checks.

### Added
- CI runs the physics tests from `uv.lock` on every push and pull request, and checks that the
  collision test fails when the escapement interlock is removed (`--perturb`).
- CI, CodeQL, OpenSSF Scorecard and a tag-triggered release workflow with build provenance and
  a CycloneDX SBOM; Dependabot for actions and uv.
- `SECURITY.md`, `CONTRIBUTING.md` and this changelog.

[Unreleased]: https://github.com/sergiudanstan/duopod-cell-mujoco/compare/v0.1.1...HEAD
[0.1.1]: https://github.com/sergiudanstan/duopod-cell-mujoco/compare/v0.1.0...v0.1.1
[0.1.0]: https://github.com/sergiudanstan/duopod-cell-mujoco/releases/tag/v0.1.0
