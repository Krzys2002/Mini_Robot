# Project overview

- [Current capability and integration limits](capabilities.md): implemented components, remaining workflow and evidence owners.

- [Architecture](architecture.md): application modules, interfaces, ownership,
  domain units, threading boundaries, and current capability mapped to M1–M8.
- [Source map](source-map.md): every implemented source file and its CMake target.
- [Platform boundaries](platform-boundaries.md): OS-dependency audit, layer rules,
  device-discovery pattern, backend replacement, and enforcement checks.
- [Camera discovery](camera-discovery.md): system inventory, opaque IDs, refresh, and verification limits.
- [Calibration capture](calibration-capture.md): chessboard target, quality gates, worker wizard and observation review.
- [Intrinsic calibration](intrinsic-calibration.md): camera model, solver, validation and reprojection quality.
- [Camera streaming](camera-streaming.md): native start/stop, failure reporting, and worker lifecycle.
- [Camera backends](camera-backends.md): Linux V4L2/OpenCV and macOS Qt backends, capture resolution, and failure handling.
- [Camera selection](camera-selection.md): selectable devices, source factory, and active-source replacement.
- [Camera source contract](camera-source.md): lifecycle, frames, and subscriptions.
- [Recorded-video replay](recorded-video.md): local files, virtual timing, EOF, and fixtures.
- [AprilTag selection](../vision/apriltag-selection.md): marker size, identity mapping, camera constraints, and printable sheets.
- [Transport contract](transport.md): commands, telemetry, and async ownership.
- [Vision module](modules/vision.md): observation pipeline and matched-frame debug presentation.
- [Localization timing](localization-timing.md): receipt/exposure semantics, immutable pose provenance, bounded latency/cadence reports and quality gates.
- [AprilTag frame detection](../vision/apriltag-detection.md): pixel observations, bounded worker, processing time and replay.
- [BLE connection lifecycle](ble-connection.md): opt-in Qt Central, discovery, GATT readiness, cancellation and hardware acceptance.
- [BLE messages](ble-messages.md): bounded command writes, telemetry validation, sequences, diagnostics and adapter E-stop.
- [Communication module](modules/communication.md): RobotManager sessions and backend isolation.
- [Manual robot control](manual-robot-control.md): discovery/selection, connection, bounded hold-to-drive, Stop/E-stop, validation and physical limits.
- [Robot communication](robot-communication.md): platform-neutral robot discovery,
  Qt Bluetooth review for Linux/macOS, control isolation, and mock transport tests.
- [Workspace distance](workspace-distance.md): two endpoints in frozen camera/world views, selection bounds and conditional distance intervals.
- [Workspace diagnostics](workspace-diagnostics.md): directional px/cm, independent survey error maps, bounded exports and conditional prediction contract.
- [Workspace chessboard acquisition](workspace-chessboard.md): flat-board anchors/orientation, repeated placements, 1,525-location coverage, capacity and v3 provenance.

- [Side-mounted tabletop audit](oblique-tabletop.md): known oblique geometry, fit coverage, recovery advice and plane/parallax limits.
- [Tabletop homography](tabletop-homography.md): paired undistorted image/world points, residuals, workspace profile save/load and commissioning.
- [CodeCell C6 production runtime](firmware-runtime.md): boundaries, single safety/actuator
  authority, start-up failures, scheduling model and the production image policy (#158).
- [CodeCell C6 identity provisioning](firmware-provisioning.md): persistent RobotId,
  validated configuration record, atomic storage and rollback, USB maintenance path
  and the RobotId/AprilTag association (#159).
- [CodeCell C6 v1 codec and command validation](firmware-protocol.md): decoding of
  untrusted command frames, robot frame and Robot Info encoding, validation order,
  sequence rules, the E-stop characteristic and the shared byte vectors (#161).
- [CodeCell C6 bounded drive](firmware-drive.md): actuator contract from body velocity
  to PWM duty, saturation, rate/reversal limits, the output bound, the stop ramp versus
  immediate disable, and the DRV8837 board facts (#160).
- [CodeCell C6 safety: watchdog, E-stop, faults and recovery](firmware-safety.md): the
  robot-local invariant, session readiness, the command watchdog and its bounds, the
  E-stop latch, fault power-down, the supervisor task watchdog and reset/brownout
  behaviour (#162).
- [CodeCell C6 BLE peripheral and session lifecycle](firmware-ble.md): the v1 GATT server,
  advertising, one central per robot, CCCD readiness, the E-stop path, one CommandResult
  per frame and the overload policy, link-parameter hints and their reports (#163).
- [CodeCell C6 telemetry and local diagnostics](firmware-telemetry.md): v1 Telemetry fields,
  units and availability, the schedule and congestion policy, the battery policy, and the
  bounded serial diagnostics with task jitter, stack and heap (#164).
- [CodeCell C6 hardware profile and limits (#154)](../testing/codecell-c6-hardware-154.md):
  verified board/motor facts, unresolved safety blockers, and the bench envelope
  used before powered motion acceptance.
- [Differential-drive model](differential-drive.md): SI equations, wheel targets, signs, and bounds.
- [Supervisory control service](supervisory-control.md): replaceable policy, timed cycles, safety gates and opt-in Qt scheduler.
- [Goal-point controller](goal-point-controller.md): bounded forward-only point/pose feedback, deterministic arrival and simulated convergence.
- [Live visual control](live-visual-control.md): metric feedback, selected robot/target, motion arbitration, per-run JSONL exports and physical acceptance ownership.
- [Clearance and collision queries](clearance.md): robot footprint, conservative clearance field, inflated grid, the shared collision checker and planning-map publication (#91).
- [Camera obstacle detection](obstacle-detection.md): controlled-arena assumptions, empty-table background difference, pixel-to-cell evidence, the detection worker and derived world contours (#94), the exact temporal obstacle filter (#95 95a), and matched-frame robot masks with uncertainty-aware keep-outs (#320).
- [World module](modules/world.md): robot registry, tabletop frame, metric bounds and workspace-calibration model.
- [WorldModel behavior](world-model.md): registration, poses and snapshots.
- [Robot tracking](robot-tracking.md): measurement age, loss and reappearance.
- [Simulation](simulation.md): virtual time and deterministic fake behavior.
- [Desktop demo](desktop-demo.md): controls, composition, and shutdown.
- [Logging](logging.md): logger/channel API, record format, sinks, and log file location.
- [Configuration](configuration.md): settings file format, location, defaults, and diagnostics.
- [Milestone roadmap](../planning/MILESTONES.md): planned capability progression.
- [Build and test guide](../development/testing.md): command-line verification.

Implementation constraints and platform policy are defined in
[AGENTS.md](../../AGENTS.md).

- [Elevated parallel tags and measured axle/body geometry](elevated-localization.md): v4 survey/extrinsics/mount workflow, migration and physical limits (#270).

- [Surveyed reference acquisition and placement monitoring](reference-markers.md): separate roles, heights, v5 evidence, drift/expiry policy and explicit recovery (#271).
- [Control experiment JSON Lines export](control-experiment-export.md)
