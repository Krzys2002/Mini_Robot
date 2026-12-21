# Live visual pose feedback

Issue #76 composes calibrated camera → metric observations → tracker → WorldModel
→ supervisory loop → RobotManager → selected transport for one selected robot.
`VisualControlPanel` presents the matched preview, target entry and status.
`LiveVisualController` maps selected pixels into the calibrated workspace and
owns target and control decisions.

## Operation and motion ownership

Select/connect the robot with the existing selector and start calibrated camera
tracking. Apply target X/Y in metres and heading in radians, then select **Start
visual control**. Each target field takes a number and shows its unit alongside
the field. The editor normalizes the number when you leave the field or apply
the target. A click on the matched calibrated preview sets metric X/Y and uses
the heading field. Targets must be finite and inside the active metric
workspace with a frame identity. The panel shows actual filtered pose, target,
position error, heading error, tracking state/age and operational state. Target
edits are disabled while running. Launch, target editing, fresh data, reconnect
and E-stop clear all require an explicit Start before motion can resume.

The command readout shows the latest control cycle's linear and angular output,
bounded velocity request, and velocity and Stop submission results.
Request numbers are desktop command
sequences. A submitted request still has unconfirmed delivery. Pause records a new cycle with the Stop result, so the velocity request ID from the previous cycle disappears.

Simulation enables live visual command submission by default. After physical
validation for a particular robot, launch a supervised BLE session with
`micro_robot_desktop --ble --ble-visual-control <robot-id>`. The opt-in lasts
for that process. Start requires the named robot and its advertised Robot Info
velocity limits in addition to the normal readiness checks. A plain `--ble`
launch disables visual motion. Manual BLE control retains its separate limits
and acceptance requirements.

Add `--ble-visual-linear-minimum` to enable a 0.06 m/s forward minimum in
point and path runs. Near a goal, short forward moves alternate with zero
velocity and a new camera observation. While following a curve, the policy
scales forward and turn requests together within the configured velocity caps.

Add `--ble-visual-angular-minimum` to enable a 2.5 rad/s minimum for coarse
in-place turns. Precise bearing and final-heading corrections can request
smaller turns and wait for a new pose captured while settling. At bench path
waypoints the robot instead keeps turning in place until its bearing is close
enough for the next forward move, then waits for a settled pose before moving
forward. Bench arrival
requires distinct observations after the settling interval. Precision moves
use a shorter command validity, limited to 70 ms at the usual 50 ms loop period.
The run export records the active minimums, the actuation lag (0 for path runs,
which do not use it), the policy requests and the bounded speeds submitted by the
control loop.

The angular minimum is the level that keeps a turn going. When a request does
not move the robot, the policy kicks it briefly above the request, up to the
angular cap, so the cap must exceed the robot's breakaway turn (robot 9 stalled
from rest at 2 rad/s). `visual_control.actuation_lag_s` sets the command-to-motion
lag the policy predicts over and waits past. Kicks, lag prediction and reverse
approach apply to point goals; path runs keep the earlier bench behaviour. The
[goal-point controller](goal-point-controller.md#bench-behaviour-on-the-robot)
describes this bench behaviour.

CLion's **Micro Robot Desktop (Robot 9 Bench)** run configuration uses both
minimums with the [bench settings](../../config/robot-9-visual-bench.ini). Enable
BLE in the Debug CMake profile with `-DMICRO_ROBOT_BUILD_BLE=ON`.

Start requires fresh accepted measurement provenance matching the authoritative
robot timestamp/frame and current source, plus normal ready session gates.
`ingestMetricBatch` returns only measurements actually Applied by RobotTracker;
the production `connectVisionTracking` bridge passes that immutable metadata to
visual control after ingestion. Rejected duplicate/future data cannot restore
cleared source provenance. Control uses filtered WorldModel poses, not raw
detector poses; original measurement timestamps are preserved.

DesktopController arbitrates normal motion. Visual Start cancels held manual
input. Manual input, Stop/clear, scanning, robot selection, disconnect, camera
replacement/stop, workspace activation/change and shutdown interrupt visual
control before proceeding. E-stop first latches every manager session and cancels
pending motion, then interrupts visual control so the run state is recorded as
E-stop. Manual drive actions are disabled while visual control owns commands;
Stop/E-stop remain in the always-visible robot panel.

Pause submits a Stop attempt, ends the current run and retains the target for
an explicit restart. Cancel clears the target and submits a Stop attempt if a
run is active. You can cancel a paused target. The always-visible robot panel
provides the global E-stop action.

Select **Undistorted preview** when compatible camera intrinsics are available.
Lens correction uses the original camera matrix and resolution, with a remap
reused across frames with the same lens geometry. Marker overlays
and the yellow **Target** marker follow the displayed image. The target marker
represents the applied goal and stays in position when zooming or switching
preview modes. The detector and tracker keep using their existing inputs.

The preview and click handling share the aspect-fit viewport and pixel-centre
convention. The workspace homography uses undistorted pixels. Raw image picks
are corrected first, and picks on the undistorted preview go directly to the
homography. Clicks in the letterbox margins and unmapped border are ignored. A click
requires a current preview with the active camera, resolution and calibration
revision, a matching WorldModel frame and a point-undistortion adapter. The
preview must meet the control freshness limit and be at least as recent as any
accepted measurement for the selected robot. Resizing preserves the metric target.
Identity ambiguity, robot fault/error and session loss also interrupt. A different
robot clears the old target/provenance; a different frame requires a new target.

## Metric path editing (#81)

The shared preview also supports a separate path-edit mode. In that mode, the
single preview click handler routes accepted clicks to waypoint editing, so a
waypoint cannot set a goal. Letterbox clicks are ignored. **Draw path** is enabled
only for a fresh preview matching the active camera, resolution, calibration
revision and workspace, with a registered selected robot and both image mapping
adapters installed. Each accepted click uses a calibrated preview within the configured observation age
and stores only a `WorldPoint2D` in metres in the Qt-free `MetricPath`
model. Points outside the calibrated travel bounds are rejected. Drag with the
left mouse button to sketch a continuous stroke. On release the editor smooths
the interior samples, keeps the endpoints and drops interior waypoints that are
less than 2 cm from the previous waypoint or the endpoint. Leaving the valid
preview or travel bounds ends the stroke at its last valid sample.

The preview and path tools stay on the right. Camera correction can make the displayed
frame older than the latest tracking sample. Path editing, obstacle clicks and target
overlay projection accept that frame while its age, camera identity and calibration
remain valid. Setting a point target from the image also requires a frame at least as
recent as the latest tracking sample. Marker overlay dropout can briefly hold a matched
image and overlay when a detected tag disappears, including an unassigned tag identified
by family and ID. This display grace period does not change tracking freshness.

When editing an existing path in the same scope, **Draw path** starts from a copy
of the finished path. **Undo waypoint** removes the last draft point. **Clear
path** clears the draft during editing or removes the finished path while idle.
**Finish path** captures the draft as the finished metric path, and **Cancel
drawing** discards only the draft, preserving the finished path. Robot selection,
camera source, resolution, workspace frame or calibration revision changes
discard both paths. The pixel overlay is recomputed after path edits, preview
mode changes or scope changes. It is hidden while preview metadata is invalid or stale.
It uses the inverse workspace homography and injected OpenCV lens-distortion
adapter. The drawing is kept for the current session.

### Follow a finished path

Select **Follow path** after finishing a drawing with at least two distinct
waypoints. Starting a saved path requires current motion readiness and matching path
scope. It can start while the preview is unavailable. The robot approaches the first
waypoint, then follows the path in
drawing order using camera-based pose feedback and pure pursuit. The panel
shows distance along the path and marks the current lookahead point in the
preview. The controller aims up to 6 cm ahead by default and shortens its lookahead on
short drawings. At the final waypoint it stops within the configured position
tolerance. The separate point-goal heading field applies to point control.

Path following preserves the ratio of forward and turn speed while moving.
With the forward bench minimum enabled, the first waypoint hands off to
pursuit within a capture radius bounded by 12 mm, a quarter of the lookahead,
and a quarter of the first segment. The configured and advertised velocity
caps and the usual tracking, session and Stop checks apply. **Pause** and **Cancel path** stop the active run and retain the drawing. Selecting **Follow path** again starts at the first waypoint. The
simulation and supervised BLE launch rules above apply to both modes.

The earlier `--ble-visual-linear-step` and `--ble-visual-angular-step` flags
are aliases. The desktop forward minimum is 0.06 m/s when enabled. The offline
tuner's reference configuration uses a 0.10 m/s minimum. A drawing at or below
position tolerance is rejected. Eight seconds without measurable path progress
ends the run with zero and Stop. Start again explicitly after resolving the stall.

The panel retains its original constructor and `presentPreview` entry point.
Automation can identify controls by `pathEditorBegin`, `pathEditorUndo`,
`pathEditorClear`, `pathEditorFinish`, `pathEditorCancel` and `followVisualPath`.

The core loop rechecks age/session/E-stop/fault/frame gates before calculation
and submission. Timer and measurement-driven polls share its phase/deadline.
Arrival submits zero then Stop and ends the run. Stale/lost/invalidated tracking
pauses command generation and attempts Stop; disconnect may make Stop unavailable.
Fresh data/reconnection never resumes motion without explicit Start. Submission
and software inhibition are not physical stopping evidence.

Controller or monotonic-clock faults remain latched across Start attempts. The
visual panel offers a separate acknowledgement action only after the manager
session, camera provenance, tracking age, target and workspace gates are valid;
acknowledgement returns the control state to Ready but does not start motion.
Manager safety faults and E-stop remain controlled by their existing manager
recovery path. When the selected robot changes, the old loop is stopped and
discarded so its paused/fault state cannot label the new robot.

## Tune the controller

Open **Controller tuning** in the visual control panel. Pause the run before
editing. Choose **Target** or **Path** to edit that mode independently. Use **Apply tuning** to set the values for the next explicit Start or
Follow path. The current drawing and target stay available. **Restore startup
values** restores startup values for the selected tab.

| Setting | Effect |
| --- | --- |
| Forward gain | Forward speed response to distance error |
| Bearing gain | Turn response to bearing error during point approaches and in-place path turns |
| Final heading gain | Turn response during final heading alignment for a point goal |
| Turn-in-place angle | Bearing error in degrees above which the robot rotates with zero forward speed |
| Distance tolerance | Arrival radius in millimetres. The panel accepts up to 100 mm (or the launch value if larger). Exit radius scales with the startup ratio, normally 2× tolerance. With bench compensation the default reverse-approach radius is twice that exit radius; an explicit reverse radius stays fixed. |
| Angle tolerance | Heading tolerance in degrees for final target alignment. Paths finish on position alone. |
| Path lookahead | Distance ahead on the sketch used to steer |
| Forward and turn speed caps | Additional visual-control limits bounded by the launch and advertised limits. Blank uses those limits. |
| Bench minimums | Available when enabled at launch. Enter zero to disable the selected minimum for the next run. |

Tuning is kept for the current desktop session. Run exports record the gains,
effective velocity caps, applicable bench minimums and effective path lookahead.

## Composition, settings and teardown

`main.cpp` constructs the [goal policy](goal-point-controller.md),
[scheduler](supervisory-control.md), accepted-measurement bridge and panel.
Simulation and supervised BLE visual runs use the same RobotManager path.
The post-ingestion
connection uses visual control as its QObject context, preventing late vision
shutdown callbacks from accessing a destroyed consumer.

`LiveVisualSettings::fromApplication` injects configured goal gains/tolerances,
manual v/omega limits and command validity, a period capped at 50 ms and the
tracking stale threshold as maximum age. The example config supplies bring-up
defaults and supports per-experiment tuning. These are software settings, not
measured actuator limits, physical accuracy or approved gains. Supply
commissioned settings before physical trials. The same manual velocity limits
are used by the controller and loop; the loop remains the final command bound.

Model, coordinator, manager and timer share the existing owner thread. Detection
stays on its bounded worker; policy callbacks are prompt/nonblocking. Shutdown
interrupts visual motion before stopping vision/camera and disconnecting. No new
pose authority or unbounded control/vision queue is added.

## Trace contract

Recorded control/Stop attempts produce compact JSON lines on module
`visual-control` through ControlTraceWriter. Its asynchronous handoff permits
at most 256 pending lines, each at most 8,192 bytes; overflow/oversize records
are dropped and counted. The shutdown log reports `dropped_records`. No sink/file
write runs in the control callback. The writer drains/joins after the GUI event
loop exits, before Logger destruction. Other existing log calls remain synchronous;
this is not a global logging redesign or real-time latency guarantee.

Fields include robot/source/frame identity, original `camera_time_ns`, accepted
`frame_sequence`, scheduled/control/submission timestamps, lateness, skipped
period count, cycle-captured operational state/frame, filtered and raw poses,
measurement quality/confidence, domain command/Stop sequence, result/submission
status, command type, v/omega and available error terms. Optional/unavailable fields are null. Integer timestamps
and IDs are decimal strings, avoiding JSON floating-point precision loss. Times
use this process's steady-clock epoch, not a remote clock. The timestamp-source
field explicitly marks exposure time unverified: Frame.capturedAt does not prove
sensor exposure time or known upstream buffering.

ControlLoop's optional prompt/nonthrowing sequence supplier adds correlation IDs
to RobotCommand metadata and cycle records; prior callers retain unassigned
metadata. Live control allocates IDs across runs. These are not BLE wire sequence
or execution acknowledgements. With `logging.level=debug`, existing BLE tx/result
logs map domain IDs to adapter token/wire sequence and robot result. The application
trace's `wire_sequence` remains null because allocation belongs to the adapter.
Keep submission, ATT completion, robot acceptance and physical stopping distinct.

## Per-run experiment export

Each explicit Start creates a JSON Lines run in the per-user application data
directory under `control-runs` unless `logging.control_run_directory` overrides
it. The status panel displays the path after the writer opens the file and shows
worker-side export failure instead of an unusable path. The file
contains run_start metadata (target and effective gains/limits), one sample per
recorded cycle/Stop attempt (immutable measured/target pose, errors, age,
timestamps, state and command outcomes), and a run_end completeness summary.
The versioned [control experiment export format](control-experiment-export.md)
defines fields, units, time bases and drop/error semantics.

Run files share ControlTraceWriter's bounded asynchronous handoff. Sample
pressure is counted and reported in run_end; two queue slots are reserved for
run delimiters. File I/O errors are logged and shown in the panel. The footer
reason differentiates arrival, operator stop, manual takeover, connection loss,
camera/workspace changes, E-stop, safety/controller faults and other endings.
queue_complete reflects queue
pressure only, so verify the export's start/end records and flag before analysis.
The app log's per-cycle traces remain available when no dedicated run export can
be opened. This is software telemetry, not physical motion or stopping evidence.

## Physical acceptance and approved stack

Existing benchmark [#80](https://github.com/Krzys2002/Mini_Robot/issues/80) owns
physical #76 approach and tracking/communication-loss checks, with dedicated
setup/evidence/test/acceptance lists added there. All are **NOT RUN**. #167
actuator calibration remains a hardware gate; #154/#166/#228 safety prerequisites
remain in force. Physical metric/age evidence remains #224/#226/#236. Do not arm
a physical run until its commissioning prerequisites and supervised envelope
are verified; software/fake-radio results do not establish physical readiness.

The maintainer approved stacking on #75 PR #292 at
`5f2f5fa10212a0c68187a3072ec8eb68e2a5c003`, including #74 PR #291 at
`c86ddbdac58b6821ad699ff5396f8c2da765156b`. Both were open/non-draft with no
reviews/check rollup when inspected. Initial child base:
`feat/75-goal-point-controller`; merge order #291 → #292 → this child. After
parent merges, verify actual code and review child bases/diffs; squash merges
may require child-only replay. Retarget/history changes require approval.
