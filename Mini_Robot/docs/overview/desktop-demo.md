# Desktop demo and application lifecycle

Source: [main.cpp](../../src/app/main.cpp),
[DesktopController.hpp](../../src/app/DesktopController.hpp),
[DesktopController.cpp](../../src/app/DesktopController.cpp),
[CameraSelectionController.cpp](../../src/app/CameraSelectionController.cpp),
[MainWindow.hpp](../../src/ui/MainWindow.hpp), and
[MainWindow.cpp](../../src/ui/MainWindow.cpp).

Build and launch using the [development guide](../development/build.md).
The [live visual-control guide](live-visual-control.md) describes robot/target
selection, explicit Start/Stop, metric gates and physical acceptance ownership.
The current application demonstrates the implemented M1 foundation. It requires no camera,
Bluetooth adapter, calibration, ESP32, or configuration file. An optional
[configuration file](configuration.md) selects the robot ID, simulation timing,
and logging options.

The optional [BLE connection mode](ble-connection.md) uses `--ble` in a build
configured with `MICRO_ROBOT_BUILD_BLE=ON`. Connect/disconnect use the same
controller and buttons; setup phases are logged. This mode does not supply
simulated telemetry; validated real battery/velocity telemetry
reaches the controller through the [BLE message adapter](ble-messages.md).
Manual and visual commands share RobotManager; default simulation does not
establish physical safety acceptance.

## Camera selection

The Camera selection panel lists every discovered device in a drop-down. Its
initial “Looking for cameras…” placeholder is replaced by an asynchronous
snapshot; zero devices show “No cameras available”. Device changes refresh the
full list. Devices without a usable ID are listed but disabled. Choosing a device
makes it the active physical camera source. [Streaming](camera-streaming.md)
describes permissions, worker ownership, request guards, and manual checks. See
[camera selection](camera-selection.md) and [camera discovery](camera-discovery.md)
for identifiers, replacement rules, logging, and manual checks.

## Using the window

1. Startup shows Ready, no camera selected (camera buttons disabled), a
   disconnected robot, and registered Robot 1 with an unknown pose.
2. Select a camera. The Active camera source panel names it and shows Stopped.
3. Start camera enables the source. The display shows frame sequence,
   actual capture dimensions, and elapsed capture time. Select **Vision diagnostics** to see the right-hand [matched-frame detector preview](../vision/debug-overlay.md).
4. Stop camera disables frame production. The last frame description remains.
   Selecting another camera stops a running source first; the new one starts
   stopped. Removing the selected device clears the selection.
5. In the bottom bar, select the simulated robot and press **Connect**. Hover over the connection status to see its 3.7 V telemetry.
   A robot pose remains unknown until a calibrated marker measurement is available.
6. Disconnect robot ends telemetry; the last stored pose remains visible. A real
   pending connection can be cancelled through the same disconnect button.
7. The **Obstacles — world frame** panel edits static obstacles in world
   metres once a calibrated workspace frame is active: pick **Rectangle** (two
   opposite corners) or **Polygon** (vertices, then **Finish polygon**) and click
   in the top-down view or, with the tool active, on the calibrated preview.
   **Select**, **Redraw selected** and **Delete selected** edit existing
   obstacles; **Save map**/**Load map** are explicit. **Tool off** returns
   preview clicks to targets and paths. **Grid 5 mm**/**Grid 10 mm** tints
   the cells the draft occupies in the top-down view, by provenance (debug only).
   See [operator editing](world-model.md#operator-editing) and the
   [occupancy grid](world-model.md#occupancy-grid). Every applied edit or frame
   change also queues a [planning map](clearance.md#planning-map-publication)
   rebuild on its own worker. **Planning map** draws the published map's
   blocked cells (red) and the cells inflated for the robot footprint (blue),
   with its status under the panel; nothing plans from it yet.
   The **Obstacle detection** panel (off by default) runs
   [camera obstacle detection](obstacle-detection.md) after **Capture empty
   table** and shows its background, coverage and cell evidence; its results do
   not reach the world model or the planning maps yet (#95).
8. Closing the last window requests backend shutdown and keeps the event loop
   running until camera stop and simulated transport disconnect complete, then
   stops the timer and destroys objects in dependency-safe order.

Startup, shutdown, controller state changes, and errors are written to stderr
and to a per-user log file whose path is printed at startup; see
[Application logging](logging.md).

`--exit-after-startup` closes the window as soon as the event loop runs, so the
application takes the same shutdown path as step 8 and then exits. It is meant
for automated startup checks; the `DesktopStartup.StartsAndShutsDownCleanly`
[regression test](../development/testing.md#regression-suite) runs it offscreen
with a private `--config` file.

The simulation timer advances the simulated transport independently of camera start/stop.
Calibrated marker observations feed the [tracker](robot-tracking.md); connecting a
simulated robot does not fabricate a pose.

## Ownership and threading

The composition root chooses the concrete camera factory, transport, and
discovery backends and owns the model. CameraSelectionController presents
inventory snapshots through its injected discovery interface, creates sources
through the injected factory, and detaches on destruction. DesktopController owns
the active camera source; the factory and other references outlive it. Its
destructor detaches the shared event sink from both weak backend subscriptions. MainWindow emits requests and displays
controller signals. Widgets use Qt parent ownership and receiver-context
connections. Public interface calls and callbacks are serialized on the GUI thread;
native camera work and pixel conversion run on a dedicated worker.

`initialize(now)` is idempotent, records startup time, registers the configured
robot ID, and publishes initial state. It cannot restart a shutdown controller.
Camera and connection slots act only after initialization and before shutdown;
camera slots also need an active source. `setCameraSource(source)` replaces the
active source as described in [camera selection](camera-selection.md).
`applyPose(id, pose, at)` delegates to WorldModel and publishes only accepted
updates; it does not infer tracking or check connection safety. `shutdown()` is
idempotent, discards a pending camera replacement, requests camera stop and robot
disconnect, and marks the application as shutting down. It does not itself advance simulation or wait for completion.

`receiveFrame` ignores a null pointer and formats metadata; valid-frame delivery
is the backend contract. Connection/telemetry events for other robot IDs are
ignored. Active flags include pending states, allowing cancellation. Errors are
shown as status-bar messages and logged at Error level through the controller's
injected `LogChannel`; these are operational logs, not structured experiment data.

[UI tests](../../tests/ui/MainWindowTest.cpp) inject fake and manual backends to
verify startup, buttons, pending transitions, terminal camera recovery, telemetry,
pose presentation, shutdown, and subscription teardown with an offscreen
QApplication, plus active-source replacement. [Selection tests](../../tests/ui/CameraSelectionControllerTest.cpp)
also verify device listing, selection, removal, and subscription lifetime with
injected manual discovery and factory backends. [GUI compatibility tests](../development/gui-compatibility.md)
cover resizing, mouse and keyboard input, Tab order, and display scaling, also on the
Linux Wayland and X11 platform plugins. Physical preview, USB visibility/hotplug,
physical input through the compositor, small screens, control safety, and
standalone packaging remain unverified features.

## AprilTag observations

The composition also connects camera input/frame events to the independent
[vision worker](../vision/apriltag-detection.md). The main window displays the
last processed frame's tag count and detector milliseconds. The **Vision diagnostics** workspace
also shows boundaries, IDs, front arrows and diagnostic timing/quality on its
matching raw image. Metric observations from `VisionController` feed the tracker and WorldModel;
they do not issue robot commands. Shutdown drains this worker along
with the calibration worker before application exit. Printed-tag live/recorded
acceptance remains unverified.

## Robot session service

The composition root now owns one [RobotManager](robot-manager.md), injecting the
selected simulation/BLE transport, WorldModel and logging channel. DesktopController
receives that service for connect/disconnect and selected-robot events. Its shutdown
request cancels every managed connection; a non-selected robot's terminal event also
participates in draining the application. Camera ownership remains unchanged. Communication telemetry never becomes a camera pose.
