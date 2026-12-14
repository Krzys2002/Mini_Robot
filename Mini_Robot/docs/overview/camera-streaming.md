# Camera streaming

Issue #31 implements physical camera start/stop through
[QtCameraSource](../../src/camera/QtCameraSource.hpp) and the existing
[ICameraSource](camera-source.md) / [factory](camera-selection.md) boundaries.
The desktop composition uses `QtCameraSourceFactory` on macOS and Windows, and the
OpenCV V4L2 adapter on Linux ([camera backends](camera-backends.md), #128); deterministic fake and
recorded-video sources remain available to tests and alternate compositions.
Both live factories apply the configured
[capture resolution](camera-backends.md#capture-resolution).

## Operator behavior

Select a discovered camera, then press **Start camera**. The state label changes
through Starting to Streaming, and frame metadata shows the sequence, actual
capture dimensions, and local elapsed capture time. Pixels are not yet displayed
as a video preview. Selection alone never opens a camera.

**Stop camera** cancels a pending start or stops a running stream. The label shows
Stopping until completion, then Stopped. Frame metadata is cleared when stopping.
The window respects the layout minimum size as selection details wrap, and
stream buttons retain at least their native style’s preferred height.
Start is disabled while starting, streaming, stopping, replacing a source, or
shutting down. Stop is enabled during startup and streaming; both buttons are
disabled while stopping. Repeated requests are guarded in `DesktopController`,
including requests issued directly through its slots before backend state events.

Supported cameras offer **Manual exposure (15.6 ms)** while streaming. Select it
to use a fixed shutter, and clear it to restore automatic exposure without
stopping the stream. Stopping, changing cameras, or closing the app also restores
automatic exposure when the app enabled manual exposure. The status bar reports
an error if the camera settings cannot be written or confirmed.

On Linux, this option uses the V4L2 capture node when the driver supports an
exact 15.6 ms shutter and an automatic exposure mode. It restores the camera's
original automatic mode when available. On macOS, the option requires libusb
and a supported `32e4:9422` USB camera. Connect a single unit of this model so
the macOS adapter can identify it.

A failure reports a persistent status-bar message and an Error record through
the controller's application log channel, then a quiescent Fault state permits
retry. Start/stop requests and state changes are logged with the source name in
request records. Issue #46 adds recoverable device loss and stream failure; see below.

On Qt 6.5 or later, camera authorization is checked/requested asynchronously on
the owner thread before capture starts. Permission denial explains that camera
access must be enabled in system settings. On older Qt versions, backend errors
provide diagnostics. macOS bundles include `NSCameraUsageDescription`. The desktop target uses
`qt_add_executable()` so Qt finalization imports the native permission plugin
selected by that plist key. Plain CMake `add_executable()` skips this step even
when the usage description is present. Missing
devices fail without prompting for permission.

## Native adapter and lifecycle

Native QCamera, QMediaCaptureSession, and QVideoSink objects are created, operated,
and released on a dedicated Qt worker thread. Creation of the source starts only
the idle worker. Capture starts after an explicit request. Frame conversion to
owned packed RGBA storage also runs on that worker, outside the GUI thread.
Both native-frame input and converted-frame delivery retain one latest frame;
slow consumers drop old frames rather than queue every image.

Events are marshalled back to the creating thread. State queries already reflect
each event, subscriptions are weak, and callbacks may request stop without nested
dispatch. Request generations suppress results from cancelled operations. Sequence
numbers increase across restarts. Timestamps use the local monotonic clock at
native-frame receipt; they are receipt-time estimates, not sensor exposure times.
A new start reconstructs the native session, including after a failure.

Stop/failure releases native resources before delivering a quiescent state. Owners
await that state before destruction or replacement. A cancelled pending start
acknowledges quiescence even if the source was still Stopped (or a terminal state);
fake and replay sources follow the same rule. The desktop keeps its event loop and
simulation timer running after the last window closes until camera stop and robot
disconnection complete, then quits. Source destruction joins the idle worker and
cancels context-bound queued events.

## Verification

[Native adapter tests](../../tests/ui/QtCameraSourceTest.cpp) cover stopped factory
creation, malformed IDs, absent-device asynchronous failure and retry, repeated
pending-start cancellation, callback thread/state guarantees, and cancellation
from a callback. They require no camera and never request capture permission. A macOS packaging
test also checks the production bundle’s usage description and linked camera
permission plugin without requesting authorization.
[Controller/window tests](../../tests/ui/MainWindowTest.cpp) cover repeated stream
cycles with deterministic frames, cleared metadata after stop, immediate request
guards, failure visibility/logging/retry, switching during pending startup, and
shutdown. [Fake](../../tests/simulation/SimulationTest.cpp) and
[replay](../../tests/camera/RecordedVideoSourceTest.cpp) tests verify cancellation
acknowledgements. These checks do not prove successful physical capture.

Manual acceptance procedure (macOS, then Linux X11/Wayland as available):

1. Launch the built application, select a real device, and press Start. Grant
   camera access if prompted. Confirm Streaming and increasing frame sequences.
2. Press Stop. Confirm Stopped and cleared frame metadata after waiting.
3. Repeat at least five times; confirm capture resumes and the window responds.
4. Stop during Starting; confirm completion and that another start works.
5. Deny camera permission or make the device unavailable. Confirm a visible error
   and error log, then restore access and retry.
6. Switch devices during capture; confirm the replacement stays stopped. Close
   the window while streaming; confirm the process exits and releases the device.

On 2026-10-16, the maintainer confirmed successful physical capture and correct
reported resolution on macOS after the permission-plugin fix. Physical stop and
repeated cycles, further permission checks, Linux X11/Wayland, and Windows runtime
validation remain manual checks. No hardware success is claimed by automated tests.

Qt references: [QCamera](https://doc.qt.io/qt-6/qcamera.html),
[QVideoSink](https://doc.qt.io/qt-6/qvideosink.html), and
[QVideoFrame](https://doc.qt.io/qt-6/qvideoframe.html).

## Source loss and recovery (Issue #46)

The native adapter watches Qt device topology changes. If its selected device
vanishes it releases capture on the worker, reports an Unavailable error, and
enters Disconnected. Backend errors and invalid/unconvertible frames enter Fault.
A precise three-second timer (`CameraFrameTimeout`) also detects silent failure:
starting capture or receiving a valid frame arms it, so a source which never
produces a frame cannot remain Starting indefinitely. The timer starts after
permission is granted; the system permission dialog has no capture deadline.
Failure invalidates the converted-frame mailbox immediately, and native resources
are released before the terminal state is delivered. Late events from an earlier
start are ignored using the existing request generation.

Discovery already refreshes inventory after Qt topology notifications. Removal
clears selection, stops any active source, and permits a reconnected or alternative
device to be selected. No camera starts automatically. If a fault occurs while
the device is still listed, press Start to retry: the native session is recreated.
Both inventory-first and source-error-first notification orders are supported.

The desktop clears frame metadata on stop, source change, Disconnected, and Fault;
it only accepts structurally valid frames while Streaming. A separate presentation
timer clears metadata after three seconds without valid delivery, including for
alternate sources which fail to report loss. A subsequent valid frame restores
the description. This is receipt-based UI liveness, not a robot tracking freshness
policy. UI timers and queued worker events need a running event loop. At this stage
there is no pixel preview or vision processing pipeline to clear.

Automated checks simulate five unplug/reconnect cycles with both notification
orders, retry after Fault/Disconnected, alternate-device selection/start, invalid
and late-frame rejection, and a silent-source presentation timeout. Existing
native absent-device tests exercise repeated failure/retry without camera access.
They do not establish real device hotplug behavior.

Manual verification procedure on macOS and Linux X11/Wayland:

1. Start an external camera, confirm increasing frame sequences, then unplug it.
   Confirm no crash, visible error/state, cleared metadata, and refreshed inventory.
2. Reconnect it, select it explicitly, press Start, and confirm new frames.
3. Repeat at least five times, including unplug during Starting and switching to
   another camera after loss. Close the window during failure/recovery.
4. Exercise a backend stall or capture failure; confirm no-current-frame feedback
   within about three seconds and retry Start after restoring the device.

On 2026-10-19, the maintainer tested disconnecting an active iPhone Continuity
Camera on macOS. Their log shows Streaming at 11:37:54.005Z, frame expiry at
11:38:39.694Z, inventory changing from two cameras to one at 11:38:39.703Z,
then Stopping, Stopped, and Active camera cleared at 11:38:39.720Z. This confirms
the inventory-first disconnect path completed without a reported crash. The
inventory-triggered stop may supersede the adapter's own terminal error event;
a separate Fault/Disconnected event is not required on this path.

Physical reconnect/restart, repeated physical cycles, actual backend stalls,
Linux GUI, and Windows runtime remain unverified. Automated tests run without
physical camera capture.
