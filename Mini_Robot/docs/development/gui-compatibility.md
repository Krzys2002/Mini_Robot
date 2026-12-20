# Qt GUI compatibility on Linux and macOS

Source: [GUI compatibility tests](../../tests/ui/GuiCompatibilityTest.cpp),
[UI test entry point](../../tests/main.cpp), [test targets](../../tests/CMakeLists.txt),
and [MainWindow.cpp](../../src/ui/MainWindow.cpp).

The desktop GUI is one Qt 6 Widgets implementation for every platform. `src/ui` and
`src/app` contain no operating-system conditionals; the build selects only the
camera backend (see [camera backends](../overview/camera-backends.md)). Qt chooses
the platform plugin at startup: `wayland` or `xcb` on Linux and `cocoa` on macOS.

## Automated checks

`GuiCompatibilityTest` runs the main window with fake camera and transport
backends. The left menu opens scrollable submenus, and the right workspace shows
the camera or the visualizations for the current task. Mouse and keyboard input is injected at the window's
`QWindow`, so Qt's platform event dispatch and device-pixel scaling apply as they do
to native input.

Robot selection, Scan robots, Connect, Disconnect, and connection status stay in the bottom bar beside Stop and E-stop. Hover over the connection status for telemetry. Manual drive and detailed telemetry are in the Manual drive submenu. World-model information has its own submenu. Drag the divider to adjust the sidebar width. It stays stable when the camera source changes. At reduced
window sizes or increased text size, forms may expose a horizontal scrollbar.

File pickers and confirmation prompts are embedded to keep a single application
window. Covered controls are disabled while a prompt is open. Stop and E-stop
remain available, and Escape cancels a confirmation. Standalone widget tests
also exercise the reusable Qt views outside the main window.

| Case | Checks |
| --- | --- |
| `MainWindowStartsOnTheRequestedPlatform` | The requested platform plugin is active, the window is exposed, startup state is shown, and the camera controls can be reached at their minimum usable size. Prints platform, device-pixel ratio, screen, and window sizes. |
| `ResizedWindowKeepsControlsUsableAndRepaints` | Enlarging, shrinking below the layout minimum (clamped), and restoring the window; each size is repainted and keeps controls usable. Rendered pixels follow the device-pixel ratio. |
| `ScrollingAMenuKeepsTheCameraAndSafetyControlsInPlace` | The left menu scrolls independently while the camera, Stop, and E-stop stay fixed. |
| `MouseClicksDriveCameraAndRobotControls` | Clicks one logical pixel inside button corners, clicks on disabled buttons, press-and-release outside a button, and camera start/stop by mouse. |
| `KeyboardSelectsCamerasAndActivatesFocusedButtons` | Arrow keys on the closed camera drop-down select cameras; Space activates the focused button. |
| `TabStaysWithinVisibleEnabledControlsIncludingBack` | With **Manual drive** open, Tab cycles from Back through visible, enabled controls. The test checks the relative order of robot selection, Scan, and Connect in the bottom bar, reverse traversal from Back, and control geometry. Skipped where the platform gives buttons no Tab focus (macOS without keyboard navigation). |
| `CalibrationUsesTheMainWindowAndBackReturnsToCamera` | Calibration puts capture controls on the left and the preview on the right. Back restores the camera workspace, and closing the main window closes the calibration page. |
| `ScaleFactorSetsTheDevicePixelRatio` | The device-pixel ratio matches `QT_SCALE_FACTOR` (exactly on offscreen) and the layout remains in logical pixels. |

CTest runs the suite three times: through GoogleTest discovery at scale 1 (label
`ui`), and as `GuiCompatibility.ScaleFactor1_5` and `GuiCompatibility.ScaleFactor2`
(labels `ui;gui`) with `QT_SCALE_FACTOR` set. CI uses the offscreen platform on
Ubuntu and macOS:

```sh
ctest --preset linux-gcc -R 'GuiCompatibility' --output-on-failure
```

Inside a desktop session, `MICRO_ROBOT_TEST_QPA_PLATFORM` selects a real platform
plugin for the whole UI test executable instead of offscreen:

```sh
MICRO_ROBOT_TEST_QPA_PLATFORM=wayland ./build/linux-gcc/tests/micro_robot_tests --gtest_filter='GuiCompatibilityTest.*'
MICRO_ROBOT_TEST_QPA_PLATFORM=xcb QT_SCALE_FACTOR=2 ./build/linux-gcc/tests/micro_robot_tests --gtest_filter='GuiCompatibilityTest.*'
```

On macOS use `MICRO_ROBOT_TEST_QPA_PLATFORM=cocoa`. The windows appear on screen
while the tests run. A case that finds its window shrunk below the layout minimum
by the platform is reported as skipped, with the sizes, instead of failing (see
[small screens](#small-logical-screens)).

The automated checks do not pass input through the display server or window
manager, do not drag window edges, and avoid drop-down popups. Those remain part
of the [manual checklist](#manual-checklist).

## Linux results

Executed for #130 on Ubuntu 26.04.1 LTS (kernel 7.0.0), GNOME Shell 50.1 Wayland
session, Xwayland 24.1.10, Qt 6.10.2 with `qt6-wayland`, GCC 15.2.0 and Clang
21.1.8. The display is a 1920x1080 panel at 125% GNOME fractional scaling
(`scale-monitor-framebuffer` and `xwayland-native-scaling` enabled). GNOME 50 has
no Xorg session, so X11 was exercised through Xwayland.

| Platform plugin | `QT_SCALE_FACTOR` | Device-pixel ratio | `GuiCompatibilityTest` |
| --- | --- | --- | --- |
| offscreen | unset / 1.5 / 2 | 1 / 1.5 / 2 | 7/7 passed each |
| wayland (native) | unset | 1.25 | 7/7 passed, 3 repeated runs |
| wayland (native) | 1.5 | 1.875 | 3 passed, 4 skipped: window shrunk to 620x528 below its 554 px minimum height |
| wayland (native) | 2 | 2.5 | 3 passed, 4 skipped: window shrunk to 620x396 |
| xcb (Xwayland) | unset / 1.5 / 2 | 2 / 3 / 4 | 7/7 passed each, 3 repeated runs at 1 and 2 |

The complete UI executable (all 64 cases, including window, camera selection,
calibration wizard, and V4L2 tests) also passed three times on both `wayland` and
`xcb`; the two V4L2 hardware cases were skipped without
`MICRO_ROBOT_TEST_V4L2_DEVICE`.

`./build/linux-gcc/src/micro_robot_desktop` was started with
`QT_QPA_PLATFORM=wayland` and with `QT_QPA_PLATFORM=xcb`. Both logged startup,
discovered the integrated camera, and kept running until terminated, with no Qt
platform warnings.

Two defects found during validation were fixed:

- The Camera calibration button is shown below the camera selector but was reached
  last by Tab, because it is added after the other controls. It now follows the
  camera selector in the focus chain.
- `SilentSourceCannotLeaveAnOldFramePresentedAsCurrent` failed intermittently on
  the real platforms: its 3.1 s wait used Qt's default coarse timer, which may fire
  up to 5% early, before the 3 s frame watchdog. The wait is now a precise timer.

## Limitations

### Small logical screens

The historical #130 layout needed about 554 logical pixels of height (290x554 minimum here;
fonts and style change it). If the work area is smaller, for example 1920x1080 at
200% (540 logical pixels) or 1280x800 at 150%, the window cannot show all controls:

- **GNOME Wayland** fits the window into the work area below its minimum size, so the
  lowest panels (robot transport and WorldModel) are clipped and cannot be reached.
- **X11/Xwayland** keeps the minimum size, so the window extends past the screen edge.

The current layout scrolls controls on the left and reserves the right workspace
for images and maps. Stop and E-stop are below the workspace and stay visible
while scrolling. Automated offscreen checks run at 1×, 1.5×, and 2× scaling.
The historical measurements above describe the earlier layout. Extremely small
work areas can still fall below the main window's minimum size.

### Xwayland under fractional scaling

With GNOME's `xwayland-native-scaling`, X11 clients render at the next integer
scale (device-pixel ratio 2 at 125%) and the compositor scales the result down.
Text and lines can look slightly soft compared with the native Wayland plugin. Qt
uses the native plugin in a Wayland session when `qt6-wayland` is installed (see
[Ubuntu setup](linux-setup.md#gui-session-packages)); without it, Qt falls back to
`xcb` through Xwayland.

### Wayland window management

Wayland does not let clients position their windows, and GNOME may refuse to
activate a window that was not started from user input. Neither affects the
current GUI, which neither sets positions nor requires activation. The tests do not
rely on window activation.

### Not yet verified

- Physical mouse, keyboard, and touchpad input through the compositor, window edge
  dragging, maximize/restore, and drop-down popups on Wayland and X11.
- A native Xorg session and other compositors (KDE Plasma, wlroots).
- Multiple monitors with different scale factors, and moving the window between them.
- macOS: the automated checks run offscreen in [macOS CI](testing.md#macos-continuous-integration);
  the `cocoa` run and the manual checklist have not been executed for #130.

## Manual checklist

Run in each session to be verified (GNOME Wayland, X11, macOS), at 100% and at a
fractional or 200% display scale. Start the application from a terminal so that
the log is visible.

1. Launch. The left menu shows camera selection and actions. The right pane
   shows the live camera preview or its empty state. The status reads Ready.
2. Resize, maximize, and restore the window. Scroll the left menu and check
   that the right pane, Stop, and E-stop remain in place.
3. Open the camera drop-down with the mouse and choose a camera. The popup opens
   next to the drop-down and closes after the choice; Active camera source names it.
4. Click Start camera and Stop camera. Select a robot in the bottom bar, click Connect
   and Disconnect, and check that the camera controls remain visible.
5. Press Tab and Shift+Tab. Focus traverses the visible, enabled controls.
   Space activates the focused button and arrow keys change the camera.
6. Open calibration, visual control, obstacles, and the world and top views.
   Check that each task has relevant controls on the left and visuals on the
   right, with Back in the upper left. In tabletop calibration, switch between
   All points and Detected board. Confirm the app uses one window throughout.
7. Change the display scale while the application runs (and on a multi-monitor
   setup, move the window to the other monitor). Text and controls stay sharp and
   correctly sized.
8. Close the main window with the window-manager close button. The log ends with
   “Application shutdown complete (exit code 0)”.

| Session | Result |
| --- | --- |
| Ubuntu 26.04 GNOME Wayland, native plugin | Not yet executed |
| Ubuntu 26.04 GNOME Wayland, `QT_QPA_PLATFORM=xcb` (Xwayland) | Not yet executed |
| Native Xorg session | Not yet executed |
| macOS (Apple Silicon) | Not yet executed |
