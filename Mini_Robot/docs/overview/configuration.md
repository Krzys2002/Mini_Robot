# Application configuration

Source: [ApplicationConfig.hpp](../../src/infrastructure/configuration/ApplicationConfig.hpp),
[ConfigLoader.hpp](../../src/infrastructure/configuration/ConfigLoader.hpp),
[ConfigLoader.cpp](../../src/infrastructure/configuration/ConfigLoader.cpp), and the
[example file](../../config/micro_robot.example.ini).

`micro_robot_configuration` is a Qt-free cross-cutting M1 service that depends on
common types, camera API value types, and logging. It builds and is tested with
`MICRO_ROBOT_BUILD_DESKTOP=OFF`.

## Ownership and module access

`ApplicationConfig` is a plain struct of typed sections (`logging`, `robot`,
`robotFootprint`, `camera`, `manual`, `tracking`, `visualControl`, `simulation`). Member initializers
are the built-in defaults. The composition
root ([main.cpp](../../src/app/main.cpp)) loads one instance at startup and
injects the individual values that each module needs, for example the robot ID
into `DesktopController`, the capture settings into the live camera factory, the
frame interval into `FakeCameraConfig`, the telemetry interval into
`SimulationTransportConfig`, and the robot footprint into `PlanningMapController`
(falling back to the defaults with a warning when it exceeds the planning
limits). There
is no global settings object; modules do not read files or know key names, and
no GUI widget stores settings. All file keys are mapped to typed fields in one
table in `ConfigLoader.cpp`.

Durations are `std::chrono::milliseconds` in code; file keys carry an `_ms`
suffix. New settings (camera selection, transport parameters, controller gains,
and so on) are added by extending a section struct, the key table, the example
file, and the tests.

## File format

The initial format is INI-style text, chosen because it is human-editable, needs
no additional dependency, and keeps the parser Qt-free and unit-testable:

```ini
# full-line comment ('#' or ';')
[robot]
id = 1
```

Section and key names are case-sensitive; enumeration and boolean values are not.
Values are taken literally after trimming surrounding whitespace, so there are no
inline comments or quoting. A UTF-8 byte order mark and CRLF line endings are
accepted. Every setting is optional.

| Key | Accepted values | Default |
| --- | --- | --- |
| `logging.level` | `debug`, `info`, `warning`, `error` | `info` |
| `logging.file_enabled` | `true`/`false` (also `yes`/`no`, `on`/`off`, `1`/`0`) | `true` |
| `logging.file_path` | UTF-8 path; empty selects the [default log location](logging.md#desktop-application) | empty |
| `logging.control_run_directory` | UTF-8 path; empty selects the per-user `control-runs` directory | empty |
| `robot.id` | integer 0 to 4294967295 | `1` |
| `robot_footprint.radius_m` | finite positive distance; the desktop also requires at most 0.5 m | `0.036` (provisional, [clearance](clearance.md#footprint)) |
| `robot_footprint.safety_margin_m` | finite non-negative distance; the desktop also requires at most 0.5 m | `0.01` (provisional) |
| `robot_footprint.height_m` | finite non-negative distance; the desktop also requires at most 0.5 m | `0.05` (provisional, [robot masking](obstacle-detection.md#robot-masking-and-keep-outs-320)) |
| `robot_footprint.localization_uncertainty_m` | finite non-negative distance; the desktop also requires at most 0.5 m | `0.005` (provisional, #224) |
| `robot_footprint.max_speed_m_per_s` | finite positive speed; the desktop also requires at most 5 m/s and raises it to `manual.maximum_linear_m_per_s` when lower | `0.15` (provisional) |
| `robot_footprint.keepout_max_growth_m` | finite non-negative distance; the desktop also requires at most 0.5 m | `0.05` (provisional) |
| `obstacle_detection.enabled` | boolean | `false` (manual obstacles only; [obstacle detection](obstacle-detection.md)) |
| `obstacle_detection.period_ms` | integer 1 to 10000 | `200` |
| `obstacle_detection.luma_threshold` | finite positive 8-bit difference | `40` (provisional) |
| `obstacle_detection.chroma_threshold` | finite positive 8-bit difference | `16` (provisional) |
| `obstacle_detection.min_blob_pixels` | integer 1 to 4294967295 | `4` (provisional) |
| `obstacle_detection.min_pixels_per_cell` | integer 1 to 4294967295 | `6` (provisional) |
| `obstacle_detection.min_hit_pixels` | integer 1 to 4294967295 | `2` (provisional) |
| `obstacle_detection.hit_fraction` | finite number in (0,1]; the desktop also requires it above `free_fraction` | `0.2` (provisional) |
| `obstacle_detection.free_fraction` | finite number in [0,1) | `0.05` (provisional) |
| `obstacle_detection.robot_mask_margin_m` | finite non-negative distance; the desktop also requires at most 0.5 m | `0.01` (provisional) |
| `obstacle_detection.max_mask_pose_skew_ms` | integer 0 to 10000 | `250` (provisional) |
| `obstacle_detection.max_mask_motion_growth_m` | finite non-negative distance; the desktop also requires at most 0.5 m | `0.05` (provisional) |
| `obstacle_detection.lost_robot_hold_ms` | integer 0 to 600000 | `3000` (provisional) |
| `camera.resolution` | `auto` (device default) or `<width>x<height>`, each 1 to 8192 (for example `1280x720`) | `auto` |
| `simulation.update_interval_ms` | integer 1 to 10000 | `100` |
| `simulation.camera_frame_interval_ms` | integer 1 to 10000 | `33` |
| `simulation.telemetry_interval_ms` | integer 0 to 10000; `0` reports on every update | `0` |
| `manual.maximum_linear_m_per_s` | finite positive speed; lowered to the robot's advertised limit | unset: robot-advertised, else `0.1` |
| `manual.maximum_angular_rad_per_s` | finite positive speed; lowered to the robot's advertised limit | unset: robot-advertised, else `1.0` |
| `visual_control.position_gain_per_s` | finite positive gain | `1.0` |
| `visual_control.bearing_gain_per_s` | finite positive gain above position gain | `3.0` |
| `visual_control.final_heading_gain_per_s` | finite positive gain | `2.0` |
| `visual_control.position_tolerance_m` | finite positive distance; exit tolerance must exceed it | `0.005` |
| `visual_control.position_exit_tolerance_m` | finite distance above position tolerance | `0.01` |
| `visual_control.heading_tolerance_rad` | finite positive angle up to pi | `0.03` |
| `visual_control.turn_in_place_rad` | finite positive angle up to pi/2 | `1.0471975511965976` |
| `visual_control.align_final_heading` | boolean | `true` |

Calibration and workspace profiles are not part of this file; they will use
their own per-camera profile format when the calibration issues are implemented.

## File location

Without arguments the application reads `micro_robot.ini` from Qt's per-user
`AppConfigLocation`:

| Platform | Configuration file |
| --- | --- |
| macOS | `~/Library/Preferences/Micro Robot/micro_robot.ini` |
| Ubuntu | `~/.config/Micro Robot/micro_robot.ini` (honours `XDG_CONFIG_HOME`) |
| Windows | `%LOCALAPPDATA%/Micro Robot/micro_robot.ini` |

`--config <file>` selects another file, for example an experiment-specific one:

```sh
./build/src/micro_robot_desktop --config config/micro_robot.example.ini
```

The application never creates or rewrites the configuration file. Copy the
[example file](../../config/micro_robot.example.ini) and edit it.

## Failure behavior

Loading never prevents startup; every problem falls back to defaults:

| Situation | Result | Log |
| --- | --- | --- |
| Valid file | Values applied | Info: file loaded |
| Default file absent | Defaults | Info: no file, using defaults |
| `--config` file absent | Defaults | Error naming the file |
| Path is not a regular file or cannot be opened | Defaults | Error naming the file |
| Invalid value, unknown key/section, malformed line | Setting keeps its default; other valid entries still apply | Warning summary plus one warning per problem |
| Repeated key | Last valid value wins | Warning naming both lines |

Diagnostics name the file, line, key, rejected value, accepted range, and the
value that remains in effect, for example:

```text
[WARNING] [config] /home/me/.config/Micro Robot/micro_robot.ini:2: invalid value 'seven' for 'robot.id' (expected an integer from 0 to 4294967295); keeping 1
```

Configuration is loaded before the logger exists, because the logger's level
and file come from it. The loader therefore returns diagnostics instead of
logging; `logConfigLoadResult` writes them through the `config` log channel
once all log sinks are attached, so they reach both stderr and the log file.

## Verification

[Configuration tests](../../tests/configuration/ConfigLoaderTest.cpp) cover
defaults, every key, whitespace/comments/BOM/CRLF, boundary and invalid values,
unknown and malformed entries, duplicates, missing and unreadable files, log
output, and that the shipped example file is valid and matches the defaults.
See the [testing guide](../development/testing.md).

`camera.resolution` is applied by both live camera backends. A size the device
does not offer falls back to a supported mode and logs a warning; see
[capture resolution](camera-backends.md#capture-resolution). It does not affect
the fake camera or recorded video.

With native camera streaming (#31), `simulation.camera_frame_interval_ms` remains
a fake-camera setting for alternate compositions/tests; it does not change a
physical device’s capture rate.

### Tracking age

`[tracking] stale_after_ms` and `lost_after_ms` default to 250 and 1000 ms.
Both accept 1–10000 ms and the stale threshold must be strictly below the lost
threshold; an invalid ordering resets both to defaults with a warning. These are
initial software settings, not measured safety limits. Tune them to the camera
and experiment and verify physical behavior before relying on them.

Tracking smoothing: `position_alpha` and `heading_alpha` in `[tracking]` accept
finite values in (0,1], defaulting to 1. See [tracker behavior](robot-tracking.md#pose-smoothing).

### Visual-control tuning and activation

`[visual_control]` exposes the software gains, entry/exit tolerances and
turn-in-place threshold. The composition root injects those values together
with the `[manual]` speed limits. The policy shapes its output; ControlLoop
reapplies the same configured limits as the final command bound. These defaults
are bring-up settings, not physically calibrated values.

Live visual motion is enabled only with the simulation transport. The BLE
transport remains available for connection and manual-drive work, while live
visual command submission stays disabled until the physical acceptance gates
are complete. A configuration file cannot override this activation boundary.
