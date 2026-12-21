# Build and development setup

Source: [root CMakeLists.txt](../../CMakeLists.txt),
[platform/toolchain module](../../cmake/MicroRobotPlatform.cmake),
[CMake presets](../../CMakePresets.json),
[source targets](../../src/CMakeLists.txt), and
[test targets](../../tests/CMakeLists.txt).
Unless stated otherwise, commands in this guide run from the checkout's
`Mini_Robot` directory; GitHub workflows live one level above it in `.github`.

## Repository-root builds and CLion

The repository also has a top-level CMake project and preset file. Open the whole
repository in CLion, enable the imported host preset under Settings → Build,
Execution, Deployment → CMake, and select `micro_robot_desktop` to run/debug.
See the [repository README](../../../README.md#open-the-repository-in-clion) for
setup and [JetBrains' preset instructions](https://www.jetbrains.com/help/clion/cmake-presets.html)
for profile import/activation.

The same preset names work from the repository root. Root builds use
`build/<preset>/Mini_Robot/src/` for desktop artifacts, whereas standalone builds
use `Mini_Robot/build/<preset>/src/`. Root CTest discovers the nested tests.
Use separate build trees for the two source roots; existing standalone CI
commands remain valid. Firmware stays in its own PlatformIO projects.

For a GUI-only root or standalone build, `cmake --preset desktop` and
`cmake --build --preset desktop --parallel` build `micro_robot_desktop` without
GoogleTest. Select that executable in CLion. Optional `firmware_*` custom targets
delegate build-only operations to discovered `firmware/*/platformio.ini` projects
when `pio` is found; no embedded code enters desktop targets. The
[same-window workflow](clion-workspace.md) covers native plugin attachment and
`MICRO_ROBOT_PLATFORMIO_EXECUTABLE` / `MICRO_ROBOT_ENABLE_FIRMWARE_TOOLS` settings.

## Required dependencies

- A C++20 compiler and CMake 3.24 or newer.
- Ninja for the examples below; other CMake generators may also be used.
- Qt 6 Widgets and Multimedia for the desktop build. Qt Core is used by the
  application controllers; Multimedia is isolated in the device-discovery adapter.
- OpenCV core, imgproc, and videoio for recorded-video replay (default ON) and,
  on Linux, for the default V4L2 [camera backend](../overview/camera-backends.md).
  Set `-DMICRO_ROBOT_BUILD_REPLAY=OFF` to omit the replay adapter and its tests.
- Chessboard capture requires OpenCV core/imgproc and calib3d on OpenCV 4, or
  objdetect on OpenCV 5. Desktop builds include it automatically. For headless
  detector tests enable `-DMICRO_ROBOT_BUILD_CALIBRATION=ON`.
- GoogleTest when BUILD_TESTING is ON (the default). CMake first uses an installed
  GTest CONFIG package, then downloads pinned GoogleTest 1.17.0 if unavailable.

Configuration fails if a platform-independent target links a platform library
or a concrete backend; see [platform boundaries](../overview/platform-boundaries.md).

The [BLE lifecycle](../overview/ble-connection.md) requires Qt 6.2+ Bluetooth
when `-DMICRO_ROBOT_BUILD_BLE=ON`. The option defaults to OFF and stays off in the
`core` and host test presets, but the `desktop` preset sets it ON, so a desktop-preset
build needs the Qt Bluetooth module installed (Ubuntu: `qt6-connectivity-dev`).
Without it, `cmake --preset desktop` fails at `find_package(Qt6 ... Bluetooth)`.
The BLE target can also be built/tested without the desktop or OpenCV.

The current source does not discover or link Eigen, spdlog, JSON,
or network libraries. They are planned dependencies,
not prerequisites for today's simulation demo. The optional runtime settings file is
described in [Application configuration](../overview/configuration.md).

Qt Multimedia supplies read-only [system camera discovery](../overview/camera-discovery.md).
The [streaming adapter](../overview/camera-streaming.md) uses the same component for physical capture. Install this
component from the same Qt distribution/version as Widgets.

## Platform and compiler configuration

One CMake configuration serves macOS, Linux, and Windows; switching platform or
compiler needs a fresh build directory but no edits to CMake files.

- The root `CMakeLists.txt` sets C++20 (required, no compiler extensions) for every
  target, including a downloaded GoogleTest.
- [cmake/MicroRobotPlatform.cmake](../../cmake/MicroRobotPlatform.cmake) holds all
  operating-system and compiler conditionals: OS detection, compiler checks, warning
  flags (`micro_robot_target_defaults()`), and desktop executable packaging
  (`micro_robot_configure_desktop_executable()`: app bundle on macOS, GUI subsystem
  on Windows). `src/` and `tests/` CMake files stay platform-neutral.
- Qt 6, OpenCV, and GoogleTest are located with `find_package()`. No Homebrew,
  SDK, or distribution-specific paths are hardcoded; non-standard installations
  are supplied at configure time through `CMAKE_PREFIX_PATH` or `<Package>_DIR`.
- Configure prints the detected platform and compiler, for example
  `Micro Robot: Linux with GNU 15.2.0, C++20`.
- `MICRO_ROBOT_CAMERA_BACKEND` selects the desktop's live
  [camera backend](../overview/camera-backends.md): `V4L2` (default on Linux; OpenCV
  `videoio` on `/dev/video*`) or `Qt` (Qt Multimedia; the default and only choice on
  macOS and Windows). Configure prints the choice, for example
  `Micro Robot: live camera backend V4L2`, and rejects `V4L2` on other platforms.

| Platform | Supported compilers | Minimum | Validation |
| --- | --- | --- | --- |
| macOS | Apple Clang | 14 | macOS CI (Debug) |
| Linux | GCC, Clang | GCC 11, Clang 14 | [Ubuntu 24.04 CI](testing.md#linux-continuous-integration) (GCC and Clang, Debug); see also [Ubuntu setup](linux-setup.md#verification-status) |
| Windows | MSVC | 19.29 (VS 2019 16.10) | [Windows CI](testing.md#windows-continuous-integration) authored (MSVC, Release); successful execution pending |

Other compilers, older versions, or other platforms produce a configure warning
but are not blocked.

### CMake presets

[CMakePresets.json](../../CMakePresets.json) provides Debug presets, each building
into `build/<preset>`. Tests are enabled except in the GUI-only `desktop` and
`production` presets. `production` is the one Release preset for every host.
Platform presets are filtered by
host, so `cmake --list-presets` shows only those for the current OS and `core`.

| Preset | Host | Compiler | Targets |
| --- | --- | --- | --- |
| `desktop` | any | Native default toolchain | Explicit desktop/replay ON, tests OFF; build preset selects only `micro_robot_desktop` |
| `production` | any | Native default toolchain | Release; desktop, BLE, replay, vision, calibration and marker tools ON; tests and firmware targets OFF; build preset selects `micro_robot_desktop`, `micro_robot_print_markers` and `micro_robot_camera_replay` (the replay adapter is a library; the app cannot open a recording yet). `tools/build-production.sh` also builds the C6 `battery-bench` firmware image (production runtime with provisional battery telemetry, by operator decision; `--standard-firmware` builds the default image) |
| `macos` | macOS | `clang++` (Apple Clang) | Default options (desktop and replay ON) |
| `linux-gcc` | Linux | `g++` | Default options |
| `linux-clang` | Linux | `clang++` | Default options |
| `windows-msvc` | Windows | `cl` (MSVC) | Default options with Qt camera backend; Release |
| `core` | any | Default `c++` | Core libraries and tests only; Qt and OpenCV are not searched |

Each name works for configure, build, and test:

```sh
cmake --preset linux-gcc
cmake --build --preset linux-gcc
ctest --preset linux-gcc
```

Test presets run the hardware-free [regression suite](testing.md#regression-suite):
they exclude the `hardware` label. Extra cache variables can be appended to the
configure command, for example
`cmake --preset macos -DCMAKE_PREFIX_PATH="$(brew --prefix qt)"`. Machine-specific
presets belong in an untracked `CMakeUserPresets.json`. CLion and other
preset-aware IDEs list the presets as build profiles. Build directories
(`build/`, CLion's `cmake-build-*/`, Visual Studio's `out/`) and
`CMakeUserPresets.json` are ignored by Git.

## macOS

Install Xcode Command Line Tools, then install CMake, Ninja, and Qt through
Homebrew or provide equivalent installations. With Homebrew:

```sh
brew install cmake ninja qt opencv
cmake -S . -B build/debug -G Ninja -DCMAKE_BUILD_TYPE=Debug   -DCMAKE_PREFIX_PATH="$(brew --prefix qt)" -DBUILD_TESTING=ON
cmake --build build/debug --parallel 3
ctest --test-dir build/debug --output-on-failure --no-tests=error
open build/debug/src/micro_robot_desktop.app
```

For Release, use a separate build directory and `-DCMAKE_BUILD_TYPE=Release`.
The app links installed Qt libraries; it is not a deployed standalone bundle.
The current [macOS CI](testing.md#macos-continuous-integration) uses Debug only.

## Ubuntu and Windows

The [Ubuntu setup guide](linux-setup.md) takes a clean Ubuntu 24.04 LTS installation
to a tested build: apt packages, GCC/Clang and headless recipes, camera and BlueZ
requirements, and Linux-specific troubleshooting, with explicit verification limits.

For Windows, install a C++20 toolchain, CMake, and Qt 6 Widgets/Multimedia
built for that toolchain, plus compatible OpenCV packages including the chessboard
component listed above. Run from the Visual Studio developer terminal with the
`windows-msvc` preset. First add Qt `bin` and the matching x64 MSVC OpenCV `bin`
to `PATH` as shown in [Windows deployment](windows-deployment.md#build); runtime
DLLs are needed during build-time test discovery and CTest:

```sh
cmake --preset windows-msvc -DMICRO_ROBOT_BUILD_DESKTOP=ON -DMICRO_ROBOT_BUILD_REPLAY=ON \
  -DCMAKE_PREFIX_PATH="C:/Qt/your-compatible-Qt-prefix;C:/path/to/OpenCV/cmake"
cmake --build --preset windows-msvc --parallel 4
ctest --preset windows-msvc
```

The prefixes are placeholders; use your actual compatible installations. The
`windows-msvc` preset uses Ninja with a single Release configuration, so
`--config` is not needed. For packaging and runtime deployment,
see [Windows deployment](windows-deployment.md).

## Domain-only and offline builds

```sh
cmake -S . -B build/qt-free -G Ninja -DCMAKE_BUILD_TYPE=Debug   -DMICRO_ROBOT_BUILD_DESKTOP=OFF -DBUILD_TESTING=ON
cmake --build build/qt-free --parallel
ctest --test-dir build/qt-free --output-on-failure --no-tests=error
```

This omits Qt discovery and all GUI targets, but includes the OpenCV replay adapter.
For a build with neither Qt nor OpenCV, use the `core` preset, which also disables
`MICRO_ROBOT_BUILD_REPLAY` and `MICRO_ROBOT_BUILD_CALIBRATION`. The camera contract
tests carry the `core` label like the other domain tests. For offline builds,
install GTest or add `-DFETCHCONTENT_SOURCE_DIR_GOOGLETEST=/path/to/googletest`.
Use `-DBUILD_TESTING=OFF` to omit tests and the GTest dependency entirely.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| Qt6 package not found | Pass the matching installation prefix via CMAKE_PREFIX_PATH, or disable desktop for a domain-only build. |
| OpenCV package not found | Install OpenCV or set OpenCV_DIR to its CMake package directory; disable desktop, replay and standalone calibration to omit it. |
| GoogleTest download fails | Network access or installed GTest; alternatively provide an existing source checkout. |
| No tests found | Configure BUILD_TESTING=ON, build test targets, then run CTest from that build directory. |
| Old compiler/Qt or generator persists | Use a fresh build directory when switching toolchains/platforms. |
| Configure warns that a compiler is unsupported or too old | Use a compiler from the platform table above, e.g. via a preset or `-DCMAKE_CXX_COMPILER`. |
| A preset is missing from `cmake --list-presets` | Presets are host-specific; use one for the current OS, and CMake 3.24 or newer. |
| macOS logs “Could not find permission plugin for QCameraPermission” | Reload CMake and rebuild the desktop target, which must use `qt_add_executable()` to import the native plugin. Run the rebuilt `.app`; a correct Info.plist alone is insufficient. |
| UI tests need a display | The UI test entry point sets QT_QPA_PLATFORM=offscreen; domain tests need no QApplication. |

See [testing](testing.md) for suite selection and test additions, and
[the source map](../overview/source-map.md) for CMake target ownership.
