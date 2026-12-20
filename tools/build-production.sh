#!/usr/bin/env bash
# Builds everything needed to run the project from the repository root:
#   1. the Release desktop application with every feature (CMake preset `production`),
#      plus the offline AprilTag marker tool and the recorded-video replay adapter
#      (a library only: the app cannot open a recording yet);
#   2. the CodeCell C6 firmware image with battery telemetry (PlatformIO env battery-bench:
#      the production runtime plus the GPIO4 battery reading, CODECELL_PROVISIONAL_BATTERY=1).
#      --standard-firmware builds the default env esp32-c6-devkitc-1 (battery unknown) instead.
# Build only: nothing is flashed or uploaded. Firmware stays outside the CMake build.
#
# Usage: tools/build-production.sh [--no-firmware | --no-desktop] [--standard-firmware]
set -euo pipefail

usage() {
    sed -n '2,11p' "$0" | sed 's/^# \{0,1\}//'
}

build_desktop=1
build_firmware=1
firmware_env="battery-bench"
for arg in "$@"; do
    case "$arg" in
        --no-firmware) build_firmware=0 ;;
        --no-desktop) build_desktop=0 ;;
        --standard-firmware) firmware_env="esp32-c6-devkitc-1" ;;
        -h|--help) usage; exit 0 ;;
        *) echo "error: unknown argument '$arg'" >&2; usage >&2; exit 2 ;;
    esac
done

if [[ $build_desktop -eq 0 && $build_firmware -eq 0 ]]; then
    echo "error: --no-desktop and --no-firmware together build nothing" >&2
    usage >&2
    exit 2
fi

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo_root"

firmware_dir="Mini_Robot/firmware/codecell-c6"
build_dir="build/production"
artifacts=()

if [[ $build_desktop -eq 1 ]]; then
    echo "==> Desktop: configure and build preset 'production' (Release)"
    cmake --preset production
    cmake --build --preset production --parallel
    case "$(uname -s)" in
        Darwin)
            artifacts+=("$build_dir/Mini_Robot/src/micro_robot_desktop.app"
                        "$build_dir/Mini_Robot/tools/markers/micro_robot_print_markers") ;;
        MINGW*|MSYS*|CYGWIN*)
            artifacts+=("$build_dir/Mini_Robot/src/micro_robot_desktop.exe"
                        "$build_dir/Mini_Robot/tools/markers/micro_robot_print_markers.exe") ;;
        *)
            artifacts+=("$build_dir/Mini_Robot/src/micro_robot_desktop"
                        "$build_dir/Mini_Robot/tools/markers/micro_robot_print_markers") ;;
    esac
fi

if [[ $build_firmware -eq 1 ]]; then
    pio_bin="$(command -v pio || command -v platformio || true)"
    if [[ -z "$pio_bin" ]]; then
        echo "error: PlatformIO Core (pio) not found on PATH." >&2
        echo "       Install it per $firmware_dir/README.md, or pass --no-firmware." >&2
        exit 1
    fi
    echo "==> Firmware: PlatformIO env '$firmware_env' (build only, no upload)"
    if [[ $firmware_env == "battery-bench" ]]; then
        echo "    Battery voltage is published under provisional evidence (#309); batteryLow is"
        echo "    informational. Pass --standard-firmware for the battery-unknown default image."
    fi
    "$pio_bin" run -d "$firmware_dir" -e "$firmware_env"
    artifacts+=("$firmware_dir/.pio/build/$firmware_env/firmware.bin"
                "$firmware_dir/.pio/build/$firmware_env/firmware-provenance.json")
fi

echo
echo "==> Production artifacts"
missing=0
for path in "${artifacts[@]}"; do
    if [[ -e "$path" ]]; then
        echo "  $path"
    else
        echo "  MISSING: $path" >&2
        missing=1
    fi
done
exit "$missing"
