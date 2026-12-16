#!/usr/bin/env bash
# Builds everything needed to run the project from the repository root:
#   1. the Release desktop application with every feature (CMake preset `production`),
#      plus the offline AprilTag marker tool;
#   2. the CodeCell C6 firmware image with battery telemetry (PlatformIO env battery-bench:
#      the production runtime plus the GPIO4 battery reading, CODECELL_PROVISIONAL_BATTERY=1).
# Build only: nothing is flashed or uploaded. Firmware stays outside the CMake build.
#
# Usage: tools/build-production.sh [--no-firmware] [--no-desktop]
set -euo pipefail

usage() {
    sed -n '2,9p' "$0" | sed 's/^# \{0,1\}//'
}

build_desktop=1
build_firmware=1
for arg in "$@"; do
    case "$arg" in
        --no-firmware) build_firmware=0 ;;
        --no-desktop) build_desktop=0 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "error: unknown argument '$arg'" >&2; usage >&2; exit 2 ;;
    esac
done

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo_root"

firmware_dir="Mini_Robot/firmware/codecell-c6"
firmware_env="battery-bench"
build_dir="build/production"
artifacts=()

if [[ $build_desktop -eq 1 ]]; then
    echo "==> Desktop: configure and build preset 'production' (Release)"
    cmake --preset production
    cmake --build --preset production --parallel
    case "$(uname -s)" in
        Darwin) artifacts+=("$build_dir/Mini_Robot/src/micro_robot_desktop.app") ;;
        MINGW*|MSYS*|CYGWIN*) artifacts+=("$build_dir/Mini_Robot/src/micro_robot_desktop.exe") ;;
        *) artifacts+=("$build_dir/Mini_Robot/src/micro_robot_desktop") ;;
    esac
    artifacts+=("$build_dir/Mini_Robot/tools/markers/micro_robot_print_markers")
fi

if [[ $build_firmware -eq 1 ]]; then
    pio_bin="$(command -v pio || command -v platformio || true)"
    if [[ -z "$pio_bin" ]]; then
        echo "error: PlatformIO Core (pio) not found on PATH." >&2
        echo "       Install it per $firmware_dir/README.md, or pass --no-firmware." >&2
        exit 1
    fi
    echo "==> Firmware: PlatformIO env '$firmware_env' (build only, no upload)"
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
