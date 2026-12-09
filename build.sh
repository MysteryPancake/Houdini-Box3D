#!/usr/bin/env bash
# Shortcut for: cmake -S . -B build, then cmake --build build --parallel.
# CMake finds Houdini and fetches the Box3D submodule itself (CMakeLists.txt).
# "./build.sh debug" turns on debug logging (prints to Houdini's console); a plain build turns it off again.
# "./build.sh relwithdebinfo" (or BUILD_TYPE=RelWithDebInfo ./build.sh) builds for gdb; the two words combine.
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")"

DBG=OFF
BUILD_TYPE="${BUILD_TYPE:-Release}"
for arg in "$@"; do
    case "$arg" in
        debug) DBG=ON ;;
        relwithdebinfo) BUILD_TYPE=RelWithDebInfo ;;
        *) echo "Unknown argument \"$arg\": use debug and / or relwithdebinfo." >&2; exit 1 ;;
    esac
done
echo "Debug logging: $DBG, configuration: $BUILD_TYPE"

# --- Wipe build/ if this folder was moved or renamed (CMake refuses a cache from another folder) ---
MARKER="build/.configured_from"
if [ -f "$MARKER" ] && [ "$(cat "$MARKER")" != "$PWD" ]; then
    echo "Folder changed from \"$(cat "$MARKER")\", resetting build folder..."
    rm -rf build
fi

# --- Configure every time, so BOX3DDOP_DEBUG never keeps a stale cached value ---
cmake -S . -B build -DCMAKE_BUILD_TYPE="$BUILD_TYPE" -DBOX3DDOP_DEBUG="$DBG"
echo "$PWD" > "$MARKER"

JOBS="$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 4)"
cmake --build build --parallel "$JOBS"

echo
echo "BUILD OK. Close Houdini before rebuilding; the plugin is copied to ~/houdiniX.Y/dso."
