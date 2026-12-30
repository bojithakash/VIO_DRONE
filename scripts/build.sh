#!/usr/bin/env bash
# Build drone_1.5.2 GENTLY (this laptop froze with parallel builds; px4_msgs is the heavy one). Sources the vio_test workspace as underlay (not modified).
# usage: scripts/build.sh [colcon args...]     e.g. scripts/build.sh --packages-select drone152_bringup
set -eo pipefail
cd "$(dirname "$0")/.."
ROOT="$PWD"; VIO_WS="${VIO_WS:-$([ -d "$ROOT/vio_test/ws/src" ] && echo "$ROOT/vio_test/ws" || echo "$HOME/vio_test/ws")}"
source /opt/ros/jazzy/setup.bash
[ -f "$VIO_WS/install/setup.bash" ] && source "$VIO_WS/install/setup.bash" || echo "[build] WARNING: $VIO_WS/install not found (VIO not built?)"
MAKEFLAGS="${MAKEFLAGS:--j2}" nice -n 19 colcon build --symlink-install --executor sequential --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
