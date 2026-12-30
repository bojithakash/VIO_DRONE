#!/usr/bin/env bash
# Single command: camera + VIO (+ optional args, e.g. mapping:=true rviz:=true fps:=60)
source /opt/ros/jazzy/setup.bash
source "$(dirname "$(readlink -f "$0")")/../../../install/setup.bash" 2>/dev/null || source ~/vio_test/ws/install/setup.bash
exec ros2 launch vio_bringup vio.launch.py "$@"
