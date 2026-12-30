#!/usr/bin/env bash
# Reproduce this workspace on the Radxa Q6A (Ubuntu 24.04 arm64, ROS 2 Jazzy already installed).
# Usage:  bash setup_q6a.sh           (run from the vio_test folder copied to the Q6A)
# Build is deliberately gentle (1 package at a time, make -j2): OpenVINS/Eigen compile units need ~1.5-2 GB RAM
# each and a 6 GB budget board will freeze or OOM with full parallelism.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$HERE/ws"
OV_COMMIT=69488123ed9362dd44b6f28e7f4680abbff1442b   # rpng/open_vins master, 2025-11-30 (tested here)

echo "== 1/4 apt dependencies (needs sudo)"
sudo apt-get update
sudo apt-get install -y ros-jazzy-realsense2-camera ros-jazzy-librealsense2 ros-jazzy-cv-bridge \
  ros-jazzy-image-transport ros-jazzy-tf2-ros ros-jazzy-tf2-geometry-msgs ros-jazzy-nav-msgs \
  ros-jazzy-message-filters ros-jazzy-rviz2 ros-jazzy-rosbag2 libceres-dev libeigen3-dev \
  libopencv-dev libboost-all-dev python3-numpy python3-colcon-common-extensions

echo "== 2/4 RealSense udev rules (USB access without root)"
if [ ! -f /etc/udev/rules.d/99-realsense-libusb.rules ]; then
  curl -fsSL https://raw.githubusercontent.com/IntelRealSense/librealsense/master/config/99-realsense-libusb.rules \
    | sudo tee /etc/udev/rules.d/99-realsense-libusb.rules >/dev/null
  sudo udevadm control --reload-rules && sudo udevadm trigger
fi

echo "== 3/4 OpenVINS source (pinned) + Jazzy patch"
if [ ! -d "$WS/src/open_vins/.git" ]; then
  git clone https://github.com/rpng/open_vins.git "$WS/src/open_vins"
fi
cd "$WS/src/open_vins"
git fetch --depth 1 origin "$OV_COMMIT" 2>/dev/null || true
git checkout -q "$OV_COMMIT"
if git apply --check "$WS/src/vio_bringup/config/openvins_jazzy.patch" 2>/dev/null; then
  git apply "$WS/src/vio_bringup/config/openvins_jazzy.patch"; echo "patch applied"
else
  echo "patch already applied (or tree differs) - check 'git diff'"
fi

echo "== 4/4 build (gentle)"
cd "$WS"
source /opt/ros/jazzy/setup.bash
export MAKEFLAGS=-j2
nice -n 10 colcon build --symlink-install --executor sequential --parallel-workers 1 \
  --packages-up-to vio_bringup vio_validation px4_vio_bridge --cmake-args -DCMAKE_BUILD_TYPE=Release
echo
echo "Done. Next (camera plugged in, USB 3 port):"
echo "  source $WS/install/setup.bash"
echo "  ros2 launch realsense2_camera rs_launch.py enable_infra1:=true enable_infra2:=true enable_gyro:=true enable_accel:=true unite_imu_method:=2 'depth_module.infra_profile:=640x360x60'"
echo "  ros2 run vio_bringup gen_calibration.py --out $WS/src/vio_bringup/config/d435i   # YOUR unit's calibration"
echo "  then stop that driver and run: $WS/src/vio_bringup/scripts/run_vio.sh"
