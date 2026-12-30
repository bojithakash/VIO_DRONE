#!/bin/bash
# Runs vio_test on the Radxa (camera + VIO + map) and opens RViz on this PC. Ctrl+C stops both.
R=${RADXA:-radxa@10.42.0.1}; H="$(cd "$(dirname "$0")" && pwd)"; S="ssh -o ConnectTimeout=6"
c=$(timeout 15 $S -o BatchMode=yes $R 'echo OK; date +%s; cat /sys/module/uvcvideo/srcversion 2>/dev/null || echo none; grep -l 0b3a /sys/bus/usb/devices/*/idProduct 2>/dev/null | wc -l; pgrep -f "realsense2_camera_node|ros2 launch vio_bringup|[r]ealsense2_came" | grep -vx $$ | wc -l; grep -ls "^State:.D" /proc/[0-9]*/task/*/status | xargs -r -n1 dirname | xargs -r -I{} cat {}/comm | grep -c realsense') 
set -- $c; [ "$1" = OK ] || { echo "Cannot reach the Radxa. Connect this PC to the RADXA_DRONE Wi-Fi."; exit 1; }
[ "$6" = 0 ] || { echo "The camera driver is jammed on the Radxa. Reboot it first."; exit 1; }
[ "$5" = 0 ] || { echo "A camera driver or VIO is already running on the Radxa. Stop it first (only one can use the camera)."; exit 1; }
[ "$4" != 0 ] || { echo "D435i not found on the Radxa's USB."; exit 1; }
[ "$3" = 481BFC00E4FD5950221E0B9 ] || { echo "The corrected USB camera driver is not active. On the Radxa: sudo bash ~/uvc_fix/install.sh"; exit 1; }
d=$(( $(date +%s) - $2 )); if [ ${d#-} -gt 2 ]; then echo "Radxa clock differs by $d s; RViz may hide frames. To fix:  ssh -t $R \"sudo date -s @\$(date +%s)\""; fi
source /opt/ros/jazzy/setup.bash; export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
trap 'kill $V 2>/dev/null' EXIT
rviz2 -d "$H/vio.rviz" > "$H/rviz.log" 2>&1 & V=$!
$S -tt $R 'export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET; exec ~/vio_test/ws/src/vio_bringup/scripts/run_vio.sh mapping:=true '"$VIO_ARGS"
