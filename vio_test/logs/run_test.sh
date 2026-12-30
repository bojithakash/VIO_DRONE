#!/usr/bin/env bash
# run_test.sh NAME SECONDS <launch command...>
source ~/vio_test/ws/install/setup.bash
name=$1; dur=$2; shift 2
~/vio_test/ws/src/vio_bringup/scripts/stop_vio.sh >/dev/null 2>&1; pkill -f '^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch .*cam_only'; sleep 2
setsid "$@" > ~/vio_test/logs/test_$name.log 2>&1 & lp=$!
sleep 15
read -r c0 < <(awk '/^cpu /{print $2+$3+$4+$5+$6+$7+$8}' /proc/stat)
declare -A t0; for p in $(pgrep -f 'realsense2_camera_node|run_subscribe_msckf|vio_guard'); do t0[$p]=$(awk '{print $14+$15}' /proc/$p/stat); done
python3 ~/vio_test/logs/usb_stream_test.py $dur > ~/vio_test/logs/result_$name.json
read -r c1 < <(awk '/^cpu /{print $2+$3+$4+$5+$6+$7+$8}' /proc/stat)
ncpu=$(nproc); tot=0
for p in "${!t0[@]}"; do [ -e /proc/$p ] || continue; t1=$(awk '{print $14+$15}' /proc/$p/stat); n=$(tr '\0' ' ' </proc/$p/cmdline | grep -oE 'realsense2_camera_node --ros-args -r __node:=[a-z0-9]+|run_subscribe_msckf|vio_guard' | sed 's/.*__node:=/rs:/'); pct=$(awk -v a=${t0[$p]} -v b=$t1 -v c0=$c0 -v c1=$c1 -v n=$ncpu 'BEGIN{printf "%.1f", 100*(b-a)/(c1-c0)*n}'); echo "cpu $n $pct%"; done > ~/vio_test/logs/cpu_$name.txt
echo "errors: $(grep -cE 'MIPI|REC error|start failure|Frames didn|timeout' ~/vio_test/logs/test_$name.log)" >> ~/vio_test/logs/cpu_$name.txt
kill -TERM -$lp 2>/dev/null; ~/vio_test/ws/src/vio_bringup/scripts/stop_vio.sh >/dev/null 2>&1; pkill -f '^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch .*cam_only'; sleep 2
echo "done $name"
