#!/usr/bin/env bash
# Stop every process of the VIO stack. Never kills its own ancestors (safe inside compound shell commands).
anc=" $$ "; p=$$; while [ "$p" -gt 1 ]; do p=$(awk '{print $4}' /proc/$p/stat 2>/dev/null || echo 1); anc+="$p "; done
kill_pat() { for pid in $(pgrep -f "$1"); do [[ "$anc" == *" $pid "* ]] || kill -"$2" "$pid" 2>/dev/null; done; }
kill_pat "ros2 launch vio_bringup" INT; sleep 2
# launches started in the background ignore SIGINT and would keep respawning nodes: escalate
kill_pat "ros2 launch vio_bringup" TERM; sleep 1; kill_pat "ros2 launch vio_bringup" KILL
for p in realsense2_camera_node run_subscribe_msckf "lib/vio_core/vio_guard" "lib/vio_mapper/vio_mapper" px4_vio_bridge "lib/vio_mapper/emitter_splitter" "cam2_extrinsics"; do kill_pat "$p" TERM; done
sleep 2
for p in realsense2_camera_node run_subscribe_msckf lib/vio_core/vio_guard; do kill_pat "$p" KILL; done; sleep 1
left=$(for p in realsense2_camera_node run_subscribe_msckf lib/vio_core/vio_guard; do pgrep -f "$p"; done)
[ -z "$left" ] && echo "VIO stack stopped" || echo "still running: $left"
