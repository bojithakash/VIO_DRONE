#!/usr/bin/env bash
# DEMO without a camera: full drone_1.5.2 autonomy (mapping, planners, dynamic-obstacle avoidance) + a SYNTHETIC room (7.5 x 5 m, 0.6 m pillar at (2.2,0)) and a
# simulated drone, shown in RViz. Click "2D Goal Pose" in RViz -> the drone flies there. Nothing here touches the VIO or hardware.
#   tests/demo_rviz.sh          start      tests/demo_rviz.sh down     stop (only what this script started)
#   PERSON=1 tests/demo_rviz.sh   also a person who walks across the room every ~40 s (to watch dynamic-obstacle avoidance)
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; cd "$ROOT"; mkdir -p run; P=run/demo.pids
demo_sids() { { [ -s "$P" ] && awk '{print $2}' "$P"; ps -eo sid,args | awk '/cfg_demo|synthetic_rig.py --seconds 100000000|rviz2 -d .*drone152.rviz/ && !/awk/ {print $1}'; } | sort -un; }
stop() { local s; for s in $(demo_sids); do kill -INT -- "-$s" 2>/dev/null; done; sleep 3; for s in $(demo_sids); do kill -KILL -- "-$s" 2>/dev/null; done; : > "$P"; }
[ "${1:-}" = down ] && { stop; echo "[demo] stopped"; exit 0; }
[ -n "$(demo_sids)" ] && { echo "[demo] already running; use: $0 down"; exit 1; }
set +u; source /opt/ros/jazzy/setup.bash; source "${VIO_WS:-$HOME/vio_test/ws}/install/setup.bash"; source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" DISPLAY="${DISPLAY:-:0}"
rm -rf run/cfg_demo; cp -r config run/cfg_demo; export DRONE_THREE_CONFIG_DIR="$ROOT/run/cfg_demo"
sed -i -E "s/^( *(color|depth)_fps:) *30.0/\1 10.0/" run/cfg_demo/front_camera.yaml          # the synthetic camera renders ~10-15 Hz
run() { local n=$1; shift; setsid nohup bash -c 'echo $$ > "$0"; exec "$@"' "run/demo_$n.pid" "$@" > "run/demo_$n.out" 2>&1 < /dev/null & for _ in $(seq 20); do [ -s "run/demo_$n.pid" ] && break; sleep 0.1; done; echo "$n $(cat run/demo_$n.pid)" >> "$P"; }
run nav ros2 launch drone152_bringup nav.launch.py config_dir:="$DRONE_THREE_CONFIG_DIR" px4:=false
sleep 6
PERS="--no-person"; [ "${PERSON:-0}" = 1 ] && PERS="--person-start 30 --person-x 4.0"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
run rig taskset -c "${RIG_CPUS:-14,15}" python3 tests/synthetic_rig.py --seconds 100000000 --goal-after 100000000 --log-every 100000000 --ground $PERS
run rviz rviz2 -d "$ROOT/rviz/drone152.rviz"
echo "[demo] running (ROS_DOMAIN_ID=$ROS_DOMAIN_ID). In RViz click '2D Goal Pose' and click/drag on the map. Stop: $0 down"
