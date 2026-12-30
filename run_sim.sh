#!/usr/bin/env bash
# ONE-COMMAND SIMULATION of drone_1.5.2 (no camera, no Pixhawk): full autonomy (mapping, planners, dynamic-obstacle avoidance) + a SYNTHETIC room (7.5 x 5 m, 0.6 m pillar at (2.2,0)) and a
# simulated drone, shown in RViz. Click "2D Goal Pose" in RViz -> the drone flies there. Nothing here touches the VIO or hardware.
#   ./run_sim.sh           start everything      ./run_sim.sh down     stop (only what this script started)      ./run_sim.sh status
#   WORLD=round_tunnel_1m ./run_sim.sh (default) | WORLD=round_tunnel | WORLD=room   -> where the drone is spawned (Gazebo SDF worlds from ~/vio_drone_three, rendered as depth)
#   PERSON=1 WORLD=room ./run_sim.sh  also a person who walks across the built-in room (to watch dynamic-obstacle avoidance)
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; cd "$ROOT"; mkdir -p run; P=run/demo.pids
demo_sids() { { [ -s "$P" ] && awk '{print $2}' "$P"; ps -eo sid,args | awk '/cfg_demo|synthetic_rig.py --seconds 100000000|rviz2 -d .*drone152.rviz/ && !/awk/ {print $1}'; } | sort -un; }
stop() { local s; for s in $(demo_sids); do kill -INT -- "-$s" 2>/dev/null; done; sleep 3; for s in $(demo_sids); do kill -KILL -- "-$s" 2>/dev/null; done; : > "$P"; }
[ "${1:-}" = status ] && { [ -n "$(demo_sids)" ] && echo "[sim] running" || echo "[sim] not running"; exit 0; }
[ "${1:-}" = down ] && { stop; echo "[sim] stopped"; exit 0; }
[ -n "$(demo_sids)" ] && { echo "[sim] already running; use: ./run_sim.sh down"; exit 1; }
[ -f install/setup.bash ] || { echo "[sim] first run: building (gentle, ~10 min the first time)"; bash scripts/build.sh || exit 1; }
set +u; source /opt/ros/jazzy/setup.bash; VIO_WS="${VIO_WS:-$([ -d "$ROOT/vio_test/ws/src" ] && echo "$ROOT/vio_test/ws" || echo "$HOME/vio_test/ws")}"; source "$VIO_WS/install/setup.bash"; source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" DISPLAY="${DISPLAY:-:0}"
rm -rf run/cfg_demo; cp -r config run/cfg_demo; export DRONE_THREE_CONFIG_DIR="$ROOT/run/cfg_demo"
sed -i -E "s/^( *(color|depth)_fps:) *30.0/\1 10.0/" run/cfg_demo/front_camera.yaml          # the synthetic camera renders ~10-15 Hz
run() { local n=$1; shift; setsid nohup bash -c 'echo $$ > "$0"; exec "$@"' "run/demo_$n.pid" "$@" > "run/demo_$n.out" 2>&1 < /dev/null & for _ in $(seq 20); do [ -s "run/demo_$n.pid" ] && break; sleep 0.1; done; echo "$n $(cat run/demo_$n.pid)" >> "$P"; }
run nav ros2 launch drone152_bringup nav.launch.py config_dir:="$DRONE_THREE_CONFIG_DIR" px4:=false
sleep 6
PERS="--no-person"; [ "${PERSON:-0}" = 1 ] && PERS="--person-start 30 --person-x 4.0"
# WORLD: taper_tunnel (ROUND tunnel 1.5 -> 0.8 m, drone starts outside) | gap_test_wall (6 gates in a straight line, 1.5 -> 1.0 m) | zigzag_tunnel_1m (1.0 m wide box tunnel with 7 turns) | round_tunnel_1m (default, 1.0 m inner diameter - the 560 mm-frame variant) | round_tunnel | round_tunnel_1p1m | round_tunnel2 | any box-only SDF in ~/vio_drone_three/simulation/worlds | room (built-in room + pillar)
WORLD="${WORLD:-round_tunnel_1m}"; WORLD_ARGS=""
if [ "$WORLD" != room ]; then
  SPAWN="$(python3 - "$WORLD" <<'PYEOF'
import sys, yaml
try: w = yaml.safe_load(open("config/simulation.yaml")).get("worlds", {}).get(sys.argv[1], {}); print(*w.get("spawn", [0, 0, 0]))
except Exception: print("0 0 0")
PYEOF
)"
  [ -f "worlds/$WORLD.yaml" ] && python3 -c "import yaml;h=yaml.safe_load(open('worlds/$WORLD.yaml')).get('hint');print('[sim] '+h) if h else None"
  WORLD_ARGS="--world $WORLD --spawn $SPAWN"; PERS="--no-person"          # the scripted walker is for the built-in room only
fi
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
run rig taskset -c "${RIG_CPUS:-14,15}" python3 $ROOT/tests/synthetic_rig.py --seconds 100000000 --goal-after 100000000 --log-every 100000000 --ground $PERS $WORLD_ARGS
run hflow ros2 run drone152_bringup hflow_monitor_node        # simulated H-Flow (published by the rig as PX4 would): ros2 topic echo /hflow/status
run rviz rviz2 -d "$ROOT/rviz/drone152.rviz"
echo "[sim] running world=$WORLD (ROS_DOMAIN_ID=$ROS_DOMAIN_ID). In RViz click '2D Goal Pose' and click/drag on the map. Stop: ./run_sim.sh down"
