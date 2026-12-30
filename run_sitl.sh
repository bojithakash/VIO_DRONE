#!/usr/bin/env bash
# PX4 SITL + Gazebo + the UNCHANGED vio_test VIO + the vision bridge + the drone_1.5.2 autonomy stack.  Same chain as the real drone:
#   Gazebo cameras/IMU -> (RealSense-style topics) -> vio_test VIO -> /vio/odometry -> vision_bridge_node -> PX4 EKF2 (vision only)
#   -> px4_bridge / mission_manager / planners -> PX4 offboard setpoints -> Gazebo motors.
# Only the sensor source (Gazebo instead of the D435i driver) and the clock (sim time) differ from the real drone.
#   ./run_sitl.sh busy_warehouse   hardest world: 16 moving obstacles (sitl/make_dynamic_world.py)
#   ./run_sitl.sh [up] [world]      start (default world round_tunnel_1m; a Gazebo SDF world from sitl/simulation/worlds)
#   ./run_sitl.sh down              stop exactly what 'up' started
#   ./run_sitl.sh status            VIO / PX4 / bridge state
# Env: GUI=0 (no Gazebo window = faster; default: the window opens)  RVIZ=0 (no RViz)  KICK=1 (simulated lift to start OpenVINS; default only with SIM_ZUPT=0)
#      SIM_ZUPT=0 (vio_test's config exactly; default 1 = temporary copy with zupt_only_at_beginning: true, else the VIO pose can freeze in hover while the drone drifts into a wall)
#      GZ_PARTITION ROS_DOMAIN_ID PX4_INSTANCE (isolation; default 'drone_three_sim' / 42 / 0)
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; S="$ROOT/sitl"; R="$S/run"; mkdir -p "$R"
CMD="${1:-up}"; [[ "$CMD" == up || "$CMD" == down || "$CMD" == status ]] || { WORLD="$CMD"; CMD=up; }; WORLD="${WORLD:-${2:-round_tunnel_1m}}"
export GZ_PARTITION="${GZ_PARTITION:-drone_three_sim}" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" PX4_INSTANCE="${PX4_INSTANCE:-0}" DISPLAY="${DISPLAY:-:0}"
VIO_WS="$ROOT/vio_test/ws"; [ -d "$VIO_WS/src" ] || VIO_WS="$HOME/vio_test/ws"
export PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1        # as run_sim.sh does for its rig: else every numpy node starts 16 math threads that fight with Gazebo for the cores
set +u; source /opt/ros/jazzy/setup.bash; source "$VIO_WS/install/setup.bash" 2>/dev/null; source "$ROOT/install/setup.bash" 2>/dev/null

bg() { local name="$1"; shift; setsid bash -c 'echo $$ > "'"$R/p_$name.pid"'"; exec "$@"' _ "$@" > "$R/p_$name.out" 2>&1 < /dev/null & }
alive() { [ -s "$R/p_$1.pid" ] && kill -0 -- "-$(cat "$R/p_$1.pid")" 2>/dev/null; }
NAMES="rviz mapviz nav vb vio adapt bridge"

down() {
  for n in $NAMES; do [ -s "$R/p_$n.pid" ] && { kill -INT -- "-$(cat "$R/p_$n.pid")" 2>/dev/null; }; done; sleep 2
  for n in $NAMES; do [ -s "$R/p_$n.pid" ] && { kill -KILL -- "-$(cat "$R/p_$n.pid")" 2>/dev/null; rm -f "$R/p_$n.pid"; }; done
  "$S/scripts/stop_simulation.sh"
  [ -s "$R/p_sim.pid" ] && { kill -KILL -- "-$(cat "$R/p_sim.pid")" 2>/dev/null; rm -f "$R/p_sim.pid"; }        # the launcher itself (it slept on after every "down")
}
case "$CMD" in
down) down; exit 0;;
status)
  for n in $NAMES; do printf "%-8s %s\n" "$n" "$(alive $n && echo running || echo stopped)"; done
  timeout 8 python3 "$S/vio_watch.py" 2 2>/dev/null | tail -1
  echo -n "vision bridge: "; timeout 5 ros2 topic echo --once /vision_bridge/status --field data 2>/dev/null | head -1
  echo -n "px4_bridge   : "; timeout 5 ros2 topic echo --once /px4_bridge/status --field local_position_valid 2>/dev/null | head -1
  exit 0;;
esac

ros2 pkg prefix vio_bringup >/dev/null 2>&1 || { echo "vio_test is not built (build it as in its README)"; exit 1; }
for n in $NAMES sim; do alive $n || rm -f "$R/p_$n.pid"; done                       # leftovers of a reboot / crash: never signal a recycled pid
alive bridge && { echo "already running: ./run_sitl.sh down first"; exit 1; }
python3 "$S/make_raw_model.py" || exit 1        # Gazebo drone = config/drone_model.sdf + PX4 in the middle + front D435i 10 deg down (px4_link/mount.yaml)
echo "[1/6] Gazebo + PX4 SITL + XRCE agent  (world $WORLD, partition $GZ_PARTITION, ROS domain $ROS_DOMAIN_ID, PX4 instance $PX4_INSTANCE)"
( cd "$S" && HEADLESS="$([ "${GUI:-1}" = 1 ] || echo 1)" ROS_BRIDGE=0 FRAME=drone_raw_iteration SPAWN_Z=0.085 RUN_SECONDS=100000 setsid nohup bash -c 'echo $$ > "$0"; exec scripts/run_simulation.sh "$1"' "$R/p_sim.pid" "$WORLD" > "$R/p_sim.out" 2>&1 < /dev/null & )
for i in $(seq 90); do gz topic -l 2>/dev/null | grep -q "/camera.*infra1\|/ground_truth\|/clock" && break; sleep 1; done
[ "$i" = 90 ] && { echo "Gazebo did not come up (see $R/p_sim.out)"; down; exit 1; }
echo "[2/6] Gazebo -> ROS bridge + RealSense-style camera adapter (sim time)"
bg bridge ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$S/gz_bridge.yaml"
bg adapt python3 "$S/sim_camera_adapter.py" --ros-args -p use_sim_time:=true
echo "[3/6] vio_test VIO, unchanged$([ "${SIM_ZUPT:-1}" = 1 ] && echo ' (simulation only: temporary config copy, zero-velocity update only before take-off)')"
VCFG=""; if [ "${SIM_ZUPT:-1}" = 1 ]; then         # SIMULATION ONLY, made again at every start: a COPY of vio_test's config with one line changed. With the original, the zero-velocity update can latch on in hover: VIO says 'standing still' while the drone drifts away (seen: 3.7 m, into the wall)
  rm -rf "$R/vio_cfg_zupt"; cp -r "$(ros2 pkg prefix vio_bringup)/share/vio_bringup/config/d435i" "$R/vio_cfg_zupt"; sed -i 's/^zupt_only_at_beginning: false/zupt_only_at_beginning: true/' "$R/vio_cfg_zupt/estimator_config.yaml"; VCFG="config_dir:=$R/vio_cfg_zupt"; fi
bg vio ros2 launch "$S/vio_sim.launch.py" $VCFG
echo "[4/6] vision bridge -> PX4 (NED vision pose + velocity)"
VB="$ROOT/install/px4_link_cpp/lib/px4_link_cpp/vision_bridge"      # C++; not built or VISION_BRIDGE=python -> the Python version
if [ -x "$VB" ] && [ "${VISION_BRIDGE:-}" != python ]; then bg vb "$VB" --ros-args -p use_sim_time:=true -p mount_file:="$ROOT/px4_link/mount.yaml"
else bg vb python3 "$ROOT/px4_link/px4_vision_bridge.py" --ros-args -p use_sim_time:=true; fi
echo "[5/6] drone_1.5.2 autonomy (px4_bridge, mission_manager, planners, ekf_origin)"
export DRONE_MODEL_DZ=0        # RViz body: base_link is the drone centre = the origin of the SDF
bg nav ros2 launch "$S/nav_sitl.launch.py" config_dir:="$ROOT/config"
[ "${SIM_ZUPT:-1}" = 1 ] && KICK="${KICK:-0}"        # VIO starts by itself while parked; the lift would end its ground hold (no features on the floor -> it slides, seen: 1 m in height)
if [ "${KICK:-1}" = 1 ]; then
  echo "[6/6] simulated lift to start OpenVINS initialisation (on the real drone: pick it up and move it)"
  sleep 12; python3 "$S/vio_kick.py" "$WORLD" drone_three 14.715 2>&1 | tail -1
fi
python3 "$S/vio_steady.py" 8 60        # do not say "up" before VIO is tracking steadily
[ "${RVIZ:-1}" = 1 ] && bg rviz rviz2 -d "$ROOT/rviz/drone152.rviz" --ros-args -p use_sim_time:=true
echo "up. Set a 2D Goal Pose in RViz: the drone arms, takes off to 1 m and flies there.  ./run_sitl.sh status | down"
