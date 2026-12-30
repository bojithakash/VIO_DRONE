#!/usr/bin/env bash
# Resource measurement of the full stack: REAL OpenVINS + vio_guard replayed from the recorded bag (own ROS domain 87, so it cannot disturb a running sim) + the autonomy
# stack of the sim that is ALREADY running (./run_sim.sh, domain 0). Writes run/measure.json. usage: tests/measure_stack.sh [idle_s=45] [fly_s=60]
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; cd "$ROOT"
IDLE="${1:-45}"; FLY="${2:-60}"; BAG="${BAG:-$([ -d "$ROOT/vio_test/bags/motion2" ] && echo "$ROOT/vio_test/bags/motion2" || echo "$HOME/vio_test/bags/motion2")}"
set +u; source /opt/ros/jazzy/setup.bash; VIO_WS="${VIO_WS:-$([ -d "$ROOT/vio_test/ws/src" ] && echo "$ROOT/vio_test/ws" || echo "$HOME/vio_test/ws")}"; source "$VIO_WS/install/setup.bash"; source install/setup.bash
GOAL="3.6,-1.2"
export ROS_DOMAIN_ID=88; rm -rf run/cfg_meas; cp -r config run/cfg_meas; export DRONE_THREE_CONFIG_DIR="$ROOT/run/cfg_meas"
sed -i -E "s/^( *(color|depth)_fps:) *30.0/\1 10.0/" run/cfg_meas/front_camera.yaml
setsid bash -c 'echo $$ > run/meas_nav.pid; exec ros2 launch drone152_bringup nav.launch.py config_dir:="$DRONE_THREE_CONFIG_DIR" px4:=false' > run/meas_nav.out 2>&1 < /dev/null &
setsid bash -c 'echo $$ > run/meas_hf.pid; exec ros2 run drone152_bringup hflow_monitor_node' > run/meas_hf.out 2>&1 < /dev/null &
sleep 6
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 setsid bash -c 'echo $$ > run/meas_rig.pid; exec taskset -c ${RIG_CPUS:-14,15} python3 tests/synthetic_rig.py --seconds 100000001 --goal-after 100000001 --log-every 100000001 --ground --no-person' > run/meas_rig.out 2>&1 < /dev/null &
export ROS_DOMAIN_ID=87
setsid bash -c 'echo $$ > run/meas_vio.pid; exec ros2 launch '"$ROOT"'/tests/vio_replay.launch.py mapping:=false' > run/meas_vio.out 2>&1 < /dev/null &
sleep 8
setsid bash -c 'echo $$ > run/meas_bag.pid; exec ros2 bag play '"$BAG"' --topics /camera/camera/infra1/image_rect_raw /camera/camera/infra2/image_rect_raw /camera/camera/infra1/camera_info /camera/camera/infra2/camera_info /camera/camera/imu /tf_static' > run/meas_bag.out 2>&1 < /dev/null &
sleep 12     # estimator initialisation
trap 'for f in run/meas_bag.pid run/meas_vio.pid run/meas_rig.pid run/meas_hf.pid run/meas_nav.pid; do kill -INT -- -$(cat $f) 2>/dev/null; done; sleep 3; for f in run/meas_bag.pid run/meas_vio.pid run/meas_rig.pid run/meas_hf.pid run/meas_nav.pid; do kill -KILL -- -$(cat $f) 2>/dev/null; done' EXIT
python3 tests/measure_stack.py "$IDLE" "$FLY" "$GOAL" run/measure.json
