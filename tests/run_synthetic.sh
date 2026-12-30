#!/usr/bin/env bash
# Closed-loop synthetic test of the whole drone_1.5.2 autonomy wiring (no camera, no Pixhawk). Starts nav.launch.py (hand-carry mode) + tests/synthetic_rig.py,
# prints the rig's RESULT line, stops only what it started.   usage: tests/run_synthetic.sh [rig args...]     e.g. --goal 5 0 --seconds 120 --person-start 45
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; cd "$ROOT"; mkdir -p run
set +u; source /opt/ros/jazzy/setup.bash; source "${VIO_WS:-$HOME/vio_test/ws}/install/setup.bash"; source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-190}"; rm -rf run/cfg_test; cp -r config run/cfg_test; export DRONE_THREE_CONFIG_DIR="$ROOT/run/cfg_test"
sed -i -E "s/^( *(color|depth)_fps:) *30.0/\1 10.0/" run/cfg_test/front_camera.yaml   # the rig renders ~10-15 Hz, hardware runs 30 fps
setsid bash -c 'echo $$ > run/test_nav.pid; exec ros2 launch drone152_bringup nav.launch.py config_dir:="$DRONE_THREE_CONFIG_DIR" px4:=false' > run/test_nav.out 2>&1 < /dev/null &
sleep 6
trap 'kill -INT -- -$(cat run/test_nav.pid) 2>/dev/null; sleep 3; kill -KILL -- -$(cat run/test_nav.pid) 2>/dev/null' EXIT
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 taskset -c ${RIG_CPUS:-14,15} python3 tests/synthetic_rig.py "$@" 2>&1 | grep -E "RESULT|goal sent|Traceback|Error|^t="
