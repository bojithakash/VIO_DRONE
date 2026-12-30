#!/usr/bin/env bash
# drone_1.5.2 - ONE command: the fast vio_test VIO (unchanged) + drone_three mapping / planning / dynamic-obstacle avoidance. FRONT D435i ONLY.
#
#   ./run_drone.sh            start VIO + autonomy + RViz in HAND-CARRY mode (no Pixhawk): carry the drone, click '2D Goal Pose', watch path / avoidance
#   PX4=1 ./run_drone.sh      + XRCE agent + vio->PX4 vision bridge (NED) + px4_bridge + mission manager (flight). Props off until the bench checks in docs/README pass
#   ./run_drone.sh down       stop everything this script started
#   ./run_drone.sh status     what is running + VIO / mission state
#
# Environment:
#   REAR=1            also start the rear D435 (OFF by default; untested, see README)       REAR_SERIAL=830112070107
#   EXPLORE=1         also start the frontier explorer
#   NO_RVIZ=1         no RViz (RViz opens by default; DISPLAY defaults to :0)
#   VIO_ARGS="..."    extra vio_test launch args, e.g. "fps:=60 track_hz:=30 vio_cpus:=4-6 auto_exposure:=false"   (defaults = the validated vio_test values)
#   NAV_CPUS=4-7      taskset list for the autonomy nodes (Q6A budget); empty = no pinning
#   PX4=1 options:    PX4_LINK=serial|udp (default serial)  PX4_PORT=/dev/ttyHS1  PX4_BAUD=921600  XRCE_AGENT=/path/to/MicroXRCEAgent  AUTOSTART_ON_GOAL=true|false (default TRUE with PX4=1: a 2D Goal Pose click = arm + take off to 1 m + fly there)
#   VIO_WS=...   workspace holding the built VIO (underlay, never modified). Default: ./vio_test/ws if you pasted vio_test into this folder, else ~/vio_test/ws       NOCAM=1  skip the camera presence check
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; cd "$ROOT"
VIO_WS="${VIO_WS:-$([ -d "$ROOT/vio_test/ws/src" ] && echo "$ROOT/vio_test/ws" || echo "$HOME/vio_test/ws")}"; RUN=run; F=$RUN/pids; mkdir -p "$RUN"
export DISPLAY="${DISPLAY:-:0}"

stop() {
  [ -s "$F" ] && while read -r n p; do kill -INT -- "-$p" 2>/dev/null; done < "$F"; sleep 3
  [ -s "$F" ] && while read -r n p; do kill -TERM -- "-$p" 2>/dev/null; done < "$F"; sleep 1
  [ -s "$F" ] && while read -r n p; do kill -KILL -- "-$p" 2>/dev/null; done < "$F"; : > "$F"
  [ -x "$VIO_WS/src/vio_bringup/scripts/stop_vio.sh" ] && [ "${1:-}" = full ] && "$VIO_WS/src/vio_bringup/scripts/stop_vio.sh" >/dev/null 2>&1
}
envsrc() { set +u; source /opt/ros/jazzy/setup.bash; source "$VIO_WS/install/setup.bash"; source "$ROOT/install/setup.bash"; set -u; }
# each process runs in its OWN session; its pid (= session id, used by stop) is written by the session leader itself, so it is right whether or not setsid forks
start() { local n=$1; shift; [ -f "$RUN/$n.out" ] && mv -f "$RUN/$n.out" "$RUN/$n.out.prev"; rm -f "$RUN/$n.pid"
  setsid nohup bash -c 'echo $$ > "$0"; exec "$@"' "$RUN/$n.pid" "$@" > "$RUN/$n.out" 2>&1 < /dev/null &
  for _ in $(seq 20); do [ -s "$RUN/$n.pid" ] && break; sleep 0.1; done; echo "$n $(cat "$RUN/$n.pid" 2>/dev/null)" >> "$F"; }
alive() { grep -q "^$1 " "$F" 2>/dev/null && kill -0 "$(awk -v n="$1" '$1==n{print $2}' "$F")" 2>/dev/null; }
topic1() { timeout 6 ros2 topic echo --once "$@" 2>/dev/null; }

case "${1:-up}" in
down) stop full; echo "[drone] stopped"; exit 0;;
status)
  [ -s "$F" ] || { echo "[drone] nothing running"; exit 0; }
  envsrc
  while read -r n p; do kill -0 "$p" 2>/dev/null && s=running || s=DEAD; printf '  %-9s %-7s %s\n' "$n" "$s" "$RUN/$n.out"; done < "$F"
  echo "[drone] VIO:     $(topic1 /vio/status --field data)"
  echo "[drone] camera:  $(topic1 /front_camera/health | awk '/^state_name:/{n=$2} /^reason:/{sub(/^reason: */,"");r=$0} END{print n" "r}')"
  echo "[drone] mission: $(topic1 /mission/state | awk '/^state:/{print $2}')"
  exit 0;;
up) ;;
*) echo "usage: $0 [up|down|status]"; exit 2;;
esac

# ------------------------------------------------------------------ checks
stop full
[ -f install/setup.bash ] || { echo "[drone] not built: run scripts/build.sh first"; exit 2; }
[ -f "$VIO_WS/install/setup.bash" ] || { echo "[drone] VIO workspace not built: $VIO_WS/install (set VIO_WS=)"; exit 2; }
envsrc
if [ "${NOCAM:-0}" != 1 ]; then
  rs-enumerate-devices -s 2>/dev/null | grep -q "D435" || { echo "[drone] no RealSense D435i found (plug into a USB 3 port; NOCAM=1 skips this check)"; exit 1; }
fi
PX4="${PX4:-0}"; REAR="${REAR:-0}"
# run-time config copy: repo config/ is never edited by a run
rm -rf "$RUN/cfg"; cp -r config "$RUN/cfg"
[ "$REAR" = 1 ] && sed -i 's/use_rear_camera: false/use_rear_camera: true/' "$RUN/cfg/drone_three.yaml"
export DRONE_THREE_CONFIG_DIR="$ROOT/$RUN/cfg"
NAVPFX=""; [ -n "${NAV_CPUS:-}" ] && NAVPFX="taskset -c $NAV_CPUS"

# ------------------------------------------------------------------ launch
: > "$F"
echo "[drone] VIO=vio_test (unchanged)  front camera only  rear: $([ "$REAR" = 1 ] && echo ON || echo off)  PX4 link: $([ "$PX4" = 1 ] && echo ON || echo 'off (hand-carry mode)')"
# shellcheck disable=SC2086
if [ "$PX4" = 1 ] && case "${VISION_BRIDGE:-px4_link}" in px4_link|python) true;; *) false;; esac; then      # Pixhawk: base_link = level drone centre, camera 10 deg down (px4_link/mount.yaml), exactly as in SITL
  export DRONE_MODEL_DZ=0; start vio ros2 launch "$ROOT/px4_link/vio_front_px4.launch.py" ${VIO_ARGS:-}
else start vio ros2 launch drone152_bringup vio_front.launch.py ${VIO_ARGS:-}; fi
echo "[drone] waiting for the VIO camera + OpenVINS (keep the drone level and still ~2 s) ..."
for _ in $(seq 40); do sleep 1; alive vio || { echo "[drone] VIO launch died: $RUN/vio.out"; tail -8 "$RUN/vio.out"; stop; exit 1; }; grep -q "realsense\|RealSense\|Device" "$RUN/vio.out" 2>/dev/null && break; done
if [ "$REAR" = 1 ]; then start rear ros2 launch drone152_bringup rear_camera.launch.py config_dir:="$DRONE_THREE_CONFIG_DIR" serial:="${REAR_SERIAL:-830112070107}"; fi
# shellcheck disable=SC2086
CPPB="$ROOT/install/px4_link_cpp/lib/px4_link_cpp"      # C++ vision bridge + 100 Hz TF copy (built by scripts/build.sh); not built or FAST=0 -> the Python versions, as before
[ "${FAST:-1}" = 0 ] && export DRONE_FAST=0
if [ "${FAST:-1}" != 0 ] && [ -x "$CPPB/tf_relay" ] && [ -x "$CPPB/vision_bridge" ]; then NAVL=("$ROOT/px4_link/nav_fast.launch.py"); else NAVL=(drone152_bringup nav.launch.py); CPPB=""; [ "${FAST:-1}" = 0 ] || echo "[drone] px4_link_cpp is not built: using the slower Python bridge and full-rate TF (scripts/build.sh)"; fi
start nav $NAVPFX ros2 launch "${NAVL[@]}" config_dir:="$DRONE_THREE_CONFIG_DIR" px4:=$([ "$PX4" = 1 ] && echo true || echo false) \
  explore:=$([ "${EXPLORE:-0}" = 1 ] && echo true || echo false) autostart_on_goal:="${AUTOSTART_ON_GOAL:-$([ "$PX4" = 1 ] && echo true || echo false)}"
if [ "$PX4" = 1 ]; then
  AGENT="${XRCE_AGENT:-$(command -v MicroXRCEAgent || echo "$HOME/vio_drone_three/third_party/xrce_agent/bin/MicroXRCEAgent")}"
  [ -x "$AGENT" ] || { echo "[drone] MicroXRCEAgent not found (set XRCE_AGENT=)"; stop; exit 2; }
  export LD_LIBRARY_PATH="$(dirname "$AGENT")/../lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  if [ "${PX4_LINK:-serial}" = udp ]; then start agent "$AGENT" udp4 -p "${PX4_UDP_PORT:-8888}"
  else start agent "$AGENT" serial --dev "${PX4_PORT:-/dev/ttyHS1}" -b "${PX4_BAUD:-921600}"; fi
  # VIO -> PX4: drone_1.5.2's vision bridge (PX4 local frame NED / body FRD, POSE_FRAME_NED, wall-clock stamps the uXRCE time sync converts, EKF2 reset counter from the VIO epoch).
  # Default px4_link = that bridge + the 10 deg camera mount, in C++ (px4_link/cpp; same as in SITL). VISION_BRIDGE=python: the same in Python (px4_vision_bridge.py). VISION_BRIDGE=drone152 is the bridge alone (only right for a LEVEL camera).
  # VISION_BRIDGE=vio_test runs vio_test's own px4_vio_bridge instead (POSE_FRAME_FRD, relative yaw); either one, never both.
  if [ "${VISION_BRIDGE:-drone152}" = vio_test ]; then start px4vio ros2 run px4_vio_bridge px4_vio_bridge
  elif [ "${VISION_BRIDGE:-px4_link}" = drone152 ]; then start px4vio ros2 run drone152_bringup vision_bridge_node
  elif [ -n "$CPPB" ] && [ "${VISION_BRIDGE:-px4_link}" != python ]; then start px4vio "$CPPB/vision_bridge" --ros-args -p mount_file:="$ROOT/px4_link/mount.yaml"
  else start px4vio python3 "$ROOT/px4_link/px4_vision_bridge.py"; fi
fi
[ "${NO_RVIZ:-0}" != 1 ] && start rviz rviz2 -d "$ROOT/rviz/drone152.rviz"

# ------------------------------------------------------------------ verify
sleep 8
for n in vio nav; do alive $n || { echo "[drone] '$n' died: $RUN/$n.out"; tail -8 "$RUN/$n.out"; stop; exit 1; }; done
echo "[drone] VIO:    $(topic1 /vio/status --field data | cut -c1-150)"
echo "[drone] camera: $(topic1 /front_camera/health | awk '/^state_name:/{n=$2} /^reason:/{sub(/^reason: */,"");r=$0} END{print n" "r}')"
echo "[drone] logs: $RUN/*.out   status: ./run_drone.sh status   stop: ./run_drone.sh down"
[ "$PX4" = 1 ] && echo "[drone] H-Flow (bottom optical flow) is used by the PIXHAWK EKF2: load config/px4_hflow.params in QGC once; status here: ros2 topic echo /hflow/status"
[ "$PX4" = 1 ] && echo "[drone] !! PX4 mode: a 2D Goal Pose click now ARMS and TAKES OFF to 1 m, then flies to the pose (AUTOSTART_ON_GOAL=false to disable). Keep clear of the props; pre-flight checks still run first."
[ "$PX4" = 1 ] && echo "[drone] PX4 mode: mission waits in PRE_FLIGHT_CHECK until /mission/start (ros2 service call /mission/start std_srvs/srv/Trigger) or an RViz goal with AUTOSTART_ON_GOAL=true"
[ "$PX4" != 1 ] && echo "[drone] hand-carry mode: set a goal with RViz '2D Goal Pose' - the planners show the path and avoidance; nothing can arm or fly"
exit 0
