#!/usr/bin/env bash
# drone_three - Gazebo Harmonic + PX4 SITL + Micro XRCE-DDS Agent (SIMULATION ONLY).
#   scripts/run_simulation.sh [world]              world = empty_room | indoor_corridor | obstacle_course | two_rooms | war_zone | tunnel_50m (default empty_room)
#   HEADLESS=1 scripts/run_simulation.sh           no Gazebo GUI
#   RUN_SECONDS=60 ...                              stop by itself (for tests); otherwise Ctrl-C
# ROS side (bridge, TF, converters):  ros2 launch drone_three_bringup simulation.launch.py   (started automatically unless ROS_BRIDGE=0)
#
# PX4 is NOT modified: its built `etc` is overlaid (symlinks) plus our generated airframe, PX4 runs standalone and attaches to the
# model this script spawned (PX4_GZ_MODEL_NAME).
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORLD="${1:-${WORLD:-empty_room}}"
cfg() { python3 -c "import yaml,sys;c=yaml.safe_load(open('$ROOT/config/simulation.yaml'));print(eval(sys.argv[1]))" "$1"; }
PX4_DIR="${PX4_DIR:-$HOME/px4-sim/PX4-Autopilot}"
PX4_BUILD="$PX4_DIR/build/px4_sitl_default"
AUTOSTART="$(cfg "c['px4']['sys_autostart']")"
AIRFRAME="$(cfg "c['px4']['airframe_name']")"
if [ -n "${FRAME:-}" ]; then   # [USER 2026-12-16] alternative airframe from config/frames/$FRAME.yaml (scripts/generate_model.py $FRAME)
  AIRFRAME="$FRAME"; AUTOSTART="$(python3 -c "import yaml;print(yaml.safe_load(open('$ROOT/config/frames/$FRAME.yaml'))['sys_autostart'])")"
fi
MODEL_DIR="${FRAME:-drone_three_f450}"
INSTANCE="${PX4_INSTANCE:-$(cfg "c['isolation']['px4_instance']")}"
MODEL_NAME="$(cfg "c['isolation']['gz_model_instance_name']")"
export GZ_PARTITION="${GZ_PARTITION:-$(cfg "c['isolation']['gz_partition']")}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$(cfg "c['isolation']['ros_domain_id']")}"
read -r SX SY SYAW < <(cfg "' '.join(str(v) for v in c['worlds']['$WORLD']['spawn'])")
[ -n "${SPAWN:-}" ] && read -r SX SY SYAW <<< "$SPAWN"    # override: SPAWN="x y yaw_rad" (scenario tests)
SPAWN_Z="${SPAWN_Z:-$(python3 -c "import yaml;c=yaml.safe_load(open('$ROOT/config/drone_three.yaml'));print(c['components']['landing_leg']['size'][2]+0.01)")}"
XRCE_PORT=$((8888 + INSTANCE))
AGENT_DIR="$ROOT/third_party/xrce_agent"
RENDER_ENGINE="${RENDER_ENGINE:-ogre2}"
LOGDIR="${LOGDIR:-$ROOT/run/logs/$(date +%Y%m%d_%H%M%S)_$WORLD}"
mkdir -p "$LOGDIR"
# Wayland + Intel/NVIDIA hybrid: the GUI needs X11 + NVIDIA PRIME offload; the server renders cameras headless with EGL.
GUI_ENV=(QT_QPA_PLATFORM="${GZ_GUI_QT_PLATFORM:-xcb}")
ldconfig -p 2>/dev/null | grep -q libGLX_nvidia && GUI_ENV+=(__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia)      # only with an NVIDIA driver: on this AMD laptop they stop the window from opening

die() { echo "ERROR: $*" >&2; exit 1; }
[ -x "$PX4_BUILD/bin/px4" ] || die "PX4 SITL binary missing: $PX4_BUILD/bin/px4"
[ -x "$AGENT_DIR/bin/MicroXRCEAgent" ] || die "XRCE agent missing: $AGENT_DIR (see third_party/README.md)"
[ -f "$ROOT/simulation/worlds/$WORLD.sdf" ] || die "world not found: $ROOT/simulation/worlds/$WORLD.sdf (python3 scripts/generate_worlds.py)"
[ -f "$ROOT/simulation/models/$MODEL_DIR/model.sdf" ] || die "model missing (python3 scripts/generate_model.py)"
AF="$ROOT/simulation/px4/airframes/${AUTOSTART}_gz_${AIRFRAME}"
[ -f "$AF" ] || die "airframe missing: $AF (python3 scripts/generate_model.py)"
[ -n "$SX" ] || die "no spawn pose for world $WORLD in config/simulation.yaml"
for _ in $(seq 40); do ss -ulnp 2>/dev/null | grep -q ":$XRCE_PORT " || break; sleep 0.5; done   # a just-stopped agent may still hold the socket
ss -ulnp 2>/dev/null | grep -q ":$XRCE_PORT " && die "UDP $XRCE_PORT already in use: $(ss -ulnp 2>/dev/null | grep ":$XRCE_PORT " | head -1). Stop it (scripts/stop_simulation.sh) or use PX4_INSTANCE=<n>"

# ---- PX4 etc overlay: symlinks to the built tree + our airframe (rebuilt each start) ----
OV="$ROOT/run/px4/etc"; rm -rf "$OV"; mkdir -p "$OV/init.d-posix/airframes"
for d in "$PX4_BUILD"/etc/*; do [ "$(basename "$d")" = init.d-posix ] || ln -s "$d" "$OV/"; done
for f in "$PX4_BUILD"/etc/init.d-posix/*; do [ "$(basename "$f")" = airframes ] || ln -s "$f" "$OV/init.d-posix/"; done
for f in "$PX4_BUILD"/etc/init.d-posix/airframes/*; do ln -s "$f" "$OV/init.d-posix/airframes/"; done
cp "$AF" "$OV/init.d-posix/airframes/"
ROOTFS="$ROOT/run/px4/rootfs$INSTANCE"; mkdir -p "$ROOTFS"; rm -f "$ROOTFS"/parameters*.bson   # reproducible start
rm -rf "$ROOTFS/etc"; ln -s "$OV" "$ROOTFS/etc"   # PX4 opens etc/init.d-posix/rcS relative to its working dir (-w $ROOTFS)

export GZ_SIM_RESOURCE_PATH="$ROOT/simulation/models:$ROOT/simulation/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PX4_BUILD/src/modules/simulation/gz_plugins${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_SERVER_CONFIG_PATH="$PX4_DIR/src/modules/simulation/gz_bridge/server.config"

PIDS=()
PIDFILE="$ROOT/run/sim.pids"; : > "$PIDFILE"
reg() { PIDS+=($1); echo "$1" >> "$PIDFILE"; }
cleanup() {
  trap - EXIT INT TERM
  # every component runs in its own session (setsid), so signal the whole process group (gz is a wrapper around the real server)
  for ((i=${#PIDS[@]}-1; i>=0; i--)); do kill -INT -- "-${PIDS[$i]}" 2>/dev/null; done
  for _ in $(seq 12); do alive=0; for p in "${PIDS[@]}"; do kill -0 -- "-$p" 2>/dev/null && alive=1; done; [ "$alive" = 0 ] && break; sleep 1; done
  for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
  # only remove the shared pid file if it is still OURS (an older run shutting down late must not delete a newer run's file)
  [ "$(head -1 "$PIDFILE" 2>/dev/null)" = "${PIDS[0]:-x}" ] && rm -f "$PIDFILE"
  wait 2>/dev/null; echo "[sim] stopped. logs: $LOGDIR"
}
trap cleanup EXIT INT TERM

gz topic -l 2>/dev/null | grep -q "^/world/.*/clock" && die "a Gazebo world already runs in GZ_PARTITION=$GZ_PARTITION"

echo "[sim] Gazebo server: world=$WORLD partition=$GZ_PARTITION ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
mkdir -p "$ROOT/run/world"; WSDF="$ROOT/run/world/$WORLD.sdf"       # run-time copy with a 1/390 s step: 4 ms allows only a 250 Hz IMU (vio_test: 400 Hz), and 13 steps are exactly 1/30 s - OpenVINS skips frames closer than 1/track_hz, so 32.5 ms frames were tracked at 16 Hz
# shadows off in the copy: rendering limits the speed on this laptop GPU. RTF target 1.4: Gazebo paces each step alone and never makes up for slow camera frames, so a target of 1.0 gives 0.9; 1.4 gives ~1.0
sed -E "s#<max_step_size>[^<]*<#<max_step_size>${STEP:-0.002564103}<#; s#<real_time_update_rate>[^<]*<#<real_time_update_rate>390<#; s#<real_time_factor>[^<]*<#<real_time_factor>${RTF_TARGET:-1.4}<#; s#<cast_shadows>true<#<cast_shadows>false<#; s#<shadows>true<#<shadows>false<#" "$ROOT/simulation/worlds/$WORLD.sdf" > "$WSDF"
if [ -z "${HEADLESS:-}" ]; then   # Gazebo window: in the run-time copy draw ceilings as a one-sided sheet (seen from below, not from above), else the window shows only the roof. Still solid.
  python3 - "$WSDF" <<'PY'
import re, sys
s = open(sys.argv[1]).read()
def sheet(m):
    a, x, y, z = m.group(1), m.group(3), m.group(4), float(m.group(5))
    return a + '<visual name="v"><pose>0 0 %.3f 0 0 0</pose><geometry><plane><normal>0 0 -1</normal><size>%s %s</size></plane></geometry>' % (-z / 2, x, y)
s, n = re.subn(r'(<model name="(ceiling|sky_cover|roof)_\d+">(?:(?!</model>|<visual).)*)<visual name="v"><geometry><box><size>(\S+) (\S+) (\S+)</size></box></geometry>', sheet, s)
open(sys.argv[1], 'w').write(s); print('[sim] %d ceiling part(s) see-through from above' % n)
PY
fi
setsid gz sim -s -r -v 2 --headless-rendering --render-engine "$RENDER_ENGINE" "$WSDF" > "$LOGDIR/gz_server.log" 2>&1 &
reg $!
for _ in $(seq 40); do gz topic -l 2>/dev/null | grep -q "/world/$WORLD/clock" && break; sleep 1; done
gz topic -l 2>/dev/null | grep -q "/world/$WORLD/clock" || die "Gazebo world did not start (see $LOGDIR/gz_server.log)"

gz service -s "/world/$WORLD/create" --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 20000 \
  --req "sdf_filename: \"model://$MODEL_DIR\", name: \"$MODEL_NAME\", pose: {position: {x: $SX, y: $SY, z: $SPAWN_Z}, orientation: {x: 0, y: 0, z: $(python3 -c "import math;print(math.sin($SYAW/2))"), w: $(python3 -c "import math;print(math.cos($SYAW/2))")}}" \
  > "$LOGDIR/spawn.log" 2>&1
grep -q "data: true" "$LOGDIR/spawn.log" || die "spawn request failed (see $LOGDIR/spawn.log)"
sleep 3
gz model --list 2>/dev/null | grep -q "$MODEL_NAME" || die "model did not load into Gazebo (see $LOGDIR/gz_server.log)"
echo "[sim] spawned $MODEL_NAME at ($SX,$SY,$SPAWN_Z) yaw $SYAW"

if [ -z "${HEADLESS:-}" ]; then
  setsid env "${GUI_ENV[@]}" gz sim -g --render-engine "$RENDER_ENGINE" > "$LOGDIR/gz_gui.log" 2>&1 &
  reg $!
fi

echo "[sim] XRCE agent udp4 :$XRCE_PORT"
LD_LIBRARY_PATH="$AGENT_DIR/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" setsid "$AGENT_DIR/bin/MicroXRCEAgent" udp4 -p "$XRCE_PORT" > "$LOGDIR/xrce_agent.log" 2>&1 &
reg $!

echo "[sim] PX4 SITL instance $INSTANCE airframe $AUTOSTART"
PX4_GZ_STANDALONE=1 PX4_GZ_WORLD="$WORLD" PX4_GZ_MODEL_NAME="$MODEL_NAME" PX4_SYS_AUTOSTART="$AUTOSTART" \
PX4_SIM_MODEL="gz_$AIRFRAME" PX4_UXRCE_DDS_PORT="$XRCE_PORT" PX4_UXRCE_DDS_NS="" \
setsid bash -c 'cd "$1" && exec "$2" -d -i "$3" -w "$1" "$4"' _ "$ROOTFS" "$PX4_BUILD/bin/px4" "$INSTANCE" "$OV" > "$LOGDIR/px4.log" 2>&1 &
reg $!

if [ "${ROS_BRIDGE:-1}" = 1 ] && [ -f "$ROOT/install/setup.bash" ]; then
  setsid bash -c 'source /opt/ros/jazzy/setup.bash; source "$1/install/setup.bash"; exec ros2 launch drone_three_bringup simulation.launch.py world:="$2" use_sim_time:=true' _ "$ROOT" "$WORLD" > "$LOGDIR/ros_bridge.log" 2>&1 &
  reg $!
fi
echo "[sim] running (logs: $LOGDIR). Ctrl-C to stop."
if [ -n "${RUN_SECONDS:-}" ]; then sleep "$RUN_SECONDS"; else wait "${PIDS[-1]}"; fi
