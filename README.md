# drone_1.5.2 — fast VIO + drone_three navigation (front D435i only)

The fast OpenVINS VIO from `~/vio_test` (**used unchanged**) feeding the navigation stack from `~/vio_drone_three`:
3D/2D mapping, global planner (2D A*), local planner (MPPI + speed governor + VOA), **dynamic-obstacle perception and avoidance**,
PX4 bridge and mission state machine.

* **Front D435i only.** The rear D435 is off by default; `REAR=1` starts it (untested, see §6).
* **Glass detection removed** (ML glass node and the ultrasonic glass node, plus the sonar stop guard). Depth-only mapping and MPPI avoid obstacles. Glass is not detected.
* **VIO untouched.** `~/vio_test` is only *sourced* as an underlay. Nothing in it was edited (checked by checksum, §7).

## 1. Layout

```
drone_1.5.2/
  run_drone.sh            one command: up | down | status           (env options in its header)
  scripts/build.sh        gentle colcon build (-j2, one worker, nice) with ~/vio_test/ws as underlay
  config/                 drone_three configs, edited for the VIO (see §4). run_drone.sh uses a run-time COPY (run/cfg)
  src/
    drone152_bringup/     NEW glue: vio_front.launch (wraps vio_test's launch), nav.launch, rear_camera.launch,
                          front_health_node, vio_adapter_node, goal_relay_node
    drone_three_{interfaces,camera,mapping,perception,planner,control,px4_bridge,mission_manager}   copied from vio_drone_three
    px4_msgs              vendored PX4 v1.17 messages (as in vio_drone_three)
  rviz/drone152.rviz      2D map + 3D map + path + local MPPI trajectory + moving objects + TF + VIO path
  tests/synthetic_rig.py  closed-loop test without a camera (§7)
  docs/reference_vio_drone_three/   the navigation / mapping / perception guides of the source project
```
Not carried over: `drone_three_glass_detection`, the Gazebo/PX4-SITL simulation, `drone_three_bringup` (sim nodes), `drone_three_description` (URDF).

## 2. Data flow

```
D435i ─ realsense2_camera_node ─┬ infra1/infra2/imu ─► OpenVINS ─► /ov_msckf/odomimu ─► vio_guard ─► /vio/odometry (400 Hz), /vio/status (JSON),
   (vio_test, unchanged)        │                                                        TF map→odom→base_link→camera_link→optical frames
                                └ depth 640x360 ─────────────────────────────┐
   front_health_node ◄── depth ──► /front_camera/health (CameraHealth)       │
   vio_adapter_node  ◄── /vio/status ──► /vio_adapter/status (VioStatus), /vio/tracking_quality
   mapping_node (depth + TF) ─► /mapping/voxel_grid, /map, /mapping/occupancy_3d, /mapping/global_map_3d, /mapping/front_scan
   perception_node (scans)   ─► /perception/dynamic_objects, /perception/collision_risk
   planner2d_node (A*, 1.0 m) ─► /navigation/global_path        local_planner_node (MPPI + governor + VOA) ─► /planner/local_trajectory
   mission_manager ─► /navigation/goal, /mission/flight_command         px4_bridge_node ─► /fmu/in/{offboard_control_mode,trajectory_setpoint,vehicle_command}
   px4_vio_bridge (vio_test, unchanged) ─► /fmu/in/vehicle_visual_odometry
```

## 3. Run

```bash
cd ~/drone_1.5.2 && scripts/build.sh          # once (px4_msgs is the slow part; the build is deliberately gentle)
./run_drone.sh                                # hand-carry mode: VIO + mapping + planners + RViz, no Pixhawk. Set goals with RViz '2D Goal Pose'
./run_drone.sh status ; ./run_drone.sh down
PX4=1 ./run_drone.sh                          # + XRCE agent + vio→PX4 + px4_bridge + mission manager  (bench with props OFF first, §5)
EXPLORE=1 ./run_drone.sh                      # + frontier explorer
```
Keep the drone level and still for ~2 s after start (OpenVINS static initialisation). `VIO_ARGS="fps:=60 track_hz:=30 ..."` passes arguments straight to the vio_test launch
(`vio_cpus:=4-6` pins OpenVINS on the Q6A; `NAV_CPUS=` pins the autonomy nodes).

**Hand-carry mode** (`PX4=0`) cannot arm or fly anything: `goal_relay_node` forwards the RViz goal as the mission manager would, so you can walk the drone around, watch the
2D/3D map grow, see the global path and the local trajectory bend around obstacles, and walk in front of the camera to see a moving object tracked and avoided.

## 4. What was changed relative to vio_drone_three (every difference)

| where | change | why |
|---|---|---|
| `config/drone_three.yaml` | `use_rear_camera: false` (`REAR=1` flips it in the run-time copy) | front camera only |
| `config/front_camera.yaml` | depth/depth_info topics → `/camera/camera/depth/...`; no IMU topic; `imu_required: false`; `sync_depth_stream: depth`; `require_pairs: false`; `glass_detection: false` | the VIO camera has no colour stream; its IMU is judged by `vio_guard` (decoding 400 Hz IMU in Python costs ~½ core) |
| `config/mapping.yaml` | `floor_z_m: -0.105`, `stride: 3` | VIO world z=0 is the take-off height of `base_link`, not the floor (§6); 640×360 depth with stride 3 ≈ the old 848×480 stride 4 density |
| `config/flight_controller.yaml` | `mission.require_vio: true`, `mission.vio_status_topic: /vio_adapter/status` | real VIO now exists: no VIO ⇒ no flight (as designed); `vio_guard`'s `/vio/status` is a JSON `String`, the mission manager wants a `VioStatus` |
| `config/navigation.yaml` | `local.require_vio_quality: true` | governor commands zero speed while VIO quality is unknown/lost |
| `drone_three_mission_manager/node.py` | VIO status topic read from config | see above |
| `drone_three_px4_bridge/bridge_node.py` | "sonar guard disabled" message: error → info | sonar is intentionally gone |
| removed | glass_node, sonar_glass_node, sonar stop guard (already disabled in config) | requested |
| unchanged | all planner / perception / mapping / control / mission logic and every tuning value | "same navigation, planner, obstacle and dynamic-obstacle avoidance" |

Passive leftovers: mapping/planner/mission still *subscribe* to `/perception/glass_*` and the governor still has a glass rule. Nothing publishes those topics, so they are inert.

## 5. Before the first flight (not done — no drone, no camera in the session that built this)

1. **Camera mount vs `base_link`.** `vio_guard`'s `base_link` is the D435i IMU frame with FLU axes, *not* the drone centre, and not corrected for the 10° camera tilt.
   `px4_vio_bridge` sends it to PX4 as the body frame. With a tilted camera, forward velocity leaks into vertical velocity (≈ sin 10° = 17 %). Mount the camera level, or start with
   `EKF2_EV_CTRL` = position + yaw only, until this is handled. Verify on the bench by moving the drone by hand and comparing PX4 local position with `/vio/odometry`.
2. **Link to the Pixhawk.** The navigation bridge speaks uXRCE-DDS (`/fmu/*`). The older real-drone setup used MAVLink on TELEM2; this needs `UXRCE_DDS_CFG` on the port and `MicroXRCEAgent`
   (aarch64 build on the Q6A; the x86 binary in `vio_drone_three/third_party/xrce_agent` is used as a fallback on this laptop). Check `listener vehicle_visual_odometry` in the PX4 shell.
3. **Height.** `floor_z_m = -0.105` is the measured base_link-to-floor height of the earlier build; measure yours (drone on the ground, `base_link` to floor) and edit `config/mapping.yaml`.
   Flight height 1.0 m is relative to the VIO origin (take-off point).
4. PX4 limits, `autostart_on_goal` (keep false), battery, geofence, failsafes: as in `vio_drone_three/docs`.

## 6. Rear camera (optional, off)

`REAR=1 ./run_drone.sh` starts the rear D435 (`REAR_SERIAL=…`) with its colour+depth health node, a static `base_link→rear_camera_link` computed from `camera_extrinsics.yaml`
(accounts for the VIO frame being the front camera, §5.1), and turns `use_rear_camera` on so the mapper and perception use `/rear_camera/*`. **Untested** (no rear camera was attached).
Rear depth needs USB 3 at 848×480 (the earlier build used a 480×270@15 fallback on USB 2: change `depth_module.*_profile` in `config/rear_camera.yaml`).

## 7. Verification done

See `docs/VERIFICATION.md` (unit tests, synthetic closed-loop runs, VIO-untouched checksum). **No flight and no live camera run were possible in the session that built this.**

## Demo without a camera (RViz, click a goal)
`./run_sim.sh` starts the autonomy stack + a synthetic room and a simulated drone + RViz. The drone sits on the ground; the first
**2D Goal Pose** makes it take off to 1.0 m and fly there. `./run_sim.sh down` stops it (`PERSON=1 ./run_sim.sh` adds a walking person). The drone body in RViz is a TEMPORARY 560 mm tip-to-tip
X-quad (`frame_marker_node`, sizes from `config/drone_three.yaml`); planner footprint radius is 0.28 m (`config/navigation.yaml`). Replace both with the SDF values.
