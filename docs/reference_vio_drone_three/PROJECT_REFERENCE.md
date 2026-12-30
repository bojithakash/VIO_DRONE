# drone_three – Project Reference (code-level map)

Generated 2026-11-24 from a read of the workspace at `~/vio_drone_three` (config, launch files, scripts, node sources, docs, run logs).
Purpose: one place to find *what exists, how it fits together, how to run it, and what is still missing*.
It complements the per-topic guides in `docs/` – and **corrects them where they have gone stale** (see section 11).

Legend used in the configs: `[SPEC]` user spec, `[VENDOR]` datasheet, `[ASSUMED]` placeholder not yet measured, `[SIM]` simulator approximation, `[USER date]` tuned on user request.

---------------------------------------------------------------------------------------------------

## 1. What this project is

An autonomous, GPS-denied, indoor quadcopter stack (F450-style, 520 mm motor diagonal):

- **Flight controller:** Pixhawk 6X running **PX4 v1.17.0** (keeps attitude/rate control and all flight-critical failsafes).
- **Companion computer:** **Radxa Dragon Q6A** (12 GB, aarch64, no CUDA) runs all autonomy under **ROS 2 Jazzy**.
- **Sensors:** front RealSense **D435i** (IMU, pitched 10° down, used for VIO), rear **D435** (no IMU, faces backward), downward ToF.
- **Software goal:** VIO → 3D voxel map + 2D map → dynamic-object tracking + glass avoidance → global + local (MPPI) planning → PX4 offboard control, supervised by an explicit mission state machine.
- **Simulation:** Gazebo Harmonic + PX4 SITL + Micro XRCE-DDS agent. **Almost everything has been validated only in simulation**; no real-drone flight has happened.

Everything that has not been measured is labelled `[ASSUMED]`; the roadmap rule is "never mark a level done on the strength of code existing".

---------------------------------------------------------------------------------------------------

## 2. Quick start

| I want to… | Command (run from `~/vio_drone_three`) |
|---|---|
| Build the workspace | `scripts/build.sh` (colcon; sources ROS Jazzy). Needed before anything else – `install/setup.bash` must exist |
| **Whole sim stack, one command** | `./run_allfather.sh [world]` – default world `obstacle_course`; takes ~1.5 min, waits for real-time factor ≥ 0.9 |
| Stop it | `./run_allfather.sh down` (kills only recorded process groups in `run/l11.sids`; never pattern-kills) |
| Check state | `./run_allfather.sh status` (recorded stack, sim RTF, mission state) |
| Fly | In RViz use **2D Goal Pose**. First goal arms + takes off (`autostart_on_goal` in SITL stack) |
| Autonomous exploration | `EXPLORE=1 ./run_allfather.sh` (frontier explorer; operator goals still win) |
| Real D435i → live 3D map (no drone) | `./run_realcam_map.sh` (`down` to stop, `calib` for IMU axis calibration) |
| Bare sim only (Gazebo+PX4+agent+bridge) | `scripts/run_simulation.sh [world]` (`HEADLESS=1`, `RUN_SECONDS=n`) / `scripts/stop_simulation.sh` |
| Camera hardware check | `scripts/check_cameras.sh` (exits 2 with no cameras), `scripts/diagnostics.sh` |

`run_allfather.sh` environment switches: `Q6A=0` (do not confine autonomy nodes to cpus 20-23 = Q6A proxy budget; default confined), `NO_RVIZ=1`, `GUI=1` (Gazebo GUI, slows sim), `EXPLORE=1`.
Worlds: `obstacle_course` (default), `two_rooms`, `indoor_corridor`, `empty_room`, `war_zone`, `tunnel_50m`.

ROS isolation: simulation uses **`ROS_DOMAIN_ID=42`**, `GZ_PARTITION=drone_three_sim`, XRCE UDP port 8888+instance. Real-camera mapping uses domain **77**.

Prerequisites outside this repo: ROS 2 Jazzy at `/opt/ros/jazzy`, PX4 v1.17.0 built for SITL at `~/px4-sim/PX4-Autopilot` (never modified; an `etc` overlay is generated into `run/px4/`), Gazebo Harmonic, `ros_gz_bridge`, `realsense2_camera` + `rs-enumerate-devices` (real-camera script only). `third_party/xrce_agent` holds **x86_64** binaries (run with `LD_LIBRARY_PATH=third_party/xrce_agent/lib`); the Q6A needs its own build.

---------------------------------------------------------------------------------------------------

## 3. Repository layout

```
vio_drone_three/
├── run_allfather.sh          one-command sim stack (wraps tests/navigation/explore_stack.sh)
├── run_realcam_map.sh        real D435i + RGB-D visual odometry + mapping + RViz
├── config/                   ALL parameters (single source of truth; see section 8)
│   ├── calibration/          camera calibration YAMLs (front/rear × sim/hw)
├── src/                      ROS 2 packages (section 4)
├── scripts/                  build, sim launch, generators, camera checks, realcam VO
├── simulation/               worlds (*.sdf), drone model (generated), PX4 airframe 22460, textures
├── rviz/                     drone_three_level11 / _explore / _realcam .rviz
├── tests/                    LIVE/offline evaluation tools + stack scripts (not unit tests; section 9)
├── docs/                     16 guides + this file
├── third_party/              open_vins (v2.7, patched), patches/, xrce_agent (x86_64)
├── build/ install/ log/      colcon output (ignored: COLCON_IGNORE)
└── run/                      runtime state: pid files, logs, saved maps, generated PX4 rootfs, *.bak config snapshots
```

`run/` contains `l11.sids` (recorded session ids for `down`), `l11_logs/*.out` (per-process logs: sim, cam, map, nav, bridge, mission, perc, ev, rviz), `logs/<date>_<world>/`, `maps/`, `realcam/`, and several `*.bak*` copies of configs from tuning sessions (`navigation.yaml.bak_fast`, `flight_controller.yaml.bak_fast`, `model.sdf.bak_30hz`, …) – safe to ignore, useful as "what did we change" history.

---------------------------------------------------------------------------------------------------

## 4. Packages (`src/`)

Pattern throughout: **algorithms are pure Python/numpy modules with no ROS import (unit-testable); a thin `*_node.py` wraps them.** Console entry points live in `scripts/` of each package and are installed by CMake (`ament_python_install_package`).

| Package | Built into `install/`? | Purpose | Key files |
|---|---|---|---|
| `drone_three_interfaces` | yes | Custom messages (list in 4.1) | `msg/*.msg` |
| `px4_msgs` | yes | Vendored from PX4 v1.17.0 (~190 msgs) | `msg/` |
| `drone_three_description` | yes | URDF/xacro, TF tree, mass/inertia model | `urdf/drone_three.urdf.xacro`, `urdf_tools.py`, `launch/description.launch.py` |
| `drone_three_bringup` | yes | Sim-side ROS nodes + sim launch | `simulation.launch.py`; nodes below |
| `drone_three_camera` | yes | Per-camera sync + health monitor, calibration validator, USB budget | `health.py` (state machine), `sync_node.py`, `calibration.py`, `usb_bandwidth.py`, `camera_{sim,hardware}.launch.py` |
| `drone_three_mapping` | yes | Bounded 3D voxel map, 2D grid, persistent global map | `voxel_map.py`, `cloud_ops.py`, `grid2d.py`, `global_map.py`, `mapping_node.py` |
| `drone_three_perception` | yes | Moving-object clustering + Kalman tracker + collision risk | `tracker.py`, `risk.py`, `perception_node.py` |
| `drone_three_glass_detection` | yes | Glass cues, tracker, view-cone "prohibited" layer | `cues.py`, `glass_tracker.py`, `cone_layer.py`, `glass_node.py` |
| `drone_three_planner` | yes | Global planners (2D A*, 3D A*/D* Lite, 3D RRT-Connect), local MPPI, speed governor, VOA, explorer | see 4.3 |
| `drone_three_control` | **no CMake/package target in install** (imported by bridge) | Setpoint generator + ENU↔NED alignment | `setpoints.py`, `align.py` |
| `drone_three_px4_bridge` | yes | Offboard heartbeat, arm/takeoff/land, watchdogs | `logic.py`, `bridge_node.py` |
| `drone_three_mission_manager` | yes | The mission FSM + ROS node | `fsm.py`, `node.py` |
| `drone_three_localization` | **no (no package.xml/CMake)** | ROS-VIO→PX4 frame/time/covariance conversion, EV gate | `frames.py`, `time_mapper.py`, `ev_gate.py` |
| `drone_three_vio` | **no (no package.xml/CMake)** | VIO tracking-quality monitor | `tracking.py` |

The last two are tested pure modules with **no node and no package wiring** – see section 10 (the VIO gap).

### 4.1 Custom messages (`drone_three_interfaces/msg`)
`CameraHealth`, `SyncedPair`, `VioStatus`, `MapStatus`, `VoxelGrid`, `Obstacle(Array)`, `DynamicObject(Array)`, `CollisionRisk`, `GlassDetection(Array)`, `PlanStatus`, `LocalTrajectory`, `FlightCommand`, `MissionState`, `Px4BridgeStatus`.

### 4.2 Bringup nodes (`drone_three_bringup`)
| Executable | Role |
|---|---|
| `tof_range_converter` | `/downward_tof/scan_raw` (LaserScan) → `/downward_tof/range` (Range) |
| `glass_depth_emulator` | **Simulator sensor model**: Gazebo depth sees glass as a wall; this node ray-casts known panels (from `glass_panels_<world>.yaml`) and turns glass pixels into NaN, mimicking a real D435i. Never seen by autonomy |
| `sim_pose_tf` | **SIM stand-in for VIO**: `/ground_truth/odometry` → TF `map→base_link`. Never on hardware |

### 4.3 Planner package nodes (`drone_three_planner`)
| Node | Role |
|---|---|
| `planner2d_node` (**default**, `global_planner_mode: 2d`) | Keeps persistent 2D map `/map_global`; A* at fixed 1.0 m height; goals may be in unexplored space |
| `global_planner_node` (`3d`) | Level 9 3D planner: A*/weighted A*/D* Lite over inflated voxel grid, unknown = blocked |
| `planner_rrt_node` (`rrt3d`) | RRT-Connect + two-level pruning over whole 3D explored area (method of ModalAI voxl-mapper, own implementation); climbs over/under obstacles |
| `local_planner_node` (always) | MPPI local trajectory + governor → `/planner/local_trajectory` |
| `voa_node` | 72-slice obstacle-distance scan from depth points (method of voxl-vision-hub VOA) → `/voa/obstacle_distance` and `/fmu/in/obstacle_distance` |
| `explorer2d_node` (`explore:=true`) | Frontier exploration on `/map_global`; publishes `/mission/goal`, `/planner/speed_limit`; saves map to `run/maps` |

Core algorithm modules: `grid.py` (planning grid, inflation, unknown handling), `search.py` (A*/D* Lite), `planner.py` (3D planner incl. smoothing + speed profile), `planner2d.py`, `rrt3d.py`, `local_mppi.py`, `governor.py`, `voa.py`, `field.py`, `profile.py`, `sim.py`.

---------------------------------------------------------------------------------------------------

## 5. Runtime architecture

### 5.1 Process graph (what `run_allfather.sh` brings up)
```
Gazebo server (headless) ── PX4 SITL ── MicroXRCEAgent ── ros_gz_bridge
         │                      │ /fmu/*  (uXRCE-DDS)
 [bringup] glass_depth_emulator, tof_converter, sim_pose_tf, robot_state_publisher
 [cam]     camera_sync_node ×2 (front, rear)       → /<cam>/health, /<cam>/sync/pair
 [map]     mapping_node                            → clouds, voxel_grid, /map, global_map_3d, scans
 [perc]    perception_node (moving objects)        → obstacles, dynamic_objects, collision_risk
 [glass]   glass_node (if enabled)                 → glass_detections, glass_prohibited
 [nav]     global planner + local_planner_node (+ voa_node)
 [bridge]  px4_bridge_node  ◄── /mission/flight_command, /planner/local_trajectory
 [mission] mission_manager_node
 [ev]      tests/flight_control/sim_ev_bridge.py   ground truth → /fmu/in/vehicle_visual_odometry (stand-in for VIO)
           tests/flight_control/set_ekf_origin.py  sets the EKF origin
 [rviz]    rviz/drone_three_explore.rviz
```
Each box is its own `setsid` session; the script records session ids so `down` can signal them precisely. `tests/navigation/q6a_budget.sh` pins autonomy processes to CPUs 20-23 (a rough 4-core proxy for the Q6A).

### 5.2 Frames
`map` (ENU, fixed) → `odom` → `base_link` (FLU); camera frames `front_camera_link` / `rear_camera_link` with REP-103 optical frames; `downward_tof_link`, `imu_link`, `sbc_link`. Extrinsics come only from `config/camera_extrinsics.yaml` (front pitched 10° down). PX4 uses NED/FRD; conversion lives in **one** place per direction: `drone_three_localization.frames` (VIO→PX4 odometry) and `drone_three_control.align` (setpoints, map↔PX4 local frame, fitted on the ground then **frozen**; residual > 0.5 m ⇒ hold).

### 5.3 Data flow (topics)
**Sensors / health**
- `/front_camera/*`, `/rear_camera/*` (color, depth, aligned depth, camera_info, front imu), `/downward_tof/range`
- `/<cam>/health` (CameraHealth, latched), `/<cam>/sync/pair`, `/diagnostics`

**Mapping** (`mapping_node`)
- `/mapping/{front,rear}_points`, `/mapping/combined_points`, `/mapping/occupancy_3d`, `/mapping/map_status`
- `/mapping/voxel_grid` (dense VoxelGrid for planners, 2 Hz), `/mapping/global_map_3d` (latched, persistent), `/mapping/{front,rear}_scan` (per-scan clouds for perception)
- `/map`, `/map_metadata` (2D band 0.6–1.4 m, 0.1 m cells); `/map_global` (planner2d, persistent whole-area)

**Perception**
- `/perception/obstacles`, `/dynamic_objects`, `/collision_risk`, `/dynamic_markers`, `/dynamic_predictions`
- `/perception/glass_detections`, `/glass_markers`, `/glass_confidence`, `/glass_prohibited` (latched cloud consumed by mapping + planners)

**Navigation**
- in: `/goal_pose` (RViz), `/mission/goal`, `/planner/speed_limit`
- `/navigation/goal` (mission manager → planners), `/navigation/global_path`, `/navigation/plan_status`, `/navigation/global_path_markers`
- `/planner/local_trajectory` (LocalTrajectory), `/planner/local_markers`, `/voa/obstacle_distance`
- `/exploration/frontiers`, `/exploration/status`

**Mission / PX4**
- `/mission/state` (MissionState), `/mission/flight_command` (FlightCommand), services `/mission/{start,…}` (Trigger)
- `/px4_bridge/status`
- PX4: out `/fmu/out/vehicle_status_v1`, `vehicle_local_position_v1`, `battery_status_v1`, `vehicle_land_detected`; in `/fmu/in/offboard_control_mode`, `trajectory_setpoint`, `vehicle_command`, `obstacle_distance`, `vehicle_visual_odometry` (PX4 v1.17 publishes **versioned `_v1`** topics – hence the explicit names in `flight_controller.yaml`).

### 5.4 Control chain (goal → motors)
```
RViz 2D Goal Pose ─► mission_manager ─► /navigation/goal
   planner2d (A*, 1.0 m fixed height) ─► /navigation/global_path
   local_planner (MPPI, 20 Hz, 25×0.08 s horizon, 512 samples) + governor + VOA ─► /planner/local_trajectory
   px4_bridge: setpoints.py samples the trajectory 0.10 s ahead, envelope-clamps, feed-forward 0.5×accel (jerk-limited)
       ─► /fmu/in/trajectory_setpoint + offboard heartbeat (20 Hz)  ─► PX4 (attitude/rate/motors)
```
PX4 keeps control if the companion dies: heartbeat loss ⇒ PX4 `COM_OF_LOSS_T` / `COM_OBL_RC_ACT`.

---------------------------------------------------------------------------------------------------

## 6. Key subsystems in detail

### 6.1 Camera health (`drone_three_camera.health`)
Per-camera state machine: `STARTING → OK / DEGRADED / STALE / LOST / RECOVERING`. Silence is never OK; never LOST→OK without RECOVERING; checks rate, drops, stamp validity, depth validity, RGB/depth pair skew and latency mismatch, optional IMU. Randomised property test over >5000 evaluations. Hardware launch refuses empty/duplicate serials and `use_sim_time:=true`.

### 6.2 Mapping (`drone_three_mapping`)
- **`voxel_map.py`** – custom bounded, scrolling log-odds map (OctoMap has no window/decay; nvblox needs CUDA). Window 12×12×4 m at 0.10 m centred on the drone (2.3 MB hard bound). States FREE / OCCUPIED / UNKNOWN; decay fades to UNKNOWN only. Hits needed: two (occupied_threshold 0.90). Own body volume is cleared from UNKNOWN only. A separate PROHIBITED (glass) layer.
- **Per camera independently:** stride-4 decimation, 0.28–6 m range, voxel filter + outlier removal, pose-age and TF checks (frames are skipped and counted, never integrated late), ≤15 Hz, health must be OK/DEGRADED.
- **`global_map.py`** – persistent ±20 m × 3.8 m store (per-run memory only; saving/loading disabled by `[USER 2026-11-11]`); moving tracks excluded; re-seeds the live window.
- **`grid2d.py`** – `/map` projected from 3D within a height band; `/map` is depth-only (glass is a separate safety layer).

### 6.3 Perception (`drone_three_perception`)
Cluster scan points (radius 0.25 m) whose voxels show *free-space-violation evidence*; constant-velocity Kalman tracker with confirmation (4 hits over ≥0.4 s), MOVING only if speed > 0.30 m/s with small velocity uncertainty; time-based track drop; plausibility filter (z, position std) added 2026-11-19 after a phantom track. `risk.py` predicts 3 s ahead with growing uncertainty → `CollisionRisk` levels (TTC and probability thresholds). Ego velocity estimated from pose history.

### 6.4 Glass (`drone_three_glass_detection`)
Geometric cues on depth holes with planar rim (`cues.py`), temporal tracker (`glass_tracker.py`), and a conservative **view-cone "prohibited" volume** (`cone_layer.py`) that is published to the map/planners. Status honestly stated in docs: prohibited set holds 99.9–100 % of visible glass in sim, **but nothing is ever confirmed as glass**; RGB classifier and frame-edge cue are disabled (weights 0) after failing held-out checks. Blocked volume is large. Complementary ultrasonic sensing recommended, unvalidated.

### 6.5 Local planner (`local_mppi.py`, `governor.py`)
Vectorised MPPI on a point-mass vehicle (accel-commanded; speed/accel/yaw-rate limits). Hard constraints: body clearance every step, predicted dynamic obstacles with growing uncertainty, **braking-distance invariant** (also refuses to stop into UNKNOWN). The published trajectory is always a re-simulated feasible rollout or a flagged full-brake. Governor caps speed for: obstacle, glass, VIO quality, stale camera, narrow passage, collision risk (cap falls instantly, rises ≤ `rise_rate`). Yaw policy `path` (nose along route, turn-while-flying). Many parameters were tuned 2026-11-10…19 to remove "hesitation" at 1 m gaps – the comments in `navigation.yaml` record each change and why.

### 6.6 PX4 bridge + control
`logic.py` decides effective mode + PX4 commands + watchdogs; `bridge_node.py` streams offboard heartbeat + setpoints at 20 Hz. Watchdogs: no `FlightCommand` for 1 s ⇒ brake-and-hold, 5 s ⇒ LAND; trajectory older than 0.3 s not followed; map-vs-PX4 residual > 0.5 m ⇒ hold; arm refused with a stated reason unless PX4 checks pass. `setpoints.py` modes IDLE/HOLD/TAKEOFF/FOLLOW/LAND/DISARM, with an envelope clamp (v 1.2 m/s, vz 1.0, a 1.5, yaw rate 1.5, setpoint lead ≤ 2.5 m, min hold z 0.7 m).

### 6.7 Mission FSM (`fsm.py`, `node.py`)
All transitions are in the `TRANSITIONS` table; `fire` raises `IllegalTransition` on anything unlisted.
```
BOOT → SENSOR_INITIALIZATION → VIO_INITIALIZATION → MAP_INITIALIZATION → PRE_FLIGHT_CHECK
     → ARM → TAKEOFF → AUTONOMOUS_NAVIGATION ⇄ {OBSTACLE_AVOIDANCE | COLLISION_RISK | GLASS_DETECTED}
     → GOAL_REACHED → LAND → DISARM → (reset) BOOT
 faults: VIO_FAILURE, CAMERA_FAILURE, OFFBOARD_LOSS, EMERGENCY_LANDING
```
Rules: any lost required input in the air ⇒ hover (4 s) then land; failure states exit only after `recovery_hold_s`; hazard states never loiter > 30 s; battery < 15 % ⇒ EMERGENCY_LANDING; `hold_arm_until_start` – never takes off just because checks pass (needs `/mission/start` or `autostart_on_goal`). `localization_source` in `MissionState` says whether localisation is VIO or PX4's own estimate.

### 6.8 VIO side (pure modules only – see section 10)
`frames.py` (ENU/FLU → PX4 FRD pose/velocity/covariance, conjugation by D = diag(1,−1,−1)), `time_mapper.py` (ROS↔PX4 clock offset = max over window of `px4_us − rx_us`), `ev_gate.py` (withhold unless fresh, finite, usable, time-mapped, rate-bounded; reset counter), `tracking.py` (UNINITIALIZED/TRACKING/DEGRADED/LOST/RECOVERING; silence = LOST; jump = re-init). OpenVINS v2.7 builds (patched for Ceres 2.2 + Jazzy headers) and a config generator exists (`scripts/generate_vio_config.py`).

### 6.9 Real-camera mapping (`scripts/realcam/`)
Hand-held mapping aid, **not flight-grade**: `rgbd_vo.py` (ORB + aligned depth → PnP against keyframes, IMU gravity levelling + gyro-bias, dense ICP refinement, loop closure through `posegraph.py`) publishes TF `map→base_link` and `/vo_loop_map`; `mapping_node` is the same node as in simulation, run with a copied config (`run/realcam/cfg`: rear camera + glass off, serial injected, `tf_timeout_s: 0`). Static mount TF base→front camera: x 0.125, z 0.02, pitch 10°.

---------------------------------------------------------------------------------------------------

## 7. Simulation assets & generators

All generated from `config/` so there is one source of truth:

| Script | Generates |
|---|---|
| `scripts/generate_model.py` | `simulation/models/drone_three_f450/model.sdf` + PX4 airframe `22460_gz_drone_three_f450` (mass/inertia from `drone_three.yaml`, thrust from assumed T/W 2.0) |
| `scripts/generate_worlds.py` | `simulation/worlds/*.sdf` + `glass_panels_<world>.yaml` (lighting/texture tuned for VIO: intensity 0.4, contrast 2.2) |
| `scripts/generate_bridge_config.py` | `config/gz_bridge.yaml` (no rear IMU) |
| `scripts/generate_camera_calibration.py` | `config/calibration/*_sim.yaml` |
| `scripts/generate_vio_config.py` | OpenVINS config (refuses hardware target without trusted calibration) |
| `scripts/mass_properties.py` | composite mass/inertia from the component model |

Sim facts worth remembering: D435i depth 848×480, 87° HFOV, 0.28–10 m, noise 1 cm; **no IR projector pattern**; no auto-exposure (worlds must stay in sensor range); glass handled by the emulator (mode `invalid`); `SIM_GZ_EN_ODOM` hazard – if left at 1, PX4 silently fuses Gazebo ground truth.

Spawn poses per world are in `config/simulation.yaml: worlds`. `two_rooms` has a barrier + 2 walkers; `war_zone` has soldiers, a patrol jeep and sweeping bars; `tunnel_50m` is 1.5 m wide.

---------------------------------------------------------------------------------------------------

## 8. Configuration map (`config/`)

| File | Controls |
|---|---|
| `drone_three.yaml` | Feature switches (`use_front_camera … use_glass_detection`), camera devices (front D435i/IMU, rear D435/no IMU), companion computer, airframe + component mass model |
| `simulation.yaml` | Sim isolation, PX4 source tree + `ekf2_source: external_vision`, propulsion placeholders, D435i sim parameters, ToF, glass behaviour, per-world spawns, lighting |
| `flight_controller.yaml` | `px4_bridge` (topics, rates, watchdog timeouts, feed-forward, envelope limits) and `mission` (timeouts, `require_vio`, `autostart_on_goal`, battery, hazard handling) |
| `navigation.yaml` | Everything for planners: `global_planner_mode`, `planner2d`, `rrt3d`, `voa`, `exploration`, 3D `planner`, `dynamics`, `replanning`, `local` (MPPI + `governor`) |
| `mapping.yaml` | Voxel map, per-camera pipeline, ground, 2D grid, publish rates, global map |
| `perception.yaml` | Clustering, tracker, risk, plausibility |
| `glass_detection.yaml` | Cue weights/thresholds, tracker, cone layer |
| `front_camera.yaml`, `rear_camera.yaml` | Driver params, topics, health thresholds |
| `camera_extrinsics.yaml` | The only place camera/ToF mounts are defined |
| `vio.yaml` | VIO generation settings |
| `gz_bridge.yaml` | Gazebo↔ROS topic bridge (`{world}` templated) |
| `calibration/*.yaml` | `front/rear_camera_{sim,hw}.yaml` (hw ones are templates; untrusted ⇒ VIO generation refuses) |

**Config override:** nodes read `config_dir` parameter or env `DRONE_THREE_CONFIG_DIR` (used by `run_realcam_map.sh` and the SITL stack).

### Parameters most likely to be changed (current values)
| Parameter | Value | File |
|---|---|---|
| Flight height | 1.0 m | `navigation.yaml` (`planner2d.flight_altitude_m`, `local.fixed_altitude_m`) + `flight_controller.yaml` (takeoff/goal altitude) – **keep all in sync** |
| Speed caps | governor `v_max` 0.8, dynamics 1.0, bridge clamp 1.2, explorer 0.7 m/s | `navigation.yaml`, `flight_controller.yaml` |
| Planning footprint | 0.36 m radius (+ margins ⇒ ~0.40 m collision radius; passes a 1.0 m gap) | `navigation.yaml` |
| Goal tolerance | 0.12 m | `navigation.yaml: local` |
| `require_vio` | **false** | `flight_controller.yaml: mission` |
| `autostart_on_goal` | false (SITL stack overrides to true; **keep false on hardware**) | `flight_controller.yaml` |
| Map window / res | 12×12×4 m / 0.10 m; global ±20 m | `mapping.yaml` |

---------------------------------------------------------------------------------------------------

## 9. Testing

**Unit/integration tests** (`pytest` in each package's `test/`; run through `colcon test` or `python3 -m pytest src/<pkg>/test`):
`bringup` (glass mask, ToF), `camera` (health, calibration, config, launch, USB, ROS fault injection), `control`, `description` (geometry, mass model, URDF validity), `glass_detection`, `localization`, `mapping`, `mission_manager`, `perception`, `planner`, `px4_bridge`, `vio`. Last recorded workspace figure in the docs: 217 passing at Level 9, plus later additions – **re-run to get a current number; none was run for this document.**

**Live / evaluation tools** (`tests/`, need a running sim):
| Dir | Contents |
|---|---|
| `tests/flight_control` | `sitl_stack.sh` (up/down/sid), `sim_ev_bridge.py`, `set_ekf_origin.py`, `sitl_mission.py`, results |
| `tests/navigation` | `explore_stack.sh`, `q6a_budget.sh`, `bench_planner`, `eval_planner`, `eval_local`, `eval_live_planner`, `fly_local`, `explore_sim`, `record_grids`, `world_truth` + `results/*.json` |
| `tests/mapping` | `eval_map`, `eval_map2d`, `eval_dynamic`, `fly_map_flight`, `rate_probe`, `record_scans`, `replay_perception` |
| `tests/glass` | `eval_live`, `fly_tour`, `record_frames`, results |
| `tests/vio` | `fly_trajectory`, `record`, `evaluate` (4-DoF-aligned ATE), `image_stats` |
| `tests/simulation` | `test_static.py` (16 static sim tests), `hover_test`, `measure_rates`, `check_ros_data`, `glass_depth_probe` |

Gotchas recorded in the docs: a relaunch without a *fresh PX4* fails with "not armed"; `python3 -I` strips `PYTHONPATH`; sim RTF often starts low (~0.06–0.4) – `run_allfather.sh` waits for ≥0.9 twice in a row; GPU contention degrades camera-health to DEGRADED.

---------------------------------------------------------------------------------------------------

## 10. Status: what is real, what is not

From `docs/DEVELOPMENT_LEVELS.md` (last updated 2026-11-06) reconciled with the code present:

| Area | Status |
|---|---|
| Description / URDF / TF / mass model | Done (all masses `[ASSUMED]`) |
| Gazebo model, worlds, bridge, PX4 SITL airframe | Works; sim-to-real gaps listed in 7 |
| Camera health/sync | Done in sim; **hardware parts untested** on real D435i |
| **VIO → PX4 (Level 4)** | **INCOMPLETE.** OpenVINS builds and initialises; pure conversion/gating/monitor modules tested. **Missing:** adapter node, PX4 EV bridge node, accuracy (ATE) number, vision-only flight, packaging of `drone_three_localization`/`drone_three_vio`. All sim flights use ground truth (`sim_pose_tf` for the map, `sim_ev_bridge.py` for EKF2) |
| 3D mapping, 2D map, global map | Done in sim; Q6A compute unmeasured |
| Dynamic obstacles | Done in sim (hover-only evaluation, one walker); no flown avoidance evaluation recorded in the docs |
| Glass | **Partial** – conservative avoidance only, never confirms glass, no real panels |
| Global planning (2D/3D/RRT) + local MPPI + governor + VOA | Works in sim; flown live (speed ramp 8/8 goals reached); vehicle speed can overshoot the cap; Q6A latency unmeasured |
| PX4 bridge + mission FSM (Levels 11) | **Code, tests and a live sim stack exist** (the roadmap table still says NOT STARTED) |
| RViz configs (Level 12) | Three `.rviz` files exist |
| Ground station (13), YAML switch tests (14), 9 scenarios + metrics (15) | Not started / not recorded |
| Real hardware deployment (16) | **Not started.** No flight with a real drone or real D435i-based VIO |
| Real-camera hand-held mapping | New (not in the docs): works as a mapping aid, not flight-grade |

**Top gaps before any real flight:** (1) VIO adapter + EV bridge + accuracy and loss/recovery tests; (2) Q6A compute budget and aarch64 builds (OpenVINS, XRCE agent, librealsense); (3) propulsion data to replace `[ASSUMED]` limits; (4) real glass validation / complementary sensor; (5) hardware camera bring-up with real calibration; (6) bench → tethered → free flight test records.

**Known limitations to remember**
- 2 cm thin walls seen edge-on are not reliably mapped; the local planner's braking invariant is the backstop.
- Vehicle speed exceeds the governor cap in the numpy vehicle model (cap is not a hard envelope).
- D435i depth is unreliable outdoors/at range; scope is indoor.
- Install lacks `ov_msckf` in `install/` (only `ov_core`, `ov_init`, `ov_eval`, `ov_data`) – rebuild OpenVINS before VIO work.

---------------------------------------------------------------------------------------------------

## 11. Corrections to older docs

| Doc | Stale statement | Reality in the workspace |
|---|---|---|
| `PROJECT_OVERVIEW.md` | "Level 0 – documents only. No code exists yet." | A full simulated stack exists |
| `SYSTEM_ARCHITECTURE.md` | "Level 0 design, not yet implemented"; packages `drone_three_navigation`, `drone_three_ground_station`, `drone_three_diagnostics` | Navigation lives in `drone_three_planner`; ground station and diagnostics packages do not exist; `drone_three_control` / `px4_bridge` / `mission_manager` do |
| `DEVELOPMENT_LEVELS.md` | Level 11 = NOT STARTED; Level 12 NOT STARTED | Both have code (verify gates before marking done); the global planner now defaults to **2D** (`global_planner_mode: 2d`), with 3D and RRT options |
| `NAVIGATION_GUIDE.md` / levels 9–10 | 3D planner default, speed caps 2–3 m/s tested offline | Config now caps at 0.8–1.2 m/s with fixed 1.0 m flight height and many hesitation-removal tunings (2026-11-10…19) |
| Several guides | Treat ground truth as only an interim pose | Still true: nothing runs on VIO yet |

---------------------------------------------------------------------------------------------------

## 12. Doc index (`docs/`)

`PROJECT_OVERVIEW` goals/constraints · `SYSTEM_ARCHITECTURE` design intent · `DEVELOPMENT_LEVELS` roadmap + per-level reports (best history of defects found) · `HARDWARE_CONFIGURATION` · `SOFTWARE_DEPENDENCIES` · `SIMULATION_GUIDE` · `SENSOR_CALIBRATION` · `SENSOR_EXPANSION_DESIGN` · `VIO_GUIDE` (Level 4 status, OpenVINS facts, PX4 EKF2 EV parameter facts) · `MAPPING_GUIDE` · `PERCEPTION_GUIDE` · `GLASS_DETECTION` · `NAVIGATION_GUIDE` · `AGILE_FLIGHT_GUIDE` · `TESTING_STRATEGY` · `REFERENCE_ANALYSIS` (prior-art study).

---------------------------------------------------------------------------------------------------

## 13. Troubleshooting cheatsheet

| Symptom | Likely cause / action |
|---|---|
| `workspace not built` | Run `scripts/build.sh` |
| `unknown world` | Name must match `simulation/worlds/<name>.sdf`; regenerate with `scripts/generate_worlds.py` |
| Stack never reaches "ready: pre-flight checks pass" | Read `run/l11_logs/up.out`, then `sim.out`, `cam.out`, `map.out`, `nav.out`, `bridge.out`, `mission.out` |
| `UDP 8888 already in use` | Old XRCE agent still alive: `scripts/stop_simulation.sh` or set `PX4_INSTANCE` |
| Flights sluggish | Sim RTF < 1 (GPU/CPU contention); check `./run_allfather.sh status`; avoid `GUI=1` |
| Mission stuck in PRE_FLIGHT_CHECK | By design: waits for a start (`/mission/start` or first goal when `autostart_on_goal`) |
| Hovers / "no path" at start | Check `/navigation/plan_status` code (e.g. START_BLOCKED, GOAL_BLOCKED, STALE_MAP) |
| `not armed` on relaunch | Needs a fresh PX4 each run (`down` then `up`) |
| Real-cam script: "no RealSense found" | Plug D435i into USB 3; `rs-enumerate-devices -s` |
| Real-cam map drifts / tilts | Run `./run_realcam_map.sh calib` and rotate camera ~30 s; move slowly over textured surfaces; revisit places to close loops |
| PX4 flying on ground truth when VIO expected | `SIM_GZ_EN_ODOM` must be 0 for vision-only runs |
