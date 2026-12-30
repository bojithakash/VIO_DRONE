# Mapping Guide (Level 5 - two-camera common 3D map; Level 6 - 2D occupancy grid, see the end)

## Design
`drone_three_mapping/mapping_node` turns the **front** and **rear** D435i depth images into ONE bounded 3D voxel map in the `map` frame.

```
/<cam>/depth/image_rect_raw ─┐
/<cam>/depth/camera_info ────┼─> CameraPipeline (one instance PER camera: own intrinsics, own frame, own pose)
/<cam>/health ───────────────┤     depth->points (invalid removed) -> voxel downsample -> statistical outlier removal
TF map->depth_optical @stamp ┘     -> transform to map (the only frame change) -> ground mask
                                   │
                  front + rear ────┴─> LocalVoxelMap (log-odds, scrolling, decaying)  -> /mapping/occupancy_3d, /mapping/map_status
                                   └─> /mapping/front_points, /mapping/rear_points, /mapping/combined_points
```
* **Why a custom voxel map** (decision recorded as promised in SOFTWARE_DEPENDENCIES.md): OctoMap has no bounded window, scrolling or decay; Voxblox is not packaged for Jazzy; nvblox needs CUDA (the Q6A has none). The dense window is `window_size_m / resolution_m` cells x 4 B (default 12x12x4 m @ 0.10 m = **2.3 MB, constant**) and follows the drone (`recenter`, new cells UNKNOWN).
* **States:** FREE / OCCUPIED / **UNKNOWN**. Unobserved space and everything outside the window is UNKNOWN, never free. Decay (`decay_time_constant_s`) fades both occupied and free towards UNKNOWN, never towards free.
* **Temporal filter:** `l_hit=0.7`, `occupied_threshold=0.9` => a voxel needs two scans to become OCCUPIED. Free space is cleared by ray sampling (step = res/2) once per voxel per scan; a voxel that holds a hit never receives the miss of the same scan. A moving obstacle's old cells are cleared by rays passing through them (tested).
* **Missing depth** (NaN/0/out of range, e.g. glass) is removed before mapping: it neither clears nor marks anything. This is deliberate and tested (`test_depth_with_no_returns_leaves_map_unknown`). It is NOT glass detection (Level 8).
* **Per-camera independence:** each camera has its own `CameraPipeline`, intrinsics (from its `camera_info`), frame, health gate and counters; the rear data never touches the front calibration (tested: swapping poses misses the target by > 1 m, so the frame test is sensitive).
* **Safety rules:** a frame is integrated only with the pose valid at its own stamp (`tf_timeout_s`); otherwise it is skipped and counted (`frames_skipped_tf`), never integrated with a guessed pose. Frames from a camera whose health is not in `accept_health` are skipped. `use_3d_mapping: false` makes the node exit loudly instead of idling; a camera that is switched off is logged as a warning and shown in `map_status`.
* **Ground:** points below `floor_z + band` clear free space but never become OCCUPIED (obstacles lower than the band, default 12 cm, are not mapped). `floor_z` is a configured constant until a ToF-based ground estimate exists.
* **Dynamic objects:** this level only removes them by ray-clearing/decay. Detection, tracking and prediction are Level 7 and are NOT implemented.

## Topics
`/mapping/front_points`, `/mapping/rear_points` (latest filtered scan, map frame), `/mapping/combined_points` (both cameras, merged and de-duplicated, scans older than 1 s dropped), `/mapping/occupancy_3d` (PointCloud2 of occupied voxel centres, `intensity` = log-odds), `/mapping/map_status` (`drone_three_interfaces/MapStatus`: window, memory, voxel counts, per-camera integrated/skipped counters, health, age, integrate ms). The accumulated representation is the voxel map itself; there is no separate unbounded accumulated cloud (bounded memory is a requirement).

## Pose source (important limit)
Mapping needs TF `map -> base_link` plus the static camera TF from `drone_three_description`.
Level 4's VIO adapter does not exist yet, so in simulation `sim_pose_tf` (drone_three_bringup, started by `simulation.launch.py`) publishes that TF **from Gazebo ground truth**. mapping_node only reads TF, so the VIO bridge can replace it unchanged. **All Level 5 results therefore have zero localisation error and say nothing about mapping under VIO drift.** Never start `sim_pose_tf` on hardware.

## Configuration
`config/mapping.yaml` (every number tagged; camera topics/frames/depth scale are read from `front_camera.yaml` / `rear_camera.yaml`).

## Run
```
scripts/run_simulation.sh obstacle_course        # Gazebo+PX4+bridge+sim_pose_tf
ros2 launch drone_three_camera camera_sim.launch.py   # health (mapping only accepts OK/DEGRADED cameras)
ros2 launch drone_three_mapping mapping.launch.py use_sim_time:=true
```
Tests: `colcon test --packages-select drone_three_mapping` (25 tests); live: `tests/mapping/fly_map_flight.py` + `tests/mapping/eval_map.py` (+ `rate_probe.py`).

## CORRECTION (2026-11-05, found in Level 7)
The flight script's yaw setpoint was 0 = NORTH in PX4's NED frame, so in the first Level 5/6 live runs the drone turned 90 degrees away from its spawn heading. The "front camera leads / rear camera leads" attribution below those first runs was therefore NOT valid, and the 9 "glass-footprint" voxels and the 49 "walking-figure" 2D cells came from the wrong viewing direction. Unit/frame/node tests were unaffected. The live runs were repeated with the heading held east (`tests/mapping/fly_map_flight.py`, `YAW_NED_DEG=90`); see "Re-verified results" right below. The older tables are kept for history only.

## Re-verified results (heading east, 1.5 m forward then 3 m backward at fixed yaw, return, 10 s hover; drone yaw measured 2 deg)
| Check | Result |
|---|---|
| Per-camera attribution (recorded scans) | **front** scans x median -5.1 m (partition), **rear** scans x median -9.9 m (far wall): each camera maps its own side |
| Frames integrated | front 596, rear 682; 0 skipped for TF/age |
| Occupied voxels within 0.20 m of known solids | **100 %** (3032 of 3032) |
| Voxels near each solid | wall x=-10: 1428, partition x=-5: 1604; none near the glass panel (not in view in this run) |
| Wall probe coverage | 89 % / 89 % |
| Memory | constant 2 304 000 B over 44 scrolls |
| Integrate time per frame (host lightly loaded) | 6.9 ms mean, 9.7 ms max |
| 2D `/map` | 150 occupied / 3154 free / 11096 unknown, **100 %** of occupied cells within 0.2 m of known flight-height solids; 70 / 78 occupied rows along the rear wall / partition lines |
The glass leak seen earlier was NOT reproduced because the panel was not in view this time; glass behaviour is therefore still untested in the map (Level 8).

## Level 5 results - first runs (INVALID attribution, wrong heading; history only)
Flight: climb to 1.5 m, 1.5 m forward (+x, front camera leads), 3 m backward at fixed yaw (rear camera leads), return, land. Sim ran at RTF 0.3-0.4 (host moderately busy), so wall-clock numbers are pessimistic.
| Check | Result |
|---|---|
| Frames integrated | front 394, rear 416 (run 2); **0 skipped for TF, 0 for age**; 32/34 skipped while health was still STARTING |
| Occupied voxels within 0.20 m of known solids (walls, partition, poles, furniture boxes) | **99.8 %** (5095 voxels, 9 unexplained) |
| Rear wall x=-10 seen by rear camera / partition x=-5 seen by front camera | 2324 / 2054 voxels within 0.12 m of the surface; probe coverage of the probed wall patches 83 % / 65 % |
| Memory | constant 2 304 000 B over 45 window scrolls |
| Output rates | clouds 5.6 Hz, occupancy 2.1 Hz per sim second (configured 5 / 2) |
| Integrate time per frame | 16 ms mean, 21 ms max (this PC, loaded); synthetic 848x480 frame: 27 ms after optimisation (was 44 ms) |
| Node CPU (before optimisation) | ~0.29 core at RTF 0.3 => roughly 1 core at RTF 1 for two cameras @15 Hz; RSS 122 MB |
| Unit/ROS tests | 25 pass (voxel map, filters, frame/known-target for both cameras, node-level TF/health/NaN behaviour) |

**The 9 unexplained voxels all lie inside the footprint of the free-standing glass panel** (x -8.75..-7.35, y -3.35..-2.65): the simulated glass-depth emulator leaked some depth returns there and the map marked them occupied. That is the safe direction, but it shows glass is NOT reliably invisible/visible to depth: Level 8 is still required.

## NOT done / open
* Pose comes from ground truth, not VIO (Level 4 is still incomplete). Mapping under VIO drift, pose delay and covariance is untested.
* Compute on the Q6A not measured; the x86 estimate (~1 core at 2x15 Hz) is probably too heavy. Levers: `stride` 8, `max_rate_hz` 8-10, `window_size_m`, move `integrate` to C++. Must be re-measured at RTF 1 and on the board.
* Ray traversal is fixed-step sampling (may skip a voxel corner), not exact voxel traversal.
* No unknown-space/free-space cloud topic (planners will query the map object in later levels; a service/topic interface is a Level 6/9 task).
* No dynamic-object handling beyond clearing/decay; moving walking figures appear as transient occupied voxels (not quantified).
* The 2D map (Level 6) and everything after are not started.

---
# Level 6 - 2D occupancy grid (`/map`, `/map_metadata`)

**Derivation (not a separate camera projection):** `grid2d.project()` slices the Level 5 voxel map over a height band. Per 2D cell: OCCUPIED (100) if any voxel in the band column is occupied; else FREE (0) if at least one voxel is free; else UNKNOWN (-1). An obstacle anywhere in the band wins over free space; unknown space never becomes free. Obstacles outside the band (ceiling, floor clutter) are not in `/map`; the 3D map remains the source for clearance checks.
* **Band:** `config/mapping.yaml grid_2d`: `band_mode: relative` (drone z -0.30 / +0.30 m, follows the drone) or `absolute` (fixed map z). The ±0.30 m values are `[ASSUMED]`; tune with the planner's footprint. A band outside the voxel window yields an all-UNKNOWN map.
* **Geometry:** the grid covers the voxel window (120 x 120 cells @ 0.10 m by default, `resolution_factor` merges NxN voxels, occupied wins), `frame_id: map`, origin = window corner, so it scrolls with the drone. Both topics are TRANSIENT_LOCAL. `/map_metadata` is the grid's `MapMetaData`.
* **Safety:** `/map` is not published while no `map -> base_link` pose exists (the band height would be a guess). `use_2d_mapping: false` => not published and a warning is logged (consumers must not assume a map).
* Drone position/heading come from TF `map -> base_link` (RViz, Level 12); local obstacle boundaries are the occupied cells. Updates at `publish_hz` (2 Hz), independent of the camera rate.

## Level 6 results - first run (wrong heading; history only, see 'Re-verified results' above for the valid 2D numbers)
| Check | Result |
|---|---|
| Unit tests (`test_grid2d.py`, 7) | orientation (x = column, y = row), band selects obstacles (ceiling-height and floor-level obstacles excluded, flight-height included, other band shows the high one), obstacle beats free in column, band outside window = all unknown, factor merge, origin follows scrolling, invalid band rejected |
| Node tests (2) | `/map` obstacle at the right cell, metadata consistent, free/unknown/occupied all present; **no `/map` without a pose** |
| Whole package | 34 tests pass |
| Live `/map` after the flight | 120x120 @ 0.10 m, 303 occupied / 5634 free / 8463 unknown, 62 maps received |
| Occupied cells within 0.2 m of known flight-height solids (walls, partition, poles, shelves) | **83.8 %** (49 of 303 unexplained) |
| Rear wall x=-10 / partition x=-5 | 111 / 107 occupied rows along the wall line |
| Rates | clouds 4.7 Hz, occupancy 1.9 Hz per sim second (RTF 0.38) |

The 49 unexplained cells (x -9.05..-7.15, y -5.8..-5.2, one at y=4.8) lie along the route of the walking figure `person_1` (y = -6 side of its loop), which my known-solid list does not contain; this is **consistent with** the moving figure but I did not verify it frame by frame. Furniture below the band is correctly absent.

## Level 6 NOT done / open
* Ground-truth pose, not VIO (see Level 5 limits). No evaluation of the grid under pose error.
* Moving figures remain in the map until ray-clearing/decay removes them; no dynamic layer (Level 7).
* Band heights are assumptions; no inflation/costmap (Level 9 planning inflates by the physical footprint).
* Grid CPU/latency not measured separately (a 120x120x(band) reduction; negligible next to integration, but unmeasured on the Q6A).
