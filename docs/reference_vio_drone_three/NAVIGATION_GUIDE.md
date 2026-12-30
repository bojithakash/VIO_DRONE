# Navigation Guide - Level 9 (3D global path planning)

## What was built
`drone_three_planner` (pure core + ROS node), `config/navigation.yaml`, messages `VoxelGrid` and `PlanStatus`, `mapping_node` now publishes its dense state grid on `/mapping/voxel_grid` (2 Hz, 576 kB).
Node `global_planner`: inputs `/mapping/voxel_grid`, `/navigation/goal` (PoseStamped, map frame), TF `map->base_link`; outputs `/navigation/global_path` (`nav_msgs/Path`, **pose stamps = dynamically-limited arrival times**), `/navigation/plan_status` (`PlanStatus`), `/navigation/global_path_markers`.

## Planning model (all rules tested)
* **Planning grid** = voxel map downsampled to 0.2 m (a block is OCCUPIED if any voxel is, else UNKNOWN if any is, else FREE). The glass PROHIBITED layer is part of OCCUPIED.
* **Footprint inflation:** radius = footprint 0.387 m (computed from `drone_three.yaml`: motor radius + propeller radius, never retyped) + safety margin 0.10 m + **half a planning cell (0.10 m)** - obstacles are known only to one cell and distances are measured between cell centres; without that allowance the margin was silently consumed (measured, see below). Inflation is **anisotropic**: the body is short (`body_half_height` 0.20 m [ASSUMED]), so vertical distances count 1.9x more.
* **Unknown is not free.** `unknown_policy: blocked` (default) inflates unknown cells like obstacles; everything outside the window counts as unknown. The vehicle's start bubble is exempt from the unknown inflation (it is physically there) and from the inflation of free cells, but never from raw occupied cells. `unknown_policy: free` exists for exploration experiments only.
* **Flight height band** [0.5, 2.5] m (absolute map z, [ASSUMED]); a start outside it is refused with a specific reason (a landed drone must take off first).
* **Clearance cost:** soft penalty (x1..x3) near inflated obstacles. **Moves:** 26-connected, no squeezing diagonally between obstacle corners.
* **Algorithms** (`planner.algorithm`): `astar` (optimal, default), `weighted_astar` (path cost <= weight x optimal), `dstar_lite` (incremental, `IncrementalPlanner` keeps the search between map updates when window, goal and resolution are unchanged).
* **Smoothing + speed profile:** line-of-sight shortcutting on the inflated grid, then a speed profile limited by horizontal/vertical speed (by direction), cornering speed `sqrt(a_lat * R_fit)` (largest fillet radius that fits; sharper corners than `min_turn_radius` are simply taken slowly, floor 0.3 m/s) and acceleration/deceleration (forward/backward pass, always able to stop at the goal). **The limits are placeholders**: no thrust-to-weight or motor data exists, so `max_horizontal_speed 2.0`, `max_vertical_speed 1.0`, `max_acceleration/deceleration 2.0`, `min_turn_radius 0.5` are tagged [ASSUMED] in `config/navigation.yaml`. This is a geometric reference for the Level 10 local planner, not a flight-envelope claim.
* **Failure is explicit** (`PlanStatus.result`): NO_MAP, STALE_MAP (> 2 s), NO_POSE, START_BLOCKED (occupied / outside window / outside height band), GOAL_BLOCKED (occupied, prohibited glass, inside clearance/unknown inflation, outside height band), GOAL_UNKNOWN, GOAL_OUTSIDE_WINDOW, NO_PATH, BAD_CONFIG. A path is published **only** for OK. When the current path becomes blocked by a map update, the map goes stale, or the pose disappears, the published path is **withdrawn** (empty `Path`) and re-planning starts at once.

## Algorithm comparison (x86 dev PC, Python; **not measured on the Q6A**)
Synthetic window 12 x 12 x 4 m (0.2 m planning grid, 72 000 cells), 24 boxes + a wall with two openings, 10 m routes, 20 scenes (`tests/navigation/bench_planner.py`):
| Planner | median ms (p95) | expansions | path length |
|---|---|---|---|
| A* (optimal) | **51** (57) | 9 438 | 12.15 m |
| weighted A* (w = 1.5) | **19** (23) | 871 | 12.15 m (same here; bound 1.5x) |
| D* Lite from scratch | 782 (896) | 10 454 | 12.15 m |
| D* Lite, new obstacle on the route | 369 (3 829 exp. vs 10 534 from scratch) | | |
| D* Lite, vehicle moved 1 m | 24 (602 exp.) | | |
Grid build (inflation + EDT): 12 ms. **Decision:** `astar` as the default (51 ms, optimal, re-run from scratch at 1-2 Hz); `weighted_astar` as the latency fallback; `dstar_lite` stays available but is not worth it in this Python implementation (15x higher cost per expansion; it only beats A* when the start moves between updates). On recorded real maps D* Lite and A* returned identical path costs (max relative difference 2e-16, 57 paths) and A* took 13 ms median vs 61 ms. The incremental search re-expanded 218 nodes vs 956 from scratch on the updates where it could be used, but only 2 of 54 consecutive-map updates qualified (window scrolling / goal-cell changes force a restart).
**On the Q6A (ARM, CPU only)** these will be slower by an unmeasured factor; if A* is too slow there, use `weighted_astar`, a coarser `planning_resolution_m`, or port the search to C++.

## Evidence
Unit/ROS tests (`colcon test --packages-select drone_three_planner`: 19 + 3 node tests; workspace 217 pass): open-room endpoints/length, path through an off-line gap with clearance, **gap narrower than the footprint is impassable / wide gap passable**, **unknown band blocks the path / goal in unknown refused / exploration policy differs**, window edge counts as unknown, start bubble does not trap the vehicle, **glass-like prohibited slab never crossed**, goal in prohibited region, flight band, start occupied / hugging a wall / outside band, A* vs D* Lite equal optimal cost (random box maps), weighted bound, incremental D* Lite (same cost as fresh; cheap for off-path changes and a moving start; a blocked route re-expands about as much as a fresh search), randomised property test (paths never enter blocked cells), speed-profile limits (speed by direction, acceleration, corner speed), corner-radius geometry, node: path with increasing arrival stamps, withdrawal on blocked / stale map, NO_MAP/NO_POSE/GOAL_UNKNOWN/GOAL_BLOCKED.
**Real simulated maps judged against the world's exact collision geometry** (`tests/navigation/eval_planner.py`; 107 recorded `/mapping/voxel_grid` snapshots from a PX4-SITL flight that rotated through 360 deg at the glass/obstacle spawn; 3 snapshots, goals sampled in free space, behind the glass, and uniformly; the vehicle body is checked as a cylinder, r 0.387 m, half height 0.2 m):
| Result | Value |
|---|---|
| Paths planned (safe policy) | 57 (53 of 90 free-space goals, 4 of 45 uniform goals; the rest correctly refused) |
| Paths that touch a true solid | **2** (both the 2 cm `thin_wall`), 4 with < 5 cm margin (3 thin wall + a 4 cm table top); **0 collisions with any non-thin obstacle** (poles, furniture, walls, partitions, glass) |
| True body margin, median / p10 | 0.27 m / 0.06 m (before the quantisation allowance: 0.13 m / 0.04 m and 5 collisions) |
| Goals behind the glass door / partition (21) | all refused (10 GOAL_UNKNOWN, 11 GOAL_BLOCKED); 0 paths cross the glass plane |
| Max planned speed | 2.02 m/s (limit 2.0 horizontal / 1.0 vertical applied by direction) |
| Live: mapping_node -> planner node, drone hovering | two goals planned: 3.85 m / 4.31 m, start error 0.05 / 0.09 m, true body margin 0.34 / 0.27 m, 8.5 s / 5.3 s arrival time, ~20 ms per plan; glass goals refused; failures published no path; a start captured during landing (z = 0.35 m) got `START_BLOCKED` with the reason |

## Findings that matter
* **Thin obstacles are the dominant risk, and they are a mapping limit, not a planner bug.** The 2 cm wall at x = 3.0 was viewed edge-on (the camera sat at x = 2.97-3.02 looking along it) and was mapped only ~60 % of the time with its lower part FREE, so the planner faithfully avoided a wrong map. Thin obstacles (2 cm wall/bar/rod, listed in the spec) need multi-angle observation, finer sampling or another sensor; the local planner (Level 10) must not rely on the global map alone.
* **The glass view cones are expensive:** the whole view cone from the drone to a see-through door (about 7 x 3.5 m footprint, 17 000-19 000 voxels) is prohibited, so goals in front of the glass inside that cone are GOAL_BLOCKED (the drone cannot approach the glass). This is the safe behaviour from Level 8 and its availability cost shows up here.
* **Narrow passages:** the 0.8 m passage in the obstacle course is below the footprint diameter (0.774 m) + margin + quantisation (1.17 m needed) and is correctly never planned through.
* This evaluation cannot demonstrate that `unknown_policy: blocked` reduces collisions (the unmapped thin wall dominates both policies); the property holds by construction and is covered by the unit tests (no path through an unobserved band, goal in unknown refused).

## NOT done / open
* **Latency on the Q6A not measured.** All timings are x86.
* **No flown path:** the controller (Level 11) and local planner (Level 10) do not exist, so no plan has been flown or tracked; "never select a speed that makes stopping impossible" is a Level 10 requirement.
* Dynamics limits are placeholders; no propulsion data. Corner handling is a speed limit, not a fitted spline; the polyline is not yet a feasible trajectory.
* Dynamic obstacles (Level 7 tracks/predictions) are not yet consumed by the global planner; the plan is static against the latest map.
* Pose is Gazebo ground truth (Level 4 VIO adapter still missing): planning under localisation error is untested.
* The planning grid inflates by cell-centre distance with a half-cell allowance; it is not an exact swept-volume check (the truth evaluation found no non-thin contact, but 4 cm margins occurred once).
* Hardware/Q6A: not run. Exploration (frontier goals) is not implemented; goals are given.
