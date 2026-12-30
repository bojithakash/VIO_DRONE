# Perception Guide (Level 7 - obstacles, dynamic objects, collision risk)

## Pipeline
```
mapping_node  (per integrated depth scan, map frame)
  free_violations(): return landed in a voxel that was CONFIDENTLY free (L <= -0.8, >= 2 clear scans) with no occupied 3x3x3 neighbour
  -> /mapping/front_scan, /mapping/rear_scan   (x,y,z,dynamic_evidence)
perception_node
  build_clusters(): drop ground + > max_range, single-linkage clustering (0.25 m)          -> Obstacle list (both cameras)
  measurements   : every cluster with extent <= 2.5 m; has_evidence = >= 3 evidence points
  MultiObjectTracker (6-state constant-velocity Kalman, greedy gating) per scan, each camera at its own stamp
  risk.assess()  : closest approach of the predicted drone path vs predicted objects, with growing uncertainty
```
Topics: `/perception/obstacles` (`ObstacleArray`: current clusters of both cameras, `is_dynamic`/`track_id`/velocity when matched), `/perception/dynamic_objects` (`DynamicObjectArray`: tracks that have shown motion evidence; position/velocity std, speed, radius, hits, confidence, `is_moving`), `/perception/collision_risk` (`CollisionRisk`: NONE/LOW/MEDIUM/HIGH, probability, time-to-collision, clearance, object id), plus `/perception/dynamic_markers` (RViz spheres + 3 s predicted lines) and `/perception/dynamic_predictions` (PointCloud2 x,y,z,t,radius for the planner).

## Rules (and why)
* **No single-frame decisions.** A track needs 4 associated measurements over >= 0.4 s to be CONFIRMED, and is MOVING only with >= 2 evidence-bearing updates, the last within 3 s, speed >= 0.30 m/s and velocity std <= 0.40 m/s. Uncertainty comes from the Kalman covariance, grows while coasting, and feeds the risk probability.
* **Evidence vs clutter.** Any small cluster can start/update a track, but only free-space-violation evidence makes a track reportable; tracks without evidence expire after 3 s and are never published. (Three earlier designs failed in simulation and are why: neighbour-rule-only evidence starved slow movers; evidence-only updating left tracks coasting; update-only adoption let ghost tracks live on a static shelf - 418 false messages. Each was caught by the live evaluation and replaced.)
* **Ground points never link clusters** (feet touching the floor merged a person into one huge cluster that the extent filter then dropped). Floor/band come from `config/mapping.yaml` (single source).
* **Tracks die by time, not missed scans:** a camera that cannot see an object is not evidence it left.
* **Risk model** (stand-in until the Level 10 planner publishes its trajectory): drone and objects keep their current velocity over 3 s; `p = max_t Phi(-(d - R - margin)/sigma(t))`, R = footprint radius 0.387 m (computed from `drone_three.yaml`) + object radius; HIGH if ttc <= 1.5 s or p >= 0.5 within 2 s, MEDIUM if ttc <= 3 s or p >= 0.2, LOW if p >= 0.05 or clearance < 1 m. The probability is a heuristic, not calibrated. If the ego velocity is unknown the drone is assumed stationary and the message says so.
* **Map update:** the voxel map keeps a moving object occupied while it is seen and clears its trail by ray-casting (Level 5). Predicted swept volumes are published separately (`dynamic_predictions`) and are **not** merged into the static map; the planner must consume both.
* `use_dynamic_obstacle_avoidance: false` makes the node exit loudly.

## Results (simulation, obstacle_course, drone hovering at 1.5 m facing east, ground-truth pose; truth = analytic route of the scripted walking figure `person_1`, which passes 2 m in front (x=-6) and 1 m behind (x=-9) of the drone, 4 passes each, sim RTF ~0.4)
| Metric | Result |
|---|---|
| Tracked (any track within 1 m of the figure) while visible | front 125/125, rear 63/63 samples |
| Flagged MOVING while visible | front 70-75 %, rear 86-90 % of samples; per pass 59-100 % |
| Time from becoming visible to first MOVING flag | front 0.26-0.66 s, rear 0.0-0.1 s |
| Position error (track centre vs analytic route, 0.8 m association) | median 0.30 m, p90 0.39 m (includes the unknown actor phase, ~0.5 s = 0.45 m, and the centroid of a partial view) |
| Velocity error | median 0.15 m/s, p90 0.25 m/s (true speed 0.9 m/s) |
| False MOVING messages | 4 of 232 (all at the partition doorway, x=-5.1) |
| Latency, depth stamp -> published object (sim time) | median 76 ms, p95 147 ms |
| Risk output | min predicted clearance 0.09 m on the rear pass; NONE 85 %, LOW 10 %, MEDIUM 4.6 %, HIGH 0.7 % of messages |
| Tests | tracker 10, risk 10, node-level 4 (moving object, no-evidence object, rear object, floor contact, ...); workspace 163 pass |
The replay tool (`tests/mapping/record_scans.py` + `replay_perception.py`) re-runs recorded scans through the real code offline (replay of the final run: figure moving fraction 70 % front / 86 % rear, consistent with the live evaluation).

## Defects found on the way (all mine)
1. **Flight script yaw bug:** the PX4 yaw setpoint 0 means NORTH, so every hover/flight in Levels 5-7 turned the drone 90 degrees away from its spawn heading (east). The figure at x=-6 was never in the front camera's view, which looked like "no detection". Found by inspecting the recorded scan geometry. Fixed (`YAW_NED_DEG`, default 90). **Consequence:** the Level 5/6 live attributions "front camera leads / rear camera leads" were unverified and the earlier unexplained voxels (9 "glass", 49 "walking figure") came from the wrong heading; Level 5/6 were re-run with the correct heading (see MAPPING_GUIDE).
2. Neighbour-exclusion starved slow movers of evidence; evidence-only updates left tracks coasting; update-only adoption created ghost tracks; ground points merged objects with the floor (see Rules).
3. Test-only mistakes: clustering outlier count, a crossing object that genuinely passes 2 m away, coasting-time assertions.

## NOT done / limits
* Moving-**toward-the-drone** collision avoidance was not flown: the drone hovered, so the risk module is validated by unit tests and by passes at ~1 m, not by an actual crossing of a flown path. Dynamic replanning is Levels 9/10.
* Only one moving figure was in view. Moving doors (attached to a wall: cluster > 2.5 m), other drones, crowds, occlusion handling and object classification are not covered; spinning bar and `person_2` were out of range.
* Pose is ground truth (Level 4 missing): VIO drift would make static clusters appear to move; the evidence rule limits but does not remove that.
* Tracker parameters ([ASSUMED]) were tuned on this single scenario; no held-out scenario, no precision/recall over many objects.
* Compute: node cost not yet measured on the Q6A; x86 time per scan was a few ms (clustering of ~4k points); cluster count dominated by walls. To be measured at RTF 1.
* Truth timing of the scripted actors is uncertain by ~0.5 s (actors are not in Gazebo's pose stream), so absolute position error is only bounded, not exact.
