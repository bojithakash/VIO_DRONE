# Glass Detection (Level 8)

**Status: PARTIAL - NOT COMPLETE.** In simulation the system reliably *prohibits* space around transparent panels (conservatively and at a large cost in blocked volume),
but it **does not detect glass as glass**: no panel was ever confirmed, because no independent cue was validated. Nothing here is a guarantee. No real transparent panel has been tested.

## What was built
`drone_three_glass_detection` (independent of the ordinary depth-obstacle pipeline; own subscriptions, never edits depth):
* `cues.py` - candidates, depth-hole geometry, frame/edge cue, optional RGB cue, fusion into `GLASS | UNCERTAIN | HOLE | REJECT`, 3D plane and view-cone construction.
* `features.py`, `rgb_model.py` - RGB-only tile features and a scikit-learn random-forest tile classifier (no depth input).
* `glass_tracker.py` - temporal fusion of detections in the map frame across frames **and both cameras** (log-odds, plane + growing extent, prohibition rule).
* `cone_layer.py` - persistent prohibited view cones for unresolved holes (vectorised, bounded, persistence-gated).
* `glass_node.py` - both cameras; publishes `/perception/glass_detections` (`GlassDetectionArray`), `/perception/glass_markers`, `/perception/glass_confidence`, `/perception/glass_prohibited` (PointCloud2, map frame). `mapping_node` applies that cloud as a **PROHIBITED layer** of the voxel map (reads OCCUPIED, never cleared by rays or decay, reapplied after window scrolls, therefore also in `/map`).
* `config/glass_detection.yaml`; `use_glass_detection:false` makes the node exit loudly; a disabled camera is logged as an unprotected side; the array carries `rgb_model_loaded` / `degraded_reason`.

## Decision rules (and why)
1. **Missing depth alone is never glass.** A depth hole is only a candidate. Rule outcomes: `UNCERTAIN` = hole whose boundary lies on one plane, in range, large enough; `HOLE` = large unresolved hole with a non-planar boundary; far-field holes (boundary beyond 6 m) and small dropouts (< 600 px at half resolution) are rejected. `GLASS` needs depth evidence of a plane **plus an independent non-depth cue** - and in the default configuration no such cue is enabled (see results), so **GLASS is never emitted and no panel is ever CONFIRMED**. Repeated UNCERTAIN observations can never confirm (log-odds capped at 1.6, confirmation needs GLASS-labelled hits).
2. **Uncertain means blocked, never free.** A track is PROHIBITED at log-odds >= 0.8 (two UNCERTAIN observations). Every large hole (>= 1500 px) additionally gets a **view cone** from 0.5 m to the *median* boundary depth + 0.15 m, because depth cannot distinguish glass in a wall plane from see-through glass in front of a wall (the ring plane of a frameless panel was measured at 5.6 m while the glass was at 1.7 m: a slab there would have missed it). Cones become active after 2 observations (single-frame dropouts are ignored) and expire after 60 s; they are never released by "seeing through" (a transparent surface can produce exactly that).
3. **Absence of detection is not absence of glass:** PROHIBITED tracks are never decayed by misses (an earlier version lost the protecting tracks as the drone approached the glass). Weak tracks do decay. Track count is bounded (weak evicted first).
4. Both cameras use the same code; tracks fuse across cameras (tested). Panels are assumed **vertical** (horizontal glass ignored - documented limit).
5. Classes `glass_window/door/transparent_partition/transparent_panel` are **heuristics from size and height only**; reflective surfaces are not distinguished.

## Evidence (simulation only)
Data: six scenarios flown in PX4 SITL (obstacle_course: frameless panel 1.7-2 m away in a bright zone; glass door + partition at 3 m, front and rear camera, dim zone; window in a brick wall; reflective panel in the dark zone; indoor_corridor with no glass as a negative control), 3 Hz, both cameras, ground-truth mask = pixels the sensor model blanked (known panels). **Airborne frames only (z > 0.8 m).** Simulator depth model: glass pixels become **missing** depth (the case the spec asks to test); see-through background depth, false depth from reflections and unstable returns are **not** modelled. Offline replay through the real detector/tracker/cone code with ground-truth pose (`tests/glass/glass_eval.py`, raw results in `tests/glass/results/`). Train/test: RGB model trained on scenarios 1, 2, 5; held out 3 (same panels as 2, seen from the rear), 4 (window, a different glass), 6 (no glass).

| Result (stride 1, no RGB cue = default) | Value |
|---|---|
| Glass surface visible in a frame that lies inside the prohibited set after a 3 s warm-up | **99.9 - 100 %** in all 5 glass scenarios (front and rear camera) |
| Time from first visible to >= 90 % of the visible glass covered | 0.4 - 1.4 s |
| Frames with visible glass that carry any prohibiting label (UNCERTAIN/HOLE) | 84 % (frameless panel 1), 100 % elsewhere |
| GLASS labels / CONFIRMED tracks | **0 / 0** (never claimed) |
| False GLASS on glass-free frames, injected dropouts | 0 of 1332 injected non-glass dropouts |
| Spurious UNCERTAIN regions per glass-free frame | 0.23 - 0.30 (scenarios with glass), 0.12 (+ 0.07 HOLE) in the no-glass corridor |
| Prohibited volume (slabs + cones), mean / peak | 9 - 47 m3 / 15 - 68 m3 (the 12 x 12 x 4 m window is 576 m3); 0.45 / 1.0 m3 in the corridor (persistence rule suppresses one-off dropouts) |
| Framed panels (door, partition, window): plane offset from truth | 8 - 10 cm; centre error 0.16 - 0.58 m; **extent over-estimated** (partition 5.6 - 8.4 m wide vs 2.5 m; tracks merge and only grow) |
| Frameless panels: plane track | **wrong** (offset 0.28 - 0.58 m, size 6 x 4.8 m): coverage comes only from the view cone |
| Plane tracks not at any panel | 2 - 7 per scenario, 4 in the glass-free corridor (planes on background walls/other holes; harmless where a wall exists but they are false) |
| Detector time per half-resolution frame (x86 dev PC): cues + cone + plane | 1.9 ms mean, 3.4 ms p95 (n = 60); the optional RGB tile model adds ~15 ms (so the 17 ms in the raw results is mostly the disabled model) |
| `glass_node` CPU with both cameras at 30 Hz in, 3 Hz processed (x86) | 0.12 core, 200 MB RSS (**not measured on the Q6A**) |

**RGB classifier (informational, disabled by default):** in-domain P/R 0.94-0.96 / 0.99; held-out: rear view of already-seen panels 0.83 / 0.99, **window 0.13 / 0.41**. In these images glass is nearly invisible in colour; the classifier learns scenes, not glass. With the cue forced on, GLASS would be emitted on 2-77 % of glass frames - an unvalidated number that must not be used. **Frame-edge cue:** with it on, 24 % of injected dropouts became GLASS (textured walls put an edge near any boundary) - disabled.

**Live check (glass_node + mapping_node + camera monitors, door/partition tour at 3 m, final run):** door covered 100 %, partition 100 % at best / 85 % at the end (cones expire) in `/mapping/occupancy_3d`; detections `glass_door`/`transparent_partition` CANDIDATE, prohibited, conf 0.83, centre error ~0.1-0.2 m for the door; none confirmed. Also seen: spurious CANDIDATE `glass_window` tracks (6 with 1-4 hits), and an extent-merged partition of 5.3 x 3.7 m.

## Complementary sensing decision (required by the spec)
Testing in simulation shows that **vision/depth alone cannot confirm or localise frameless transparent panels** (no validated independent cue; boundary depth does not give the plane). The real D435i behaviour on glass is **untested** (the simulator blanks glass, a real sensor may return background depth, reflections or noise, which changes everything). Therefore:
* **Recommended before any autonomous flight near glass:** add a complementary sensor that responds to glass itself - first choice **ultrasonic range sensors facing forward and backward** (glass reflects ultrasound; cheap, light, 3-5 m; known weaknesses: wide beam, soft/angled surfaces), to be **validated on real panels** at several angles and distances. Multi-zone IR ToF and mmWave radar are candidates with known glass limitations and need the same validation. This is a recommendation, not a validated design.
* **Operational mitigation until then:** treat the prohibited layer as a hard no-fly zone, keep the geofence/known-glass list for the test site, and do not enable autonomous navigation through doors/windows.
* The existing downward ToF stays an altitude sensor (not used for glass).

## Sonar cue (added 2026-11-27, USER request)
Front and rear MB1242 ultrasonic sensors (details and limits in `HARDWARE_CONFIGURATION.md`) are the "complementary sensor" recommended above.
* **Stop:** `px4_bridge` brakes and holds when a sonar echo is inside the braking distance + margin (latched). Independent of every other perception module.
* **Detect:** `sonar_glass_node` marks a sonar echo that the depth camera does not support (hole / see-through) as a PROHIBITED glass **suspect**; never CONFIRMED.
* **Not validated:** only unit-tested (logic, thresholds, tracker) and started in the stack; no real-glass test, no simulated precision/recall. Sides, angled glass and pane extent are not covered.

## Defects found on the way (all mine)
RGB model and edge cue did not generalise / were non-discriminative (disabled); first design placed a slab at the *background* wall behind see-through glass (replaced by median-depth cones); confirmation by repeated UNCERTAIN observations (fixed: needs GLASS hits); protecting tracks decayed as the drone neared the glass (fixed); recorder paired the 69 deg colour image with the 87 deg depth (fixed: aligned depth); tour script dropped its Gazebo subscription (kept a reference now); **multi-threaded BLAS/OpenCV burned 5.9 CPU cores for a ~6 frames/s workload** (pinned to one thread in the glass, mapping and perception packages: 0.12 core); cone layer and slab generation were too slow (vectorised); a landed drone (camera on the floor) produced "too close" holes that polluted the metrics (evaluation now airborne only). Two live PX4 runs aborted by a compass/attitude fault under load (not related to glass).

## NOT done / open
* **No real transparent panel was tested** (spec: "Test real transparent panels under different lighting, reflections and viewing angles"). No real-lighting/reflection/angle sweep.
* No validated independent glass cue; **no CONFIRMED glass** ever; no precision/recall for glass as a class (only coverage by the prohibited set and region-level counts).
* The planner (Level 9) does not exist, so "the planner treats detected glass as prohibited" is verified only at the map level (`/mapping/occupancy_3d`, `/map`).
* Multi-view triangulation of frameless panels not implemented; extent estimates are over-large; panel normal assumed horizontal-plane vertical.
* Blocked volume is large (a drone would be unable to approach any see-through hole); thresholds ([ASSUMED] heuristics) tuned on these six scenarios.
* Mapping/perception CPU numbers recorded in Levels 5-7 predate the BLAS thread pinning and should be re-measured (at RTF 1 and on the Q6A).
