# What was verified, and what was not

**No D435i was attached and no drone was flown.** Everything below ran on the laptop with synthetic sensors.
`run_drone.sh` itself (camera + OpenVINS + nav + RViz) was never executed. Treat first power-up as a bring-up test.

## VIO untouched
SHA-256 of every file under `~/vio_test/ws/src` (except `open_vins`) and `ws/install`, plus the top-level files,
was recorded before any work and re-checked at the end: identical.

## Unit tests (this tree)
| package | result |
|---|---|
| drone152_bringup (VIO status adapter) | 5 passed |
| drone_three_control | 23 passed |
| drone_three_px4_bridge | 34 passed |
| camera / mission / mapping / perception | some tests fail **by design**: they assert the original simulation config (topic names, IMU required, `require_vio` false, old floor height). The same code with the original config passes. Two further tests already fail in the untouched `~/vio_drone_three`. |

## Closed-loop synthetic test (`tests/run_synthetic.sh`)
The rig fakes only what the VIO and camera would provide: a depth image of a 7.5 x 5 m room with a 0.6 m pillar at (2.2, 0),
the `/vio/status` JSON, the TF chain, and a drone that follows `/planner/local_trajectory`.
The real mapping, global planner, local planner, perception, VOA and vio_adapter nodes run unmodified.

| scenario | result |
|---|---|
| goal (3.6, -1.2) behind the pillar | **reached**, `GOAL_REACHED` hold, pillar clearance 0.42-0.46 m (limit 0.40 m) |
| same + person crossing 0.7-0.8 m in front | perception **tracked it as moving** (`dyn_tracks_seen=1`); drone held the goal, sidestep only 0.10 m, person passed 0.5 m away. Sidestep behaviour is **not demonstrated**. |
| goal (4.2, 0) in the pillar's shadow | reached in 3/3 runs once the frame-skip problem of the rig was removed. |
| goal (2, 2) | bad test point (0.5 m from a wall); got within 0.48 m. |

Rig-only workarounds (not in the product config): depth rendered at 320x180, 15 Hz; test copy of the config sets camera fps to 10;
each image is stamped with a pose 0.4 s old so its TF has arrived.

## Code that is NOT modified
`drone_three_planner`, `drone_three_perception`, `drone_three_mapping`, `drone_three_control` are byte-identical to `~/vio_drone_three` (checked with `diff -rq`).
Only integration edits exist: mission manager reads `vio_status_topic`, PX4 bridge log line, config values (topics, `require_vio*`, floor height, stride), see README.
(Earlier experiments with TF listener threads and local-planner evasion changes were REVERTED at the user's request.)

## Known limitations seen in the synthetic rig (planner code unchanged)
- Mapping skipped many frames when TF arrived late (VIO TF is 400 Hz into a single-threaded Python node). Check `/mapping/map_status` `frames_skipped_tf` on first bring-up.
- A person who walks straight at a held drone is recognised late (front camera, track confirmation) and may still reach it; this was NOT solved.

## Still open
- Live camera + OpenVINS + nav together (CPU headroom with RViz).
- Camera 10 deg tilt / `base_link` is the IMU frame: affects `px4_vio_bridge` body frame (README caveats).
- XRCE link to the Pixhawk (original real drone used MAVLink).
- `floor_z_m = -0.105` assumes the old measured height; re-measure.
- Takeoff-on-goal with PX4=1 is untested on the real vehicle (mission manager + PX4 not flown).
- Rear camera (`REAR=1`) written but untested.
