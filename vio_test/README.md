# D435i stereo-inertial VIO for the Radxa Q6A drone (ROS 2 Jazzy)

Low-CPU stereo visual-inertial odometry plus a light 2D/3D mapper. Input is the D435i's two IR cameras and its IMU.
Output is REP-103 odometry at IMU rate, one consistent TF tree, a validity/status signal, and an optional PX4
external-vision bridge.

Everything lives in this folder: `ws/` is a colcon workspace.

```
ws/src/
  open_vins/       upstream OpenVINS, pinned to commit 6948812 + 3-line Jazzy patch (vio_bringup/config/openvins_jazzy.patch)
  vio_bringup/     launch, D435i/OpenVINS config, calibration generator, RViz, run/stop scripts
  vio_core/        vio_guard (C++): validation, ROS conventions, the only odom->base_link TF, status, recovery
  vio_mapper/      C++ depth+TF mapper (3D point cloud + 2D occupancy grid) and emitter_splitter
  vio_validation/  stream_check, drift_check, motion_test, cpu_monitor, imu_allan
  px4_vio_bridge/  optional stage H: /vio/odometry -> /fmu/in/vehicle_visual_odometry
setup_q6a.sh       reproduce the workspace on the Q6A (apt deps, udev, pinned OpenVINS + patch, gentle build)
```

## 1. Why OpenVINS (MSCKF), and not VINS-Fusion or cuVSLAM

| | OpenVINS (chosen) | VINS-Fusion | Isaac ROS cuVSLAM |
|---|---|---|---|
| Runs on Q6A | yes, CPU only | yes, CPU only | **no** (needs NVIDIA CUDA) |
| ROS 2 | official ROS 2 node, **built and run here on Jazzy** after a 3-line header patch | ROS 1 upstream; ROS 2 forks are unofficial and Foxy/Humble-era | n/a |
| Estimator | EKF (MSCKF): cost per frame is bounded | Ceres sliding-window optimisation: heavier and spiky | GPU |
| Stereo + IMU, tightly coupled | yes | yes | yes |
| Online camera-IMU extrinsic + time-offset calibration | yes (enabled) | yes | n/a |
| Zero-velocity updates (still on the ground) | yes (enabled) | no | |
| Odometry output rate | IMU rate (400 Hz) via fast propagation | camera rate (plus IMU-rate propagation) | |

VINS-Fusion's loop closure was not needed for local odometry and costs CPU. The 20–30 % CPU budget is the main reason
for choosing a filter over an optimiser.

### Patches to upstream OpenVINS (all in `vio_bringup/config/openvins_jazzy.patch`)
1. `ROS2Visualizer.h`, `ROSVisualizerHelper.h`: `image_transport.h` and `tf2_geometry_msgs.h` no longer exist on Jazzy,
   so they are switched to the `.hpp` headers. These are the actual build errors seen here.
2. `VioManager.h` `initialized()`: upstream also required `timelastupdate != -1`, which is set only after the first full
   visual update. While the camera is still, every frame takes the zero-velocity (ZUPT) path, so **upstream publishes no
   odometry and no TF until the camera moves**. That is wrong for a drone waiting on the ground. Patched to
   `return is_initialized_vio;`. Found by live test: initialised, yet zero messages on `/ov_msckf/*`.

## 2. Install and build

On this laptop it is already built. On the Q6A:
```bash
cd ~/vio_test && bash setup_q6a.sh
```
Manual build (gentle: full parallel builds froze the 14 GB dev laptop; a 6 GB board will fare worse):
```bash
cd ~/vio_test/ws && source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j2 colcon build --symlink-install --executor sequential --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 3. Run (single command)

```bash
~/vio_test/ws/src/vio_bringup/scripts/run_vio.sh                      # camera + VIO
~/vio_test/ws/src/vio_bringup/scripts/run_vio.sh mapping:=true rviz:=true
~/vio_test/ws/src/vio_bringup/scripts/stop_vio.sh                     # stop everything
```
That is `ros2 launch vio_bringup vio.launch.py [args]`. Main arguments:

| arg | default | meaning |
|---|---|---|
| `fps` | 60 | IR fps (D435i at 640x360: 6/15/30/60/90) |
| `track_hz` | 30 | OpenVINS tracking rate (≤ fps). The IMU (400 Hz) fills the gaps; raise it for faster motion if CPU allows |
| `imu_hz` | 400 | gyro and accel rate (this unit: gyro 200/400, accel 100/200/400) |
| `emitter` | 0 | 0 = projector off (validated); `alternate` = per-frame toggle for dense mapping depth (untested live) |
| `auto_exposure` / `exposure_us` / `gain` | true / 4000 / 48 | manual short exposure for fast motion (section 7) |
| `mapping` | false | depth stream + `vio_mapper` |
| `vio_cpus` | "" | `taskset` list for OpenVINS (Q6A big cores are e.g. `4-6`) |
| `auto_restart` | true | guard restarts OpenVINS after 3 s LOST and splices the new run onto the old pose |

**Initialisation:** keep the camera (drone) still for about 1 s after start. OpenVINS does a static, gravity-aligned
initialisation, then ZUPT holds it while still. Dynamic (in-motion) initialisation is also enabled
(`init_dyn_use: true`), which is what lets the auto-restart recover in the air.

## 4. Outputs

| topic | type | rate (measured) | notes |
|---|---|---|---|
| `/vio/odometry` | nav_msgs/Odometry | 400 Hz | `odom` → `base_link`; twist in `base_link` (FLU); covariance from the filter, ×10 when DEGRADED; **not published while LOST** |
| `/vio/pose` | geometry_msgs/PoseStamped | 400 Hz | |
| `/vio/path` | nav_msgs/Path | 5 Hz | |
| `/vio/status` | std_msgs/String (JSON) | 10 Hz | `state` INITIALIZING/OK/DEGRADED/LOST, `reason`, `features`, `odom_rate_hz`, `publish_age_ms`, `epoch`, `restarts` |
| `/vio/valid` | std_msgs/Bool | 10 Hz | true in OK/DEGRADED |
| `/vio/map_cloud` | sensor_msgs/PointCloud2 | 1 Hz | `mapping:=true`; 10 cm voxels, in `odom` |
| `/vio/map_2d` | nav_msgs/OccupancyGrid | 1 Hz | `mapping:=true`; 10 cm cells, 40×40 m, height slice −0.3…+0.5 m around base_link |
| `/ov_msckf/*` | | | raw OpenVINS (debug) |

**TF tree** (one publisher per edge, no conflicts; OpenVINS' own TF is disabled):
```
map --(static identity, vio_guard)--> odom --(vio_guard, 400 Hz)--> base_link --(static, from calibration)--> camera_link
camera_link --> camera_infra1/2_frame, *_optical_frame, camera_imu_optical_frame ... (realsense driver, static)
```
`base_link` = IMU origin with FLU axes. While LOST the guard keeps re-sending the last valid `odom→base_link` at
50 Hz so TF lookups never fail, but `/vio/odometry` stops and `/vio/valid` is false. Consumers must check validity.

**What the pose means:** LOCAL odometry. `odom` is gravity-aligned (z up) and its yaw is arbitrary (set at init).
It drifts with distance and has no loop closure and no global or GPS reference. `map→odom` is identity, a
placeholder for a future global correction.

## 5. Calibration

Generated **from this unit** (serial 261222076604) by `gen_calibration.py`, which reads the driver's `camera_info` and
the factory extrinsics topics:

| value | source | this unit |
|---|---|---|
| IR intrinsics (640x360) | factory, `infra1/camera_info` | fx = fy = 320.789, cx = 323.695, cy = 181.430, distortion 0 (rectified) |
| stereo baseline | factory, `extrinsics/depth_to_infra2` | 50.08 mm |
| IMU→camera rotation | factory, `extrinsics/depth_to_gyro` | identity |
| IMU→camera translation | factory | p_gyro = p_cam + (−5.52, 5.10, 11.74) mm |
| camera/IMU time offset | **estimated online** (starts at 0) | |
| IMU noise / random walk | **not available from the device**: BMI085-datasheet-derived starting values, inflated | gyro 3e-4 rad/s/√Hz, 3e-5 rad/s²/√Hz; accel 3e-3 m/s²/√Hz, 1e-3 m/s³/√Hz |

Must be measured separately for best accuracy:
* **IMU noise:** `ros2 run vio_validation imu_allan --duration 7200` with the camera still for 2 h, then put the values
  in `config/d435i/kalibr_imu_chain.yaml` (white noise ×2, random walk ×10 for flight vibration).
* **Camera-IMU extrinsics/time offset:** OpenVINS refines both online. For a fixed, verified value run Kalibr
  (`kalibr_calibrate_imu_camera`) with an AprilGrid.
* Regenerate after changing resolution, or on another unit: start the driver with the profile you want, then
  `ros2 run vio_bringup gen_calibration.py --out ~/vio_test/ws/src/vio_bringup/config/d435i`.

Conventions verified: realsense extrinsics are `p_to = R·p_from + t` with a column-major R. OpenVINS wants
`T_cam_imu` (IMU→camera). The IMU data comes in `camera_imu_optical_frame` (x right, y down, z forward).

## 6. Validation and benchmark (measured on the dev laptop, real D435i)

Hardware: **AMD Ryzen 7 PRO 5850U laptop (x86, 16 threads)**. **Not the Q6A.** The Q6A numbers must be measured
there with the same tools; section 6.3 gives the expected scaling.

### Tests 1–2: camera, rates, sync (`ros2 run vio_validation stream_check`)
```
infra1  rate= 59.91 Hz  dt med/max= 16.69/16.69 ms  gaps=0 non-monotonic=0  driver->rx 9.2 ms
infra2  rate= 59.91 Hz  dt med/max= 16.69/16.69 ms  gaps=0 non-monotonic=0
imu     rate=399.55 Hz  dt med/max=  2.50/ 2.50 ms  gaps=0 non-monotonic=0  driver->rx 0.8 ms
stereo L-R stamp offset: median 0.000 ms, max 0.000 ms (hardware-synchronised pair)
images bracketed by IMU samples: 100 %; nearest IMU sample to image: median 1.25 ms
```
### Tests 3–4: initialisation + static drift (`drift_check`, camera on the desk)
* Stationary init succeeded (gravity aligned), state OK.
* 45 s: end displacement **0.01 cm**, jitter box 0.10×0.12×0.07 mm, yaw change **0.01°**, output 400.0 Hz, publish age 0.8–2.4 ms.
* Caveat: when still, ZUPT pins the state, so this shows a stable, non-drifting rest state. It says nothing about drift
  while moving (see the motion test).

### Test 8: CPU / RAM (`cpu_monitor`)
| config | camera driver | OpenVINS | guard | mapper | total (1 core = 100 %) | of 16 threads | RSS |
|---|---|---|---|---|---|---|---|
| VIO, static, Python guard (first version) | 8.8 % | 31.8 % | **41 %** | – | 81 % | 5.1 % | 321 MB |
| VIO, static, **C++ guard** | 10.3 % | 35.7 % | 5.8 % | – | 52 % | 3.2 % | 280 MB |
| VIO + mapping, static | 13.8 % | 36.6 % | 5.6 % | 4.6 % | 61 % | 3.8 % | 311 MB |
| VIO + improved mapping (5 cm, stride 4), hand-held, RViz open | 16.8 % | 43.8 % | 6.8 % | 9.8 % | 77 % (+29 % RViz) | 4.8 % (+1.8 % RViz) | 561 MB incl. RViz |

Temperature 48–56 °C, no throttling seen on the laptop. The Python guard was ported to C++ after this measurement.

### Tests 5–7: hand-held motion (`motion_test` live + offline analysis of bag `bags/motion2`)
About 25 s of hand motion: slow translations on all axes, then rotations, then progressively faster shakes and yaw
flicks, then the camera put back on the start spot. The rest of the 150 s window was stationary.

| metric | result |
|---|---|
| time in state | **OK 94.3 %**, DEGRADED 5.2 %, LOST 0.5 % |
| LOST episodes | 2 (0.7 s and 0.1 s, both during the fastest shakes: "visual starvation"), both recovered **without** restarting the estimator (epoch 0) |
| fastest motion while publishing | 0.94 m/s, **5.8 rad/s (332 °/s)** |
| path / extent | 9.86 m path inside a 0.92 × 0.42 × 0.52 m box |
| return-to-start error | 12.5 cm (≈ 1.3 % of path; assumes the camera was put back exactly on the start spot) |
| rates during the run | odometry 397.7 Hz, IR 59.9 Hz, IMU 399.2 Hz |
| TF `odom→base_link` (separate 30 s live check) | 399.3 Hz, max receive gap 6 ms, header stamps 2.5 ms apart, none non-monotonic; held during LOST |

**Failure found and fixed by this test.** The first motion run diverged to −60 m. The launch went through
`rs_launch.py`, which **silently drops parameters not on its whitelist**, so `depth_module.emitter_enabled:=0` was
ignored and the dot projector stayed on (20 % of IR pixels saturated). The dots move with the camera, the visual
updates were rejected, and the filter dead-reckoned on the IMU. Fixes: the camera node is now launched directly
(projector verified off, 0 % saturated), and `vio_guard` declares LOST when it is moving with < 3 features for > 1 s
(the filter's covariance did not catch it).

**Exposure.** In the test room, auto exposure chose **15.4 ms at gain 222** (from the driver metadata). That is the
main cause of the DEGRADED periods during fast shakes. For flight use `auto_exposure:=false exposure_us:=3000..5000`
with a higher `gain`, or more light.

### Mapping (`mapping:=true`)
* Points, not voxels: one averaged point per 5 cm cell, coloured by IR brightness. 2D grid at 5 cm.
* Quality filters: depth range 0.2–2.5 m (tight spaces), flying-pixel rejection at depth edges, integration only while
  VIO is OK and angular rate is < 1.5 rad/s, at least 3 hits per point.
* RViz (`rviz:=true`): the view orbits around `odom`, so you can rotate, pan and zoom freely. It shows TF with names,
  the 2D map, the 3D cloud, the path, odometry covariance, SLAM features and the live tracking image.
  The `indexed_8bit_image` GLSL error printed by RViz on this Mesa/AMD GPU is a known cosmetic warning.
* Optional `emitter:=alternate`: the projector toggles per frame. `emitter_splitter` sends projector-off stereo pairs to
  OpenVINS (fps/2) and projector-on dense depth to the mapper (fps/2). This gives denser depth on plain walls.
  **It builds, but it has not been tested on the live camera yet**; the default (`emitter:=0`) is what was validated.


### 6.3 Expected on the Q6A (estimate, NOT measured)
QCS6490 has 1×A78 at 2.7 GHz, 3×A78 at 2.4 GHz and 4×A55. Per core, an A78 is roughly 0.5–0.7× a Zen 3 laptop core
on this kind of OpenCV/Eigen code. Applied to the numbers above, the stack should need roughly 1.0–1.6 A78 cores for
VIO at 30 Hz tracking. That is **about 12–20 % of the 8 cores** while static and more in motion. 20–30 % looks
reachable with `track_hz:=30`; `track_hz:=60` will probably exceed it. Measure on the board:
```bash
ros2 run vio_validation cpu_monitor --duration 120        # with the stack running
cat /sys/class/thermal/thermal_zone*/temp                 # throttling check (cpu_monitor also prints max temp + freq)
```

## 7. Fast motion: what is configured, what to tune
* Stereo IR at 60 fps, global shutter, hardware-synchronised (measured offset 0.000 ms). The emitter is off.
* IMU at 400 Hz (gyro and accel), united by linear interpolation; odometry propagated at 400 Hz between visual updates.
* KLT tracking with 180 points per camera on a 6×4 grid, FAST threshold 20, stereo constraints, MSCKF + 30 SLAM
  features, chi² outlier gating, FEJ.
* Online time-offset and extrinsic calibration.
* **Motion blur is the main limit.** Auto exposure in dim rooms gives 10–30 ms exposures, which blur under fast yaw.
  For flight use `auto_exposure:=false exposure_us:=2000..5000 gain:=32..96`, as short as the lighting allows.
  Check with `ros2 run rqt_image_view rqt_image_view /ov_msckf/trackhist`.
* Faster tracking: `fps:=90 track_hz:=60` costs about 2× OpenVINS CPU. Lower `num_pts` in
  `config/d435i/estimator_config.yaml` to pay for it.
* Vibration: soft-mount the camera. Inflate the IMU noise if the filter becomes overconfident (it shows up as LOST jumps).
* Failures are flagged, not hidden: speed > 15 m/s, rate > 20 rad/s, position jump > 40 m/s equivalent, pos σ > 2 m,
  or no estimate for 0.25 s → LOST. Fewer than 8 features or pos σ > 0.5 m → DEGRADED. Thresholds are `vio_guard` parameters.

## 8. PX4 (stage H, separate, only after the tests above pass)
`px4_vio_bridge` publishes `px4_msgs/VehicleOdometry` on `/fmu/in/vehicle_visual_odometry` at 50 Hz, only while
`/vio/valid` is true.
* Frames: `odom` (fwd-at-init/left/up) → `POSE_FRAME_FRD` (fwd-at-init/right/down). NED is not used because VIO
  heading has no north reference. `base_link` FLU → body FRD (q = F·R·F, F = diag(1,−1,−1)). Velocity is sent in
  `VELOCITY_FRAME_BODY_FRD`.
* `reset_counter` = guard `epoch` (increments when OpenVINS is restarted and spliced). `quality` is 100 when OK and
  30 when DEGRADED. Variances come from the filter covariance.
* Needs `px4_msgs` **matching your PX4 firmware branch** built in `ws/src`, plus `MicroXRCEAgent udp4 -p 8888` (SITL)
  or a serial agent (hardware).
* EKF2 parameters (PX4 ≥ 1.14): `EKF2_EV_CTRL` = 15 (pos+vel+yaw; start with 11 = horizontal pos+vel+yaw, no
  vertical, if you want baro height), `EKF2_HGT_REF` = Vision only if you trust VIO height, `EKF2_EV_DELAY` = measured
  latency (start at 10–20 ms), `EKF2_EV_POS_X/Y/Z` = IMU position in the body frame, `EKF2_EV_NOISE_MD` = 0 (use the
  message variances), and GPS disabled for indoor tests.
* Order: (1) SITL: run the bridge, check `listener vehicle_visual_odometry` and EKF2 `estimator_status` in the PX4 shell.
  (2) Hardware on the bench: props off, move by hand and compare the PX4 local position with `/vio/odometry`. (3) Then
  position-mode hover with a pilot ready to take over. Never command aggressive motion from VIO before these pass.

## 9. Troubleshooting
| symptom | cause / fix |
|---|---|
| `Device or resource busy` | another driver instance holds the camera: run `stop_vio.sh` |
| status stays INITIALIZING | not enough texture or features, or moving during start. Hold still, point at a textured scene, read `ros2 topic echo /vio/status` |
| nothing on `/ov_msckf/*` while still | you are running unpatched upstream OpenVINS: apply `openvins_jazzy.patch` |
| frequent LOST in fast motion | shorten the exposure, add light/texture, raise `track_hz`, check the IMU rate is 400 Hz (`stream_check`) |
| IMU 200/100 Hz instead of 400 | set `gyro_fps`/`accel_fps` (the launch does); defaults are 200/100 |
| build freezes the machine | build with `MAKEFLAGS=-j2 --parallel-workers 1` |
| map is sparse | emitter off means passive depth: map textured scenes, or try `emitter:=alternate` (untested live) |
| VIO diverges / runs away when moved | check the projector is really off: `ros2 param get /camera/camera depth_module.emitter_enabled` must be 0 |
| pose jumps after a restart | expected small discontinuity: the guard splices yaw and position only; `epoch` increments and PX4 sees `reset_counter` |

## 10. Limitations
* Measured on an x86 laptop, not the Q6A: Q6A CPU, thermal and latency numbers still have to be measured with `cpu_monitor`.
* IMU noise values are datasheet-derived starting values, not an Allan-variance result for this unit.
* Camera-IMU extrinsics are factory values refined online. No Kalibr run has been done.
* Local odometry only: drift grows with distance, and there is no loop closure or relocalisation. After a restart,
  continuity is approximate (yaw + translation splice).
* The 2D/3D map is accumulated from the drifting VIO pose: no map correction, no ray-cast clearing in 3D, 2D clearing only.
* `emitter:=alternate` is built but has not been tested on the live camera.
* Map quality was judged visually by the user (2D, 3D and TF looked right); there is no quantitative map-accuracy test.
* The PX4 bridge has been compile-checked only. SITL needs `px4_msgs` and PX4-Autopilot, which are not installed in this workspace yet.
