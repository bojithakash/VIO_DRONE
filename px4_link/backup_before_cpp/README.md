# px4_link: VIO -> PX4 (NED), the same files in SITL and on the real Pixhawk

    vio_test VIO (unchanged) -> /vio/odometry -> px4_vision_bridge.py -> /fmu/in/vehicle_visual_odometry (NED / FRD) -> PX4 EKF2
    navigation (unchanged)   -> px4_bridge    -> /fmu/in/trajectory_setpoint (NED)                                    -> PX4 offboard

NED = (y_map, x_map, -z_map), yaw_ned = 90 deg - yaw_map. Heading is relative to the start direction, not to true north.
Frames: `map -> odom -> vio_imu_link -> { camera_link , base_link }`; base_link = level drone centre (Pixhawk), camera in front, 10 deg down.

| file | purpose |
|---|---|
| mount.yaml | position and tilt of the D435i on the drone. **Measure for the real drone.** |
| px4_vision_bridge.py | drone152_bringup's vision bridge + removal of the camera tilt |
| body_frame.py, vio_front_px4.launch.py | base_link = drone centre, without editing vio_test |
| pixhawk_vio.params | PX4 parameters for QGroundControl |

## SITL
`./run_sitl.sh up empty_room` | `status` | `down`. Uses the installed PX4 in ~/px4-sim (not modified, not rebuilt).

## Real Pixhawk (NOT tested on hardware; props OFF first)
1. The firmware must match px4_msgs (v1.17; topics ending in `_v1`). Save your present parameters.
2. Measure mount.yaml; put the same numbers (y, z negated) into EKF2_EV_POS_*; load pixhawk_vio.params in QGC; reboot. It moves TELEM2 from MAVLink to uXRCE-DDS.
3. `PX4=1 AUTOSTART_ON_GOAL=false ./run_drone.sh` (PX4_PORT, PX4_BAUD as wired).
4. Carry the drone by hand and compare `/vision_bridge/status` (ned_m) with PX4's local position in QGC. Forward at the start = x (map) = East; left = North; up = negative Down. Level drone => roll and pitch about 0, not 10 deg.
5. `REAR=1` is not adapted to the new base_link: its static transform assumes base_link = front camera.
