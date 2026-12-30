# Bottom-facing optical flow (H-Flow)

**Who uses it:** the Pixhawk. The module is wired to the flight controller and PX4's EKF2 fuses it (velocity / ground-relative motion when the VIO is weak, low-height hover).
The VIO, mapping, planners and mission manager do **not** use it and were not changed.

**What drone_1.5.2 adds**
- `config/px4_hflow.params` - parameters to enable it (import in QGroundControl, then reboot the Pixhawk). Not applied automatically.
  Measure and set the sensor offset (`EKF2_OF_POS_X/Y/Z`) and check `SENS_FLOW_ROT` for how the module is mounted.
- `hflow_monitor_node` (started with `PX4=1`) - read-only. Publishes `/hflow/status` (JSON: flow seen, rate, quality, distance) from `/fmu/out/vehicle_optical_flow`
  and `/fmu/out/distance_sensor`. After 20 s without data it warns. If PX4 does not export those topics over XRCE (depends on the firmware's `dds_topics.yaml`),
  use QGC > Analyze / MAVLink inspector instead; the flight is not affected either way.

**In the simulation** (`./run_sim.sh`) the synthetic drone publishes the same two PX4 topics (flow + ground distance from its simulated height) and the monitor runs, so `ros2 topic echo /hflow/status` works there too.

**Before flight (props off):** your saved snapshot `~/params/d1 params.params` has `EKF2_OF_CTRL=0`, `EKF2_RNG_CTRL=0` and `EKF2_EV_CTRL=0`, i.e. flow, range and
vision fusion all off. Confirm what the vehicle really has, enable flow, and enable vision fusion for the VIO (see the commented lines in the params file).
Not tested: no Pixhawk or flow module was available.
