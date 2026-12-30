# State of the ROS <-> PX4 bridge (/px4_bridge/status), 10 Hz. Everything here is read back from PX4 or computed by the bridge; nothing is assumed.
std_msgs/Header header
bool px4_connected                 # fresh vehicle_status AND vehicle_local_position received
float32 status_age_s
bool armed
bool landed
bool offboard_active               # PX4 nav_state == OFFBOARD
uint8 nav_state
bool failsafe                      # PX4 reports a failsafe
bool pre_flight_checks_pass
bool local_position_valid          # xy, z and both velocities valid (heading is reported separately)
bool heading_good_for_control      # EKF2 yaw final alignment; commonly false on the ground until after take-off. Reported, NOT gated: PX4's own arming checks decide arming
string bridge_mode                 # IDLE HOLD TAKEOFF FOLLOW LAND DISARM (what the bridge is doing, after watchdog overrides)
string watchdog                    # '' or the active override reason (command stream lost, trajectory stale, ...)
float32 command_age_s              # age of the newest FlightCommand
float32 trajectory_age_s           # age of the newest LocalTrajectory (inf if none)
bool takeoff_done
bool frame_aligned                 # map<->PX4 local frame alignment fitted
float32 frame_residual_m           # |PX4 position - aligned map position| (horizontal, vertical max): large = the two estimates disagree
float32 setpoint_rate_hz
bool clamped                       # envelope clamp active on the last setpoint
string last_command_result         # e.g. 'arm: sent', 'arm: refused (pre-flight checks failing)'
float32 battery_remaining          # 0..1, -1 unknown
uint8 battery_warning
float32 altitude_m                 # map-frame height of the vehicle
