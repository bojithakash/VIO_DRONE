# Desired flight behaviour from the mission manager to the PX4 bridge. LEVEL-TRIGGERED: the mission manager publishes it continuously (5 Hz); the bridge acts on the
# latest value and retries arm/land/disarm itself, so a lost message cannot strand the vehicle. If this stream goes silent the bridge holds, then lands (autonomy-loss watchdog).
std_msgs/Header header
uint8 IDLE = 0             # stream a hold-here setpoint (needed so PX4 accepts OFFBOARD); no arming
uint8 HOLD = 1             # brake to a stop and hold position/yaw
uint8 TAKEOFF = 2          # climb at the configured rate to takeoff_altitude_m above the take-off point
uint8 FOLLOW = 3           # track /planner/local_trajectory (falls back to brake-and-hold when it is stale or unusable)
uint8 LAND = 4             # PX4 native NAV_LAND (the autopilot lands the vehicle)
uint8 DISARM = 5           # disarm once PX4 reports landed
uint8 mode
bool arm                   # true: engage OFFBOARD and arm (refused, with a reason, unless PX4 pre-flight checks and local position are valid)
float32 takeoff_altitude_m # map-frame height above the take-off point for mode TAKEOFF
string reason              # why the manager wants this (logged by the bridge)
