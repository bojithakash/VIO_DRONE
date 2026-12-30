# Output of the local (MPPI) trajectory planner, map frame. Index 0 is the state NOW (header.stamp); index k is k*dt later.
# Every published trajectory is a re-simulated, verified-feasible rollout (collision-free incl. unknown space, braking-distance invariant, within the dynamic limits);
# if none exists the planner publishes a full-brake trajectory with status BRAKING / STOPPED and a reason. Consumers must honour `status`.
std_msgs/Header header
float32 dt
geometry_msgs/Point[] positions
geometry_msgs/Vector3[] velocities
geometry_msgs/Vector3[] accelerations
float32[] yaws
uint8 OK = 0
uint8 BRAKING = 1                   # no feasible tracking trajectory: full-brake trajectory (still collision-free from the current state)
uint8 NO_REFERENCE = 2              # no global path: hold/brake
uint8 NO_MAP = 3
uint8 STALE_MAP = 4
uint8 NO_STATE = 5
uint8 STATE_UNSAFE = 6              # the vehicle is already closer to an obstacle/unknown space than allowed: brake and report
uint8 GOAL_REACHED = 7
uint8 SENSOR_STOP = 8               # speed governor demands zero speed (e.g. VIO lost, both cameras lost)
uint8 status
string reason
float32 speed_cap                   # current governor cap [m/s]
string speed_cap_reasons            # comma separated active limiters
float32 braking_distance            # at the current speed, with the configured deceleration and reaction time [m]
float32 min_clearance               # smallest distance to obstacle/unknown surfaces along the published trajectory (beyond the vehicle radius) [m]
float32 cost
uint32 feasible_samples
uint32 samples
float32 compute_ms
