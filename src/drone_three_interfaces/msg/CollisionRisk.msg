# Risk of the drone's predicted path meeting the tracked moving objects. level is the maximum over objects.
std_msgs/Header header
uint8 NONE = 0
uint8 LOW = 1
uint8 MEDIUM = 2
uint8 HIGH = 3
uint8 level
float32 probability                 # max over horizon of the Gaussian overlap probability (heuristic, not calibrated)
float32 time_to_collision_s         # first time the NOMINAL separation < drone+object radius; +inf if none within horizon
float32 min_separation_m            # minimum nominal centre distance over the horizon minus both radii (negative = overlap)
float32 time_of_min_separation_s
uint32 object_id
geometry_msgs/Point object_at_closest
geometry_msgs/Point drone_at_closest
bool ego_velocity_valid             # false => ego motion unknown, drone assumed stationary (risk may be underestimated)
uint32 objects_considered
string reason
