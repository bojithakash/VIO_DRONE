# One obstacle cluster seen in the CURRENT scan of one camera (map frame). Not a persistent identity: use DynamicObject ids for tracking.
geometry_msgs/Point center
geometry_msgs/Vector3 size          # axis-aligned bounding-box extents [m]
float32 range_m                     # distance from the drone to the cluster centre
string camera                       # front_camera | rear_camera
uint32 num_points
bool is_dynamic                     # matched to a CONFIRMED moving track
uint32 track_id                     # 0 if none
geometry_msgs/Vector3 velocity      # of the matched track, else zero
