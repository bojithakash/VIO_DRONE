# Status of the common 3D map (/mapping/map_status). Published by mapping_node at 1 Hz.
# state: OK = every enabled camera integrated recently; DEGRADED = at least one enabled camera is not contributing (see reason); ERROR = no camera contributes / no pose.
std_msgs/Header header
uint8 OK = 0
uint8 DEGRADED = 1
uint8 ERROR = 2
uint8 state
string reason

string frame_id
float32 resolution_m
float32[3] window_min_m              # map-frame corner of the bounded window
float32[3] window_max_m
uint32 memory_bytes                  # size of the voxel array (hard bound)
uint32 occupied_voxels
uint32 free_voxels
uint32 unknown_voxels
uint32 scrolls                       # window re-centrings so far

# per camera, parallel arrays (index i = camera_names[i])
string[] camera_names
string[] camera_health               # last CameraHealth state name seen on /<camera>/health ("" if none)
uint32[] frames_integrated
uint32[] frames_skipped_health       # skipped because the camera was STALE/LOST/RECOVERING/STARTING
uint32[] frames_skipped_tf           # no pose/extrinsic for the frame stamp (never integrated with a guessed pose)
uint32[] frames_skipped_old          # frame older than max_pose_age
float32[] last_valid_depth_fraction
float32[] last_points_used
float32[] last_age_s                 # now - stamp of the last integrated frame (NaN if none)
float32 integrate_ms_mean
float32 integrate_ms_max
