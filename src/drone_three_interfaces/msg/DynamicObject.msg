# A tracked moving object (constant-velocity Kalman filter, map frame).
uint32 id
uint8 TENTATIVE = 0
uint8 CONFIRMED = 1
uint8 state
geometry_msgs/Point center
geometry_msgs/Vector3 velocity
float32[3] position_std             # 1-sigma [m]
float32[3] velocity_std             # 1-sigma [m/s]
float32 speed
float32 radius                      # bounding radius [m] (from cluster extent)
uint32 hits
float32 age_s
float32 time_since_seen_s           # >0 while the track is coasting (prediction only)
float32 confidence                  # 0..1 heuristic from hits, coasting and velocity uncertainty
bool is_moving                      # speed above threshold with small enough velocity uncertainty
