# State of the visual-inertial odometry (published on /vio/status by the VIO adapter).
# Anything other than TRACKING means: do not fly aggressively; LOST means the pose must not be used and there must be NO blind navigation.
std_msgs/Header header
string backend                 # e.g. openvins
uint8 UNINITIALIZED = 0        # no estimate yet (waiting for sensors / motion for initialisation)
uint8 TRACKING = 1             # healthy: enough features, small covariance, steady rate
uint8 DEGRADED = 2             # estimate exists but confidence is reduced (few features, growing covariance, low rate)
uint8 LOST = 3                 # estimate must not be used (silent, NaN, implausible, covariance blown up, jump)
uint8 RECOVERING = 4           # output is back after LOST but the hold time has not elapsed
uint8 state
string state_name
string reason
float32 tracking_quality       # 0 (useless) .. 1 (excellent): minimum of the feature, covariance and rate scores
uint32 features_tracked        # features currently used by the filter (MSCKF + SLAM)
float32 odom_rate_hz
float32 odom_age_s             # clock time since the newest odometry message
float32 position_std_m         # sqrt of the largest diagonal position covariance
float32 orientation_std_rad
float32 speed_m_s
uint32 reset_counter           # increments whenever the VIO world frame is re-initialised or the pose jumps (frames before/after are NOT comparable)
bool pose_usable               # TRACKING or DEGRADED: the pose may be consumed (with caution when DEGRADED)
