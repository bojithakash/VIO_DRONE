# Health of ONE camera (front_camera / rear_camera are monitored independently). Published by camera_sync_node on /<camera>/health.
# Consumers (mission manager, planner speed governor) must treat anything other than OK as "do not rely on this camera at full confidence":
#   OK          all required streams fresh, rates/timestamps/depth content normal, recovery hold elapsed
#   DEGRADED    data flows but quality is reduced (see reason): low rate, dropped frames, timestamp anomaly, blind/low-content depth, bad sync, optional stream missing
#   STALE       a required stream has not delivered a frame for longer than stale_timeout
#   LOST        a required stream has been silent longer than lost_timeout (or never started): treat the camera as failed
#   RECOVERING  data is flowing again after STALE/LOST but the recovery hold has not elapsed: NOT yet trustworthy
#   STARTING    waiting for the first frames (inside startup_timeout)
std_msgs/Header header
string camera_name

uint8 STARTING = 0
uint8 OK = 1
uint8 DEGRADED = 2
uint8 STALE = 3
uint8 LOST = 4
uint8 RECOVERING = 5
uint8 state
string state_name
string reason                  # human readable; empty when OK

bool data_flowing              # state is OK or DEGRADED
bool color_ok
bool depth_ok
bool imu_ok
bool imu_required

float32 color_fps
float32 depth_fps
float32 imu_hz
float32 color_age_s            # clock time since the newest colour frame arrived (inf if never)
float32 depth_age_s
float32 imu_age_s

uint32 color_dropped_frames    # cumulative, from gaps in header stamps
uint32 depth_dropped_frames
uint32 drops_in_window         # drops in the last drop_window_s (colour + depth)
uint32 timestamp_anomalies     # cumulative: non-monotonic, in the future, or implausibly old
uint32 stale_events            # number of transitions into STALE/LOST
float32 valid_depth_fraction   # fraction of finite, >0 depth pixels in the newest depth frame (subsampled); -1 if unknown
float32 sync_skew_s            # |t_colour - t_depth| of the newest matched pair (-1 if none)
uint32 synced_pairs            # cumulative matched colour+depth pairs
float32 recovery_remaining_s   # > 0 while RECOVERING
