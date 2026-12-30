# One tracked glass panel (map frame). A panel is reported as soon as it is suspected; `prohibited` says whether the planner/map must treat it as blocked.
# Glass detection is a best-effort vision subsystem: GLASS detection is NOT guaranteed (see docs/GLASS_DETECTION.md).
uint32 id
uint8 CANDIDATE = 0
uint8 CONFIRMED = 1
uint8 state
string kind                         # glass_window | glass_door | transparent_partition | transparent_panel   (HEURISTIC from size/height; reflective surfaces are not distinguished)
float32 confidence                  # sigmoid(log-odds), heuristic - not calibrated
float32 log_odds
geometry_msgs/Point center
geometry_msgs/Vector3 normal        # unit horizontal normal
float32 width
float32 height
geometry_msgs/Point[4] corners
bool prohibited                     # true => occupied/prohibited slab published in /perception/glass_prohibited and applied to the map
uint32 hits
uint32 misses
string cameras                      # cameras that contributed, comma separated
float32 rgb_probability             # best RGB-classifier region probability seen (0 if no model)
bool planar_boundary                # at least one observation had a planar depth boundary (position from depth) - otherwise the plane is a camera-facing guess
float32 age_s
float32 time_since_seen_s
