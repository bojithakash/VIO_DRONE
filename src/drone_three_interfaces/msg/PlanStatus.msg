# Outcome of the last global planning attempt (/navigation/plan_status). Only OK and PARTIAL plans are published/flown; PARTIAL never counts as reaching the goal.
std_msgs/Header header
uint8 OK = 0
uint8 NO_MAP = 1                    # no map received yet
uint8 STALE_MAP = 2                 # map older than max_map_age_s
uint8 NO_POSE = 3
uint8 START_BLOCKED = 4             # start cell is occupied/prohibited
uint8 GOAL_BLOCKED = 5              # goal is inside an inflated obstacle, prohibited glass region or outside flight height limits
uint8 GOAL_UNKNOWN = 6              # goal lies in unobserved space and unknown_policy is blocked
uint8 GOAL_OUTSIDE_WINDOW = 7
uint8 NO_PATH = 8                   # no collision-free path through observed free space
uint8 BAD_CONFIG = 9
uint8 PARTIAL = 10                   # goal not plannable (reason says why): path to the closest reachable OBSERVED free point instead; re-planned as the map grows
uint8 result
string reason
string algorithm
uint32 expanded_nodes
float32 planning_ms
float32 path_length_m
float32 min_clearance_m             # smallest distance from the path to any occupied cell
uint32 waypoints
uint32 replans
bool replanned_incrementally
string unknown_policy
