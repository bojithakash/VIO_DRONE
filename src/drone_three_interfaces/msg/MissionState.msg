# Mission state machine output (/mission/state), 10 Hz and on every transition.
std_msgs/Header header
string state
string previous_state
string last_event                  # event that caused the last transition
string reason
float32 time_in_state_s
uint32 transitions
bool airborne
string localization_source         # 'vio' or 'px4_ekf2_bringup' (PX4's own estimate: NOT GPS-denied VIO; never silently the same thing)
bool localization_ok
string front_camera
string rear_camera
bool map_fresh
string planner_status              # last LocalTrajectory status name
string speed_cap_reasons
uint8 command_mode                 # FlightCommand.mode currently requested
string blocking                    # what currently prevents PRE_FLIGHT_CHECK/ARM (empty when nothing)
