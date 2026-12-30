std_msgs/Header header
drone_three_interfaces/GlassDetection[] detections
bool rgb_model_loaded               # false => the learned RGB cue is missing: GLASS labels need frame evidence; consumers must treat glass perception as degraded
string degraded_reason
uint32 frames_processed
uint32 frames_skipped_tf
uint32 frames_skipped_health
