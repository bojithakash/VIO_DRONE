# One matched colour + depth pair. Header-only on purpose (no pixel copy: cheap on the ARM companion computer).
# Timestamps are the ORIGINAL sensor stamps, untouched. Consumers that need the pixels subscribe to the camera topics
# and match on these stamps, or use message_filters themselves.
std_msgs/Header header         # stamp = colour stamp, frame_id = colour optical frame
string camera_name
builtin_interfaces/Time color_stamp
builtin_interfaces/Time depth_stamp
float32 skew_s                 # |colour - depth|
