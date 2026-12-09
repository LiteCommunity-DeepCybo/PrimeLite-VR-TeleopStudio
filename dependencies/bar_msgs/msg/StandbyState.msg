# Published by StandbyController on ~/state with TRANSIENT_LOCAL (latched) QoS
# so a late-joining mode_manager immediately sees the most recent value and
# can correctly gate the START intent on is_finished.

std_msgs/Header header

# Index of the segment currently being interpolated, [0, total_segments).
uint32 current_segment
uint32 total_segments

# Progress through the *current* segment, [0.0, 1.0].
float64 progress

# True once the final pose in the sequence has been reached and gains have
# fully ramped to their target values.
bool is_finished
