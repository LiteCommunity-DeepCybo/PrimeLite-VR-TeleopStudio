# Atomic, freshly acquired VR input. The bridge MUST NOT re-stamp cached SDK data.
# header.stamp is ROS time backdated by conservative source age, including
# native cache age or device-clock uncertainty. frame_id names the operator
# reference plus persistent session/epoch, expressed in lite_urdf/world_root axes:
# X left, Y back, Z up. The origin remains device-relative, not a world_root TF pose.
# Pose translation is in meters; orientation uses ROS xyzw quaternion ordering.
# X/A are independent hold-to-follow clutches; release holds the current arm pose.
# Y/B are button levels; the core starts that arm's staged return on a rising edge.
# Both arms may return concurrently; X/A cancels only the corresponding arm's return.
# Grippers hold during return. This is not a collision-checked trajectory.
# PICO and Quest may freeze a different reference for each hand; header.frame_id is a
# control-session identity, not a shared TF parent for both hand poses.
std_msgs/Header header
geometry_msgs/Pose left_pose
geometry_msgs/Pose right_pose
bool left_valid
bool right_valid
bool left_follow
bool right_follow
bool left_reset
bool right_reset
# Trigger opens and grip closes independently of X/A; pressing both holds.
# Analog values must be finite and in [0, 1].
float64 left_trigger
float64 right_trigger
float64 left_grip
float64 right_grip

# Optional headset 6DoF telemetry, separate from the hand control reference.
# head_pose is expressed in the device tracking origin, with the same X-left,
# Y-back, Z-up axes, meters and xyzw quaternion convention as the hand poses.
# Hands may be head-relative or clutch-frozen; head_header is the authoritative
# frame/time for head_pose. Never interpret head_pose using header.frame_id.
# Head updates never re-stamp cached valid hand poses or refresh their watchdog.
# Head-only Quest packets may advance header.stamp but mark both hands invalid.
# Invalid/unavailable tracking (including a legacy Quest APK) sets head_valid
# false. Ignore head_pose in that case. The independent vr/head_pose topic
# publishes fresh valid geometry_msgs/PoseStamped samples, even without hands.
std_msgs/Header head_header
geometry_msgs/Pose head_pose
bool head_valid
