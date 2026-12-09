# Five-mode FSM telemetry published by mode_manager at tick rate (default 50 Hz).
# Only one of these modes corresponds to an active controller at a time;
# joint_state_broadcaster runs alongside.

std_msgs/Header header

uint8 ZERO_TORQUE = 0
uint8 DAMPING     = 1
uint8 STANDBY     = 2
uint8 LOCOMOTION  = 3
uint8 REMOTE      = 4

uint8 mode

# The pluginlib controller name that mode_manager activated for this mode.
# Mirrors the controller_manager spawn name (e.g. "damping_controller").
string controller_name

# Human-readable status. Carries the rejection reason when a requested
# intent is denied (e.g. "QUIT rejected from LOCOMOTION; DAMP first").
string status_message
