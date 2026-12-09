# MIT-mode command for one tick. Sent by an out-of-process policy and consumed
# by RemotePolicyController. Per-joint actuator torque on the hardware side is
#   tau = stiffness * (position - q) + damping * (velocity - qdot) + effort
# Frozen once a trained policy depends on the schema (see AGENTS.md).

std_msgs/Header header

# Joint names, in the order the policy emits them. RemotePolicyController
# rejects the message if these don't match its claimed-interface order.
string[] joint_names

# Per-joint command components. All arrays MUST be the same length as
# joint_names. Send zeros for components the policy does not drive.
float64[] position
float64[] velocity
float64[] effort
float64[] stiffness
float64[] damping
