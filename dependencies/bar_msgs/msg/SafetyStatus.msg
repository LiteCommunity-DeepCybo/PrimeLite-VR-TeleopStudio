# Layered safety telemetry. Any hardware plugin or controller may publish this
# on /safety_status (RELIABLE QoS). mode_manager forces a DAMP transition on
# any non-OK level, falling back to ZERO_TORQUE if damping cannot be applied.

std_msgs/Header header

uint8 OK       = 0
uint8 WARNING  = 1  # degraded but commands still being honored
uint8 FAULT    = 2  # commands no longer guaranteed; transition recommended
uint8 CRITICAL = 3  # immediate fault fallback required

uint8 level

# Originating component, e.g. "bar_robstride/can0" or "rl_policy_controller".
string source

# Bitmask. The 6 common bits below are stable across hardware plugins so
# diagnostic tooling (and selective-recovery logic) has a uniform vocabulary.
# Plugin-specific fault classes may use the upper bits, documented in the
# publishing component's docs — no bar_msgs rev needed for those.
#
# Bit positions are spelled out explicitly because the .msg IDL only accepts
# integer literals; conceptually each value is `1 << N`.
uint32 FLAG_BUS_OFF           = 1   # 1 << 0  — CAN/EtherCAT link in bus-off
uint32 FLAG_RX_TIMEOUT        = 2   # 1 << 1  — actuator state stale past deadline
uint32 FLAG_TX_QUEUE_OVERRUN  = 4   # 1 << 2  — outbound ring or kernel qdisc full
uint32 FLAG_MOTOR_FAULT       = 8   # 1 << 3  — actuator firmware reported a fault
uint32 FLAG_TEMPERATURE_LIMIT = 16  # 1 << 4  — over-temperature on the actuator
uint32 FLAG_INVALID_FRAME     = 32  # 1 << 5  — undecodable frame on the wire

uint32 flags

string message
