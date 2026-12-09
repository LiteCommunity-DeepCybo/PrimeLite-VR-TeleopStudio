#!/usr/bin/env python3
"""
Master-slave bilateral teleop: mirror master arm angles and gripper opening to slave.

Subscribes to the master's namespaced joint_states (post-calibration).
Arm joints are radians; gripper joints are prismatic opening in meters.
Publishes MITCommand to the slave's remote_policy_controller at >= 50 Hz so the
stale_command_timeout (100 ms) is not tripped.
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import JointState

from bar_msgs.msg import MITCommand

# Canonical Lite teleop order: arms followed by grippers.
TELEOP_JOINTS: tuple[str, ...] = (
    'left_shoulder_pitch',
    'left_shoulder_roll',
    'left_shoulder_yaw',
    'left_elbow_pitch',
    'left_wrist_yaw',
    'left_wrist_roll',
    'left_wrist_pitch',
    'right_shoulder_pitch',
    'right_shoulder_roll',
    'right_shoulder_yaw',
    'right_elbow_pitch',
    'right_wrist_yaw',
    'right_wrist_roll',
    'right_wrist_pitch',
    'left_gripper',
    'right_gripper',
)
GRIPPER_JOINTS = frozenset(('left_gripper', 'right_gripper'))
GRIPPER_MIN_POSITION_M = 0.0
GRIPPER_MAX_POSITION_M = 0.047


def clamp_gripper_position(position_m: float) -> float:
    return min(max(position_m, GRIPPER_MIN_POSITION_M), GRIPPER_MAX_POSITION_M)


def wrap_pi(angle: float) -> float:
    """Map angle to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class MasterSlaveBridge(Node):
    def __init__(self) -> None:
        super().__init__('master_slave_bridge')

        self.declare_parameter(
            'master_joint_states_topic', '/master/lite/joint_states')
        self.declare_parameter(
            'slave_command_topic', '/slave/remote_policy_controller/command')
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('stiffness', 20.0)
        self.declare_parameter('damping', 2.0)
        self.declare_parameter('wrap_to_pi', True)
        self.declare_parameter('joint_names', list(TELEOP_JOINTS))

        master_topic = self.get_parameter(
            'master_joint_states_topic').get_parameter_value().string_value
        slave_topic = self.get_parameter(
            'slave_command_topic').get_parameter_value().string_value
        rate_hz = self.get_parameter('publish_rate_hz').value
        self._stiffness = float(self.get_parameter('stiffness').value)
        self._damping = float(self.get_parameter('damping').value)
        self._wrap_to_pi = bool(self.get_parameter('wrap_to_pi').value)
        joint_names = list(self.get_parameter('joint_names').value)
        if not joint_names:
            raise RuntimeError('joint_names must be non-empty')
        self._joint_names = joint_names
        self._index_of = {name: i for i, name in enumerate(joint_names)}

        self._positions: list[float] | None = None
        self._have_state = False
        self._warned_incomplete = False

        self.create_subscription(
            JointState, master_topic, self._on_joint_state, QoSProfile(depth=10))
        self._pub = self.create_publisher(MITCommand, slave_topic, QoSProfile(depth=4))

        period = 1.0 / max(rate_hz, 1.0)
        self.create_timer(period, self._publish_command)

        self.get_logger().info(
            f'Bridge: {master_topic} -> {slave_topic} @ {rate_hz:.1f} Hz '
            f'K={self._stiffness} D={self._damping} wrap={self._wrap_to_pi}')

    def _on_joint_state(self, msg: JointState) -> None:
        if len(msg.name) != len(msg.position):
            return
        pos = [0.0] * len(self._joint_names)
        found = 0
        for name, q in zip(msg.name, msg.position, strict=False):
            idx = self._index_of.get(name)
            if idx is None:
                continue
            q = float(q)
            if name in GRIPPER_JOINTS:
                q = clamp_gripper_position(q)
            elif self._wrap_to_pi:
                q = wrap_pi(q)
            pos[idx] = q
            found += 1
        if found != len(self._joint_names):
            if not self._warned_incomplete:
                self.get_logger().warn(
                    f'JointState has {found}/{len(self._joint_names)} '
                    f'expected joints; waiting for complete message.')
                self._warned_incomplete = True
            return
        self._warned_incomplete = False
        self._positions = pos
        if not self._have_state:
            self._have_state = True
            self.get_logger().info('First complete master joint_states received.')

    def _publish_command(self) -> None:
        if not self._have_state or self._positions is None:
            return
        n = len(self._joint_names)
        msg = MITCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = list(self._joint_names)
        msg.position = list(self._positions)
        msg.velocity = [0.0] * n
        msg.effort = [0.0] * n
        msg.stiffness = [self._stiffness] * n
        msg.damping = [self._damping] * n
        self._pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = MasterSlaveBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
