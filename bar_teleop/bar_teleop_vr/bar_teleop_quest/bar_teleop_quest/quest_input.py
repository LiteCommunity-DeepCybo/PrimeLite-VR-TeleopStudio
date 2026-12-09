"""Publish atomic Meta Quest 3 / 3S input with genuine ADB receipt stamps."""

from __future__ import annotations

import math

from bar_msgs.msg import VRState
from bar_teleop_quest.control_reference import QuestControlReference
from bar_teleop_quest.reader import QuestReader
from bar_teleop_vr.devices import fill_head_pose, fill_vr_state, session_frame_id
from bar_teleop_vr.tracking_tf import TrackingTFBroadcaster
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class QuestInput(Node):
    def __init__(self) -> None:
        super().__init__('quest_input')
        for name, default in (
            ('input_topic', 'vr/input'), ('frame_id', ''),
            ('head_reference_mode', 'latched'),
            ('poll_rate_hz', 90.0), ('serial', ''), ('keep_awake', True),
            ('wake_interval_s', 20.0), ('source_timeout_s', 0.25),
            ('head_pose_topic', 'vr/head_pose'), ('head_frame_id', 'vr_head_tracking'),
        ):
            self.declare_parameter(name, default)
        rate = float(self.get_parameter('poll_rate_hz').value)
        timeout = float(self.get_parameter('source_timeout_s').value)
        wake_interval = float(self.get_parameter('wake_interval_s').value)
        if not math.isfinite(rate) or not 1 <= rate <= 500:
            raise ValueError('poll_rate_hz must be in 1..500 Hz')
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('source_timeout_s must be finite and positive')
        if not math.isfinite(wake_interval) or wake_interval < 0:
            raise ValueError('wake_interval_s must be finite and nonnegative')
        self._timeout_ns = int(timeout * 1_000_000_000)
        self._control_reference = QuestControlReference(
            str(self.get_parameter('head_reference_mode').value), timeout)
        self._head_frame_id = session_frame_id(str(self.get_parameter('head_frame_id').value))
        self._tracking_tf = TrackingTFBroadcaster(
            self, device='quest', reference_frame=self._head_frame_id)
        self._reader = QuestReader(
            lambda: self.get_clock().now().nanoseconds,
            serial=str(self.get_parameter('serial').value),
            keep_awake=bool(self.get_parameter('keep_awake').value),
            source_timeout_s=timeout,
        )
        self._publisher = self.create_publisher(
            VRState, str(self.get_parameter('input_topic').value), qos_profile_sensor_data)
        frame_id = str(self.get_parameter('frame_id').value)
        self._frame_id = session_frame_id(
            frame_id or 'vr_head_' + self._control_reference.mode)
        self._head_publisher = self.create_publisher(
            PoseStamped, str(self.get_parameter('head_pose_topic').value), qos_profile_sensor_data)
        self._last_sequence = 0
        self._last_error = ''
        self._head_warning_emitted = False
        self.create_timer(1.0 / rate, self._poll)
        if bool(self.get_parameter('keep_awake').value) and wake_interval > 0:
            self.create_timer(wake_interval, self._wake)
        self.get_logger().info(
            'Quest input ready; head reference=' + self._control_reference.mode
            + '; cached samples are never re-stamped or republished')

    def _wake(self) -> None:
        try:
            self._reader.wake()
        except Exception as exc:
            self.get_logger().warning('Quest wake failed: ' + str(exc))

    def _poll(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        self._control_reference.expire(now_ns)
        if self._reader.error and self._reader.error != self._last_error:
            self.get_logger().error('Quest acquisition stopped: ' + self._reader.error)
            self._last_error = self._reader.error
        sample = self._reader.buffer.snapshot()
        if sample is None or sample.sequence == self._last_sequence:
            return
        self._last_sequence = sample.sequence
        age = now_ns - sample.acquired_ns
        if age < 0 or age > self._timeout_ns:
            return
        self._tracking_tf.publish(sample.tracking_poses, now_ns)
        head_message = PoseStamped()
        if fill_head_pose(head_message, sample.head, self._head_frame_id):
            self._head_publisher.publish(head_message)
        elif not self._head_warning_emitted:
            self.get_logger().warning(
                'Quest packet has no valid headset pose. Use the headset-enabled APK '
                '(h: tracking-space matrix) and verify headset tracking; '
                + ('latched hand control requires valid head tracking.'
                   if self._control_reference.mode == 'latched' else
                   'explicit dynamic mode retains legacy head-relative hand control.'))
            self._head_warning_emitted = True
        sample = self._control_reference.convert(sample, now_ns)
        if sample is None:
            return
        message = VRState()
        fill_vr_state(message, sample, self._frame_id, self._head_frame_id)
        self._publisher.publish(message)

    def destroy_node(self) -> None:
        if hasattr(self, '_reader'):
            self._reader.stop()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = QuestInput()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
