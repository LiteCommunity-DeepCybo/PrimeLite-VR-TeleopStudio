"""Publish fresh PICO headset and controller input as bar_msgs/VRState."""

from __future__ import annotations

import importlib
import math

from bar_msgs.msg import VRState
from bar_teleop_pico.reader import PicoReader
from bar_teleop_vr.devices import fill_head_pose, fill_vr_state, session_frame_id
from bar_teleop_vr.tracking_tf import TrackingTFBroadcaster
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class PicoInput(Node):
    def __init__(self) -> None:
        super().__init__('pico_input')
        for name, default in (
            ('input_topic', 'vr/input'), ('frame_id', 'vr_tracking'),
            ('head_pose_topic', 'vr/head_pose'), ('head_frame_id', 'vr_head_tracking'),
            ('poll_rate_hz', 90.0), ('world_frame', False), ('head_yaw_only', True),
            ('source_timeout_s', 0.15), ('sdk_module', 'xrobotoolkit_sdk'),
        ):
            self.declare_parameter(name, default)
        rate = float(self.get_parameter('poll_rate_hz').value)
        if not math.isfinite(rate) or not 1 <= rate <= 500:
            raise ValueError('poll_rate_hz must be in 1..500 Hz')
        self._frame_id = session_frame_id(str(self.get_parameter('frame_id').value))
        self._head_frame_id = session_frame_id(str(self.get_parameter('head_frame_id').value))
        self._tracking_tf = TrackingTFBroadcaster(
            self, device='pico', reference_frame=self._head_frame_id)
        module_name = str(self.get_parameter('sdk_module').value)
        try:
            self._sdk = importlib.import_module(module_name)
        except ImportError as exc:
            raise RuntimeError(
                'Install XRoboToolkit pybind for the ROS Python interpreter and start '
                'PC-Service; see bar_teleop_pico/README.md. ' + str(exc)) from exc
        self._reader = PicoReader(
            self._sdk, world_frame=bool(self.get_parameter('world_frame').value),
            head_yaw_only=bool(self.get_parameter('head_yaw_only').value),
            source_timeout_s=float(self.get_parameter('source_timeout_s').value),
        )
        self._sdk.init()
        self._publisher = self.create_publisher(
            VRState, str(self.get_parameter('input_topic').value), qos_profile_sensor_data)
        self._head_publisher = self.create_publisher(
            PoseStamped, str(self.get_parameter('head_pose_topic').value), qos_profile_sensor_data)
        self._last_head_sequence = 0
        self._last_error = ''
        self.create_timer(1.0 / rate, self._poll)
        self.get_logger().info(
            'PICO input ready; independent head and controller source freshness')

    def _poll(self) -> None:
        try:
            now_ns = self.get_clock().now().nanoseconds
            sample = self._reader.read(now_ns)
            self._tracking_tf.publish(self._reader.tracking_samples, now_ns)
            head = self._reader.head_sample
            if head is not None and head.sequence != self._last_head_sequence:
                self._last_head_sequence = head.sequence
                message = PoseStamped()
                if fill_head_pose(message, head, self._head_frame_id):
                    self._head_publisher.publish(message)
            if sample is None:
                return
            message = VRState()
            fill_vr_state(message, sample, self._frame_id, self._head_frame_id)
            self._publisher.publish(message)
            self._last_error = ''
        except Exception as exc:
            if str(exc) != self._last_error:
                self.get_logger().error('PICO acquisition stopped: ' + str(exc))
                self._last_error = str(exc)

    def destroy_node(self) -> None:
        if hasattr(self, '_sdk'):
            close = getattr(self._sdk, 'close', None)
            if callable(close):
                try:
                    close()
                except KeyboardInterrupt:
                    # ros2 launch can forward SIGINT again while PXREADeinit returns.
                    pass
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = PicoInput()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
