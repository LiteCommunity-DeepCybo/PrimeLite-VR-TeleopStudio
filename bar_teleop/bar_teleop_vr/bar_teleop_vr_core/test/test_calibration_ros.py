"""Synthetic ROS feedback only: no CAN launch, motion publisher or VR device."""

import math
import os
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from bar_teleop_ik.model import ARM_JOINTS
from bar_teleop_vr.calibration import CalibrationNode
from bar_teleop_vr.postures import DEMO_HOME
import pytest

rclpy = pytest.importorskip('rclpy')
Context = pytest.importorskip('rclpy.context').Context
SingleThreadedExecutor = pytest.importorskip('rclpy.executors').SingleThreadedExecutor
qos = pytest.importorskip('rclpy.qos')
DynamicJointState = pytest.importorskip('control_msgs.msg').DynamicJointState
InterfaceValue = pytest.importorskip('control_msgs.msg').InterfaceValue
String = pytest.importorskip('std_msgs.msg').String
xacro = pytest.importorskip('xacro')


def description(mode='arms', calibration_file=''):
    model = Path(get_package_share_directory('lite_urdf')) / 'urdf/lite.urdf.xacro'
    return xacro.process_file(str(model), mappings={
        'mode': mode, 'use_fake_hardware': 'false', 'use_sim': 'false',
        'emit_ros2_control': 'true', 'calibration_file': calibration_file}).toxml()


class Harness:
    def __init__(self, context, mode, description_topic='/robot_description'):
        self.adapter = CalibrationNode(
            mode, context=context, robot_description_topic=description_topic)
        self.node = rclpy.create_node('synthetic_calibration_source', context=context)
        self.executor = SingleThreadedExecutor(context=context)
        for node in (self.node, self.adapter.node):
            self.executor.add_node(node)
        self.description_pub = self.node.create_publisher(
            String, description_topic, qos.QoSProfile(
                depth=1, durability=qos.DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=qos.ReliabilityPolicy.RELIABLE))
        self.state_pub = self.node.create_publisher(
            DynamicJointState, '/lite/dynamic_joint_states', qos.qos_profile_sensor_data)

    def spin_until(self, condition, timeout=3.):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=.01)
            if condition():
                return
        pytest.fail('synthetic calibration ROS callback timed out')

    def load(self, xml):
        self.description_pub.publish(String(data=xml))
        self.spin_until(lambda: self.adapter.collector is not None or self.adapter.fatal)

    def state(self, sequence, *, positions=None, age=0.):
        names = tuple(self.adapter.collector.specs)
        values = positions if positions is not None else dict.fromkeys(names, 2.)
        message = DynamicJointState()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.joint_names = list(reversed(names))
        for name in message.joint_names:
            message.interface_values.append(InterfaceValue(
                interface_names=['position', 'velocity', 'effort',
                                 'feedback_age_s', 'feedback_sequence'],
                values=[float(values[name]), 0., 0., float(age), float(sequence)]))
        return message

    def deliver(self, message):
        previous = self.adapter.collector.last_stamp_ns
        self.state_pub.publish(message)
        self.spin_until(lambda: self.adapter.collector.last_stamp_ns != previous
                        or bool(self.adapter.collector.error))

    def close(self):
        self.executor.shutdown()
        for node in (self.node, self.adapter.node):
            node.destroy_node()


@pytest.fixture
def harness_factory(monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(40 + os.getpid() % 160))
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros'))
    context = Context()
    rclpy.init(context=context)
    harnesses = []

    def create(mode='arms', description_topic='/robot_description'):
        harness = Harness(context, mode, description_topic)
        harnesses.append(harness)
        return harness

    try:
        yield create
    finally:
        for harness in harnesses:
            harness.close()
        context.shutdown()


def test_actual_ros_ii_pose_counts_new_can_frames_and_maps_canonical_offsets(harness_factory):
    harness = harness_factory()
    harness.load(description())
    collector = harness.adapter.collector
    harness.deliver(harness.state(1))
    started = time.monotonic()
    collector.begin(started)
    sequence = 1
    while time.monotonic() - started < 1.02:
        sequence += 1
        harness.deliver(harness.state(sequence))
        time.sleep(.02)
    collector.freeze(time.monotonic())
    entries = collector.arm_entries()
    references = dict(zip(ARM_JOINTS, DEMO_HOME['left'] + DEMO_HOME['right']))
    assert collector.count >= 20
    for name, spec in collector.specs.items():
        assert entries[name]['homing_offset'] == pytest.approx(
            spec.direction * (2. - references[name]))
    publishers = harness.adapter.node.get_publisher_names_and_types_by_node(
        harness.adapter.node.get_name(), harness.adapter.node.get_namespace())
    assert not any('command' in topic or 'MITCommand' in str(types)
                   for topic, types in publishers)


def test_ros_cached_heartbeat_cannot_sample_and_regression_requires_restart(harness_factory):
    harness = harness_factory('arms_grippers')
    harness.load(description('arms_grippers'))
    collector = harness.adapter.collector
    harness.deliver(harness.state(10))
    collector.begin(time.monotonic())
    harness.deliver(harness.state(10))
    assert collector.count == 0
    harness.deliver(harness.state(11))
    assert collector.count == 1
    harness.deliver(harness.state(1))
    assert collector.restart_required
    collector.begin(time.monotonic())
    harness.deliver(harness.state(12))
    assert collector.count == 0
    with pytest.raises(ValueError, match='restart'):
        collector.gripper_entries()


@pytest.mark.parametrize('calibration_file', ['old_robot.yaml', '/tmp/existing.yaml'])
def test_ros_description_with_offsets_is_rejected_before_sampling(
        harness_factory, calibration_file):
    harness = harness_factory()
    harness.load(description(calibration_file=calibration_file))
    assert 'calibration_file' in harness.adapter.fatal
    assert harness.adapter.collector is None


def test_ros_feedback_age_and_nonfinite_values_do_not_count(harness_factory):
    harness = harness_factory()
    harness.load(description())
    collector = harness.adapter.collector
    collector.begin(time.monotonic())
    harness.deliver(harness.state(1, age=.16))
    assert collector.count == 0
    message = harness.state(2)
    message.interface_values[-1].values[0] = math.nan
    harness.deliver(message)
    assert collector.count == 0


def test_private_description_ignores_global_viewer_and_keeps_capturing(harness_factory):
    harness = harness_factory(description_topic='/vr_calibration/session_test/robot_description')
    foreign = harness.node.create_publisher(String, '/robot_description', qos.QoSProfile(
        depth=1, durability=qos.DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=qos.ReliabilityPolicy.RELIABLE))
    foreign.publish(String(data=description(calibration_file='foreign_robot.yaml')))
    harness.load(description())
    collector = harness.adapter.collector
    collector.begin(time.monotonic())
    for sequence in range(1, 4):
        foreign.publish(String(data=f'<robot name="unrelated_{sequence}"/>'))
        harness.deliver(harness.state(sequence))
    assert collector.count == 3
    assert not harness.adapter.fatal


def test_owned_description_mutation_reports_model_hashes_and_latches_without_can_misdiagnosis(
        harness_factory):
    harness = harness_factory(
        description_topic='/vr_calibration/session_changed/robot_description')
    original = description()
    harness.load(original)
    collector = harness.adapter.collector
    collector.begin(time.monotonic())
    harness.deliver(harness.state(1))
    harness.description_pub.publish(String(data=original.replace('can0', 'can_changed')))
    harness.spin_until(lambda: bool(harness.adapter.fatal))
    reason = harness.adapter.fatal
    assert 'robot_description changed' in reason
    assert 'SHA256' in reason and 'gid=' in reason and 'session_changed' in reason
    assert not collector.active
    harness.description_pub.publish(String(data=original))
    harness.state_pub.publish(harness.state(2))
    for _ in range(10):
        harness.executor.spin_once(timeout_sec=.01)
    assert harness.adapter.fatal == reason
    assert collector.count == 1


@pytest.mark.parametrize('source', ['description', 'feedback'])
def test_duplicate_sources_are_rejected_even_if_payloads_match(harness_factory, source):
    harness = harness_factory(
        description_topic='/vr_calibration/session_duplicate/robot_description')
    harness.load(description())
    harness.deliver(harness.state(1))
    if source == 'description':
        publisher = harness.node.create_publisher(
            String, harness.adapter.description_topic, qos.QoSProfile(
                depth=1, durability=qos.DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=qos.ReliabilityPolicy.RELIABLE))
        publisher.publish(String(data=description()))
    else:
        publisher = harness.node.create_publisher(
            DynamicJointState, '/lite/dynamic_joint_states', qos.qos_profile_sensor_data)
        publisher.publish(harness.state(2))
    harness.spin_until(lambda: bool(harness.adapter.fatal))
    assert '数据源冲突' in harness.adapter.fatal or '数据源改变' in harness.adapter.fatal
    assert 'gid=' in harness.adapter.fatal
