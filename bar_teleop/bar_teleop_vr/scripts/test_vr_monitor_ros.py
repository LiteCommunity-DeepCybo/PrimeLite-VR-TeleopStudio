"""Synthetic model publishers only; no controller services, commands, or CAN stack."""

import importlib.util
import os
from pathlib import Path
import time

import pytest

pytest.importorskip('rclpy')
messages = pytest.importorskip('bar_msgs.msg')
if not hasattr(messages, 'VRState'):
    pytest.skip('build and source bar_msgs first', allow_module_level=True)
spec = importlib.util.spec_from_file_location(
    'tested_vr_monitor_ros', Path(__file__).with_name('vr_monitor.py'))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def description(label='owned'):
    joints = ''.join(
        f'<joint name="{name}" type="revolute"><limit lower="-4" upper="4"/></joint>'
        for name in module.ARM_JOINTS)
    return f'<robot name="{label}">{joints}</robot>'


class Harness:
    def __init__(self):
        self.monitor = module.RosMonitor()
        self.source = module.Node(
            'synthetic_hardware_model', context=self.monitor.context,
            use_global_arguments=False, enable_rosout=False)
        self.topic = '/vr_hardware/test_session/robot_description'
        self.monitor.configure(mode='hardware', robot_mode='arms',
                               robot_description_topic=self.topic)
        self.owned = self.publisher(self.topic)

    def publisher(self, topic):
        return self.source.create_publisher(
            module.String, topic, module.QoSProfile(
                depth=1, durability=module.DurabilityPolicy.TRANSIENT_LOCAL))

    def until(self, condition, timeout=3.):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.monitor.spin(.01)
            if condition():
                return
        pytest.fail('synthetic monitor model callback/discovery timed out')

    def publish(self, publisher, xml):
        publisher.publish(module.String(data=xml))

    def load(self):
        self.publish(self.owned, description())
        self.until(lambda: self.monitor.robot_xml is not None)
        assert not self.monitor.description_fault

    def close(self):
        self.source.destroy_node()
        self.monitor.close()


@pytest.fixture
def harness(monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(40 + os.getpid() % 160))
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros'))
    value = Harness()
    try:
        yield value
    finally:
        value.close()


def test_public_models_do_not_change_private_hardware_session(harness):
    monitor = harness.monitor
    global_publisher = harness.publisher('/robot_description')
    harness.publish(global_publisher, description('unrelated_before'))
    harness.load()
    harness.publish(global_publisher, description('unrelated_after'))
    harness.until(lambda: bool(monitor.node.get_publishers_info_by_topic('/robot_description')))
    for _ in range(10):
        monitor.spin(.01)
    assert monitor.robot_xml == description()
    assert set(monitor.joint_limits) == set(module.ARM_JOINTS)
    assert not monitor.description_fault
    assert '/synthetic_hardware_model' in monitor.description_source[1]


def test_private_model_mutation_stays_locked_and_identifies_source(harness):
    harness.load()
    changed = description('changed')
    harness.publish(harness.owned, changed)
    harness.until(lambda: harness.monitor.description_locked)
    monitor = harness.monitor
    original_fault = monitor.description_fault
    harness.publish(harness.owned, description())
    for _ in range(10):
        monitor.spin(.01)
    assert monitor.description_fault == original_fault
    assert not monitor.joint_limits
    for detail in (harness.topic, '/synthetic_hardware_model', 'gid=', 'SHA256'):
        assert detail in original_fault


def test_reconfigure_removes_old_subscription_and_uses_new_session_only(harness):
    harness.load()
    monitor = harness.monitor
    new_topic = '/vr_hardware/new_session/robot_description'
    monitor.configure(mode='hardware', robot_mode='arms', robot_description_topic=new_topic)
    new_publisher = harness.publisher(new_topic)
    harness.until(lambda: harness.owned.get_subscription_count() == 0)
    harness.publish(harness.owned, description('old_session_changed'))
    harness.publish(new_publisher, description('new_session'))
    harness.until(lambda: monitor.robot_xml is not None)
    assert monitor.robot_xml == description('new_session')
    assert not monitor.description_fault
    harness.publish(harness.owned, description('old_session_changed_again'))
    for _ in range(10):
        monitor.spin(.01)
    assert not monitor.description_locked


def test_identical_model_from_replacement_publisher_locks_session(harness):
    harness.load()
    monitor = harness.monitor
    harness.source.destroy_publisher(harness.owned)
    harness.until(lambda: not monitor.node.get_publishers_info_by_topic(harness.topic))
    replacement = harness.publisher(harness.topic)
    harness.publish(replacement, description())
    harness.until(lambda: monitor.description_locked)
    assert '模型来源改变' in monitor.description_fault
    assert harness.topic in monitor.description_fault
