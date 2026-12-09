"""Drive real ROS simulation with atomic fake PICO data, without loading its SDK."""

import time
import uuid

from bar_teleop_ik.model import canonical_model_path
from bar_teleop_pico.reader import PicoReader
from bar_teleop_vr.devices import fill_vr_state
from bar_teleop_vr.safety import JOINTS
import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
messages = pytest.importorskip('bar_msgs.msg')
if not hasattr(messages, 'VRState'):
    pytest.skip('build and source bar_msgs with VRState first', allow_module_level=True)

VRTeleop = pytest.importorskip('bar_teleop_vr.vr_teleop').VRTeleop
Context = pytest.importorskip('rclpy.context').Context
SingleThreadedExecutor = pytest.importorskip('rclpy.executors').SingleThreadedExecutor
Node = pytest.importorskip('rclpy.node').Node
Parameter = pytest.importorskip('rclpy.parameter').Parameter
qos_profile_sensor_data = pytest.importorskip('rclpy.qos').qos_profile_sensor_data
JointState = pytest.importorskip('sensor_msgs.msg').JointState
xacro = pytest.importorskip('xacro')


class AtomicFakeSDK:
    SNAPSHOT_API_VERSION = 1

    def __init__(self):
        self.sequence = 0
        self.positions = {'left': [0.2, 0.3, -0.5], 'right': [-0.2, 0.3, -0.5]}
        self.follow = {'left': False, 'right': False}
        self.trigger = {'left': 0.0, 'right': 0.0}
        self.grip = {'left': 0.0, 'right': 0.0}

    def get_snapshot(self):
        self.sequence += 1

        def state(position, side='head'):
            return {'pose': position + [0, 0, 0, 1], 'valid': True, 'age_s': 0.0,
                    'source_timestamp_ns': self.sequence, 'primary': self.follow.get(side, False),
                    'secondary': False, 'trigger': self.trigger.get(side, 0.0),
                    'grip': self.grip.get(side, 0.0)}

        return dict(sequence=self.sequence, epoch=0, source_timestamp_ns=self.sequence,
                    head=state([0, 0, 0]),
                    **{side: state(position, side) for side, position in self.positions.items()})


@pytest.fixture
def simulation(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    context = Context()
    rclpy.init(context=context)
    namespace = '/pico_sim_test_' + uuid.uuid4().hex[:8]
    model = canonical_model_path()
    xml = xacro.process_file(str(model), mappings={'emit_ros2_control': 'false'}).toxml()
    target = VRTeleop(context=context, namespace=namespace, parameter_overrides=[
        Parameter('mode', value='simulation'),
        Parameter('device', value='pico'),
        Parameter('robot_description', value=xml),
        Parameter('preview_topic', value='simulation_joint_states'),
    ])
    source = Node('fake_pico', namespace=namespace, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(target)
    executor.add_node(source)
    sdk = AtomicFakeSDK()
    reader = PicoReader(sdk)
    input_pub = source.create_publisher(messages.VRState, 'vr/input', qos_profile_sensor_data)
    outputs = []
    source.create_subscription(JointState, 'simulation_joint_states', outputs.append, 10)
    last_input = []

    def pump(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            sample = reader.read(source.get_clock().now().nanoseconds)
            assert sample is not None and set(sample.poses) == {'left', 'right'}
            message = messages.VRState()
            fill_vr_state(message, sample, 'pico_sim/session_fake')
            last_input[:] = [message]
            input_pub.publish(message)
            executor.spin_once(timeout_sec=0.003)

    try:
        yield target, source, sdk, outputs, last_input, pump
    finally:
        executor.remove_node(source)
        executor.remove_node(target)
        source.destroy_node()
        target.destroy_node()
        executor.shutdown()
        rclpy.shutdown(context=context)


def test_atomic_pico_drives_both_arms_and_grippers_without_robot_feedback(simulation):
    target, source, sdk, outputs, last_input, pump = simulation
    assert target.command_pub is None
    assert source.count_publishers('remote_policy_controller/command') == 0
    assert source.count_publishers('lite/joint_states') == 0
    pump(0.25)
    assert target.engine.enabled  # Default simulation_auto_enable consumes a released frame.
    assert outputs and outputs[-1].name == list(JOINTS)
    initial = np.array(outputs[-1].position)
    message = last_input[0]
    assert (message.left_pose.position.x, message.left_pose.position.y,
            message.left_pose.position.z) == pytest.approx([-0.2, -0.5, 0.3])
    assert (message.right_pose.position.x, message.right_pose.position.y,
            message.right_pose.position.z) == pytest.approx([0.2, -0.5, 0.3])

    sdk.follow['left'] = True  # Native left primary maps to X only.
    pump(0.08)
    assert last_input[0].left_follow and not last_input[0].right_follow
    assert target.engine.holding == {'left': True, 'right': False}
    assert outputs[-1].position == pytest.approx(initial)
    before = {side: chain.forward(initial[target.engine.indices[side]])[:3, 3]
              for side, chain in target.engine.chains.items()}
    sdk.positions['left'][2] -= 0.015  # Forward: OpenXR -Z maps to model -Y.
    sdk.trigger['left'] = 1.0
    pump(0.15)
    assert not np.allclose(outputs[-1].position[:7], initial[:7], atol=1e-4)
    assert outputs[-1].position[7:14] == pytest.approx(initial[7:14])
    assert outputs[-1].position[14] > initial[14]
    assert outputs[-1].position[15] == initial[15]
    sdk.follow['right'] = True  # Native right primary maps to A only.
    pump(0.06)
    assert last_input[0].left_follow and last_input[0].right_follow
    assert all(target.engine.holding.values())
    assert outputs[-1].position[7:14] == pytest.approx(initial[7:14])
    sdk.positions['right'][2] -= 0.015
    sdk.trigger['right'] = 1.0
    pump(0.25)
    moved = np.array(outputs[-1].position)
    for side, chain in target.engine.chains.items():
        indices = target.engine.indices[side]
        assert not np.allclose(moved[indices], initial[indices], atol=1e-4)
        delta = chain.forward(moved[indices])[:3, 3] - before[side]
        assert delta[1] < -0.008
        assert np.linalg.norm(delta[[0, 2]]) < 0.006
    assert np.all(moved[14:] > initial[14:])
    assert np.isfinite(moved).all()
    # The simulation owns feedback: no real JointState source was created.
    assert target.engine.state == pytest.approx(target.engine.command)
    assert source.count_publishers('lite/joint_states') == 0

    sdk.follow = {'left': False, 'right': False}
    sdk.trigger = {'left': 0.0, 'right': 0.0}
    pump(0.05)
    released = np.array(outputs[-1].position)
    for position in sdk.positions.values():
        position[2] -= 0.05
    pump(0.08)
    assert not any(target.engine.holding.values())
    assert outputs[-1].position == pytest.approx(released)
    sdk.follow = {'left': True, 'right': True}
    sdk.trigger = {'left': 0.0, 'right': 0.0}
    pump(0.06)
    assert outputs[-1].position == pytest.approx(released)  # Reclutch cannot jump.
    sdk.grip = {'left': 1.0, 'right': 1.0}
    pump(0.12)
    assert np.all(np.array(outputs[-1].position)[14:] < released[14:])
    assert outputs[-1].position[:14] == pytest.approx(released[:14])
    assert target.command_pub is None
    assert source.count_publishers('remote_policy_controller/command') == 0

    # The convenient startup arm is one-shot; a later disable stays disabled.
    target.engine.disable('test operator stop')
    sdk.follow = {'left': False, 'right': False}
    pump(0.08)
    assert not target.engine.enabled
