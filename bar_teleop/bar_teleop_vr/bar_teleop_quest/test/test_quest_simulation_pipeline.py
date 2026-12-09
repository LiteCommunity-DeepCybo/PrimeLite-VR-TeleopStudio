"""Drive real ROS simulation from Quest APK-format logs without an ADB connection."""

import time
import uuid

from bar_teleop_ik.model import canonical_model_path
from bar_teleop_quest.reader import QuestPacketBuffer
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


class FakeQuestLog:
    def __init__(self, clock_ns):
        self.clock_ns = clock_ns
        self.buffer = QuestPacketBuffer(
            clock_ns, device_epoch_now=lambda: clock_ns() / 1e9,
            timeout_s=0.15, clock_uncertainty_s=0.001,
        )
        self.positions = {'left': [0.2, 0.3, -0.5], 'right': [-0.2, 0.3, -0.5]}
        self.follow = {'left': False, 'right': False}
        self.reset = {'left': False, 'right': False}
        self.trigger = {'left': 0.0, 'right': 0.0}
        self.grip = {'left': 0.0, 'right': 0.0}

    def sample(self):
        poses = []
        for side, position in self.positions.items():
            transform = np.eye(4)
            transform[:3, 3] = position
            poses.append(side[0] + ':' + ' '.join(str(value) for value in transform.flat))
        buttons = ['L', 'R']
        buttons += [button for side, button in (('left', 'X'), ('right', 'A'))
                    if self.follow[side]]
        buttons += [button for side, button in (('left', 'Y'), ('right', 'B'))
                    if self.reset[side]]
        for side in self.positions:
            buttons += [f'{side}Trig {self.trigger[side]}', f'{side}Grip {self.grip[side]}']
        packet = '|'.join(poses) + '&' + ','.join(buttons)
        source_ns = self.clock_ns()
        epoch = f'{source_ns // 1_000_000_000}.{source_ns % 1_000_000_000:09d}'
        assert self.buffer.accept_line(f'{epoch} 123 456 I wE9ryARX: {packet}')
        return self.buffer.snapshot()


@pytest.fixture
def simulation(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    context = Context()
    rclpy.init(context=context)
    namespace = '/quest_sim_test_' + uuid.uuid4().hex[:8]
    model = canonical_model_path()
    xml = xacro.process_file(str(model), mappings={'emit_ros2_control': 'false'}).toxml()
    target = VRTeleop(context=context, namespace=namespace, parameter_overrides=[
        Parameter('mode', value='simulation'),
        Parameter('device', value='quest'),
        Parameter('robot_description', value=xml),
        Parameter('preview_topic', value='simulation_joint_states'),
    ])
    source = Node('fake_quest_log', namespace=namespace, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(target)
    executor.add_node(source)
    log = FakeQuestLog(lambda: source.get_clock().now().nanoseconds)
    input_pub = source.create_publisher(messages.VRState, 'vr/input', qos_profile_sensor_data)
    outputs = []
    source.create_subscription(JointState, 'simulation_joint_states', outputs.append, 10)
    last_input = []

    def feed():
        sample = log.sample()  # QuestPacketBuffer invokes the real parse_packet adapter.
        assert sample is not None and set(sample.poses) == {'left', 'right'}
        message = messages.VRState()
        fill_vr_state(message, sample, 'vr_head_dynamic/session_fake')
        last_input[:] = [message]
        input_pub.publish(message)

    def pump(seconds):
        deadline = time.monotonic() + seconds
        start_tick = target.engine.last_tick
        while time.monotonic() < deadline:
            feed()
            executor.spin_once(timeout_sec=0.003)
        # A loaded runner can fit no control tick into the requested window, so
        # keep feeding until the engine advances one tick. Bounded: a stopped
        # engine never ticks, and that must not hang the test.
        grace = time.monotonic() + 0.2
        while target.engine.last_tick == start_tick and time.monotonic() < grace:
            feed()
            executor.spin_once(timeout_sec=0.005)

    try:
        yield target, source, log, outputs, last_input, pump
    finally:
        executor.remove_node(source)
        executor.remove_node(target)
        source.destroy_node()
        target.destroy_node()
        executor.shutdown()
        rclpy.shutdown(context=context)


def pump_until(pump, predicate, seconds=0.5, step=0.05):
    """Pump until the predicate holds.

    A starved runner fits few control ticks into a single pump window, so give
    a state change several windows to appear before asserting on it.
    """
    deadline = time.monotonic() + seconds
    while not predicate() and time.monotonic() < deadline:
        pump(step)
    return predicate()


def test_quest_log_drives_both_arms_and_grippers_without_robot_feedback(simulation):
    target, source, log, outputs, last_input, pump = simulation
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

    # Original separate Trigger/Grip controls work without X/A arm following.
    log.trigger['left'] = 1.0
    pump(0.08)
    assert outputs[-1].position[:14] == pytest.approx(initial[:14])
    assert outputs[-1].position[14] > initial[14]
    assert outputs[-1].position[15] == initial[15]
    log.trigger['left'] = 0.0
    pump(0.04)
    initial = np.array(outputs[-1].position)

    log.follow['left'] = True  # Pinned APK X follows only the left arm.
    pump(0.08)
    assert last_input[0].left_follow and not last_input[0].right_follow
    pump_until(pump, lambda: target.engine.holding['left'])
    assert target.engine.holding == {'left': True, 'right': False}
    assert outputs[-1].position == pytest.approx(initial)
    before = {side: chain.forward(initial[target.engine.indices[side]])[:3, 3]
              for side, chain in target.engine.chains.items()}
    log.positions['left'][2] -= 0.015  # OpenXR forward (-Z) maps to ROS robot forward (-Y).
    log.trigger['left'] = 1.0
    pump(0.15)
    assert not np.allclose(outputs[-1].position[:7], initial[:7], atol=1e-4)
    assert outputs[-1].position[7:14] == pytest.approx(initial[7:14])
    assert outputs[-1].position[14] > initial[14]
    assert outputs[-1].position[15] == initial[15]
    log.follow['right'] = True  # A subsequently follows the right arm independently.
    pump(0.06)
    assert last_input[0].left_follow and last_input[0].right_follow
    pump_until(pump, lambda: all(target.engine.holding.values()))
    assert all(target.engine.holding.values())
    assert outputs[-1].position[7:14] == pytest.approx(initial[7:14])
    log.positions['right'][2] -= 0.015
    log.trigger['right'] = 1.0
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
    assert target.engine.state == pytest.approx(target.engine.command)
    assert source.count_publishers('lite/joint_states') == 0

    log.follow = {'left': False, 'right': False}
    log.trigger = {'left': 0.0, 'right': 0.0}
    pump(0.05)
    released = np.array(outputs[-1].position)
    for position in log.positions.values():
        position[2] -= 0.05
    pump(0.08)
    assert not any(target.engine.holding.values())
    assert outputs[-1].position == pytest.approx(released)
    log.follow = {'left': True, 'right': True}
    log.trigger = {'left': 0.0, 'right': 0.0}
    pump(0.06)
    assert outputs[-1].position == pytest.approx(released)
    log.grip = {'left': 1.0, 'right': 1.0}
    log.follow = {'left': False, 'right': False}
    pump(0.12)
    assert np.all(np.array(outputs[-1].position)[14:] < released[14:])
    assert outputs[-1].position[:14] == pytest.approx(released[:14])
    assert target.command_pub is None
    assert source.count_publishers('remote_policy_controller/command') == 0

    log.grip = {'left': 0.0, 'right': 0.0}
    log.reset['left'] = True  # Y returns only the left arm without the X clutch.
    pump(0.08)
    assert last_input[0].left_reset and not last_input[0].left_follow
    assert 'left' in target.engine.return_plans and 'right' not in target.engine.return_plans
    assert 'left returning home' in target.engine.status
    log.reset['left'] = False
    pump(0.04)
    log.follow['left'] = True  # X cancels that side's home motion and reclutches in place.
    pump(0.06)
    assert 'left' not in target.engine.return_plans
    pump_until(pump, lambda: target.engine.holding['left'])
    assert target.engine.holding['left']

    target.engine.disable('test operator stop')
    log.follow = {'left': False, 'right': False}
    pump(0.08)
    assert not target.engine.enabled  # Released frames cannot repeatedly auto-arm.
