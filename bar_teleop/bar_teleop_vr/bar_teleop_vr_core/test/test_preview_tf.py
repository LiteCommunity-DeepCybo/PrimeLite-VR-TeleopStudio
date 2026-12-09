"""Exercise the actual preview RSP tree with synthetic states and no devices."""

import importlib.util
import math
import os
from pathlib import Path
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from bar_teleop_ik.model import ARM_JOINTS, JOINTS
import pytest
import yaml

rclpy = pytest.importorskip('rclpy')
Context = pytest.importorskip('rclpy.context').Context
SingleThreadedExecutor = pytest.importorskip('rclpy.executors').SingleThreadedExecutor
Time = pytest.importorskip('rclpy.time').Time
JointState = pytest.importorskip('sensor_msgs.msg').JointState
tf2 = pytest.importorskip('tf2_ros')
xacro = pytest.importorskip('xacro')

FINGERS = tuple(f'vr_preview/{side}_gripper_finger_{finger}_link'
                for side in ('left', 'right') for finger in ('left', 'right'))
ROOT = 'vr_preview/world_root'


def preview_description(names):
    source = Path(__file__).resolve().parents[1] / 'launch/vr.launch.py'
    spec = importlib.util.spec_from_file_location('preview_tf_launch', source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    model = Path(get_package_share_directory('lite_urdf')) / 'urdf/lite.urdf.xacro'
    xml = xacro.process_file(str(model), mappings={'emit_ros2_control': 'false'}).toxml()
    return module._preview_description(xml, names)


class PreviewTree:
    def __init__(self, node, executor, process, log_path, names):
        self.node, self.executor, self.process, self.log_path = node, executor, process, log_path
        self.names = tuple(names)
        self.frames = tuple('vr_preview/' + link.get('name')
                            for link in ET.fromstring(preview_description(names)).findall('link'))
        self.positions = dict.fromkeys(self.names, 0.)
        self.publisher = node.create_publisher(JointState, 'vr/preview_joint_states', 1)
        self.buffer = tf2.Buffer(node=node)
        self.listener = tf2.TransformListener(self.buffer, node, spin_thread=False)

    def wait(self, condition, timeout=5.):
        deadline, last_publish = time.monotonic() + timeout, -math.inf
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                pytest.fail(f'Preview RSP exited: {self.log_path.read_text()[-6000:]}')
            now = time.monotonic()
            if now - last_publish >= .02:
                message = JointState()
                message.header.stamp = self.node.get_clock().now().to_msg()
                message.name = list(self.names)
                message.position = [self.positions[name] for name in self.names]
                self.publisher.publish(message)
                last_publish = now
            self.executor.spin_once(timeout_sec=.01)
            if condition():
                return
        missing = [frame for frame in FINGERS
                   if not self.buffer.can_transform(ROOT, frame, Time())]
        pytest.fail(f'Preview TF condition not met; missing={missing}; '
                    f'RSP log: {self.log_path.read_text()[-6000:]}')

    def translation(self, side, finger):
        transform = self.buffer.lookup_transform(
            f'vr_preview/{side}_wrist_pitch_link',
            f'vr_preview/{side}_gripper_finger_{finger}_link', Time()).transform.translation
        return (transform.x, transform.y, transform.z)


@pytest.fixture
def tree_factory(tmp_path, monkeypatch):
    # Nodes use a dedicated domain and namespace; no existing desktop/robot
    # topics, adapters or hardware launch files are used by this test.
    domain = 40 + os.getpid() % 160
    monkeypatch.setenv('ROS_DOMAIN_ID', str(domain))
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros'))
    context = Context()
    rclpy.init(context=context)
    executor = SingleThreadedExecutor(context=context)
    trees = []

    def create(names, model_joint_names=None):
        namespace = '/preview_tf_' + uuid.uuid4().hex
        tf_topic, static_topic = namespace + '/vr_preview/tf', namespace + '/vr_preview/tf_static'
        node = rclpy.create_node(
            'preview_tf_probe', namespace=namespace, context=context,
            use_global_arguments=False,
            cli_args=['--ros-args', '-r', '/tf:=' + tf_topic,
                      '-r', '/tf_static:=' + static_topic])
        parameters = tmp_path / (namespace[1:] + '.yaml')
        parameters.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
            'robot_description': preview_description(
                names if model_joint_names is None else model_joint_names),
            'frame_prefix': 'vr_preview/',
            'publish_frequency': 100., 'use_sim_time': False}}}))
        executable = Path(get_package_prefix('robot_state_publisher')) / (
            'lib/robot_state_publisher/robot_state_publisher')
        log_path = tmp_path / (namespace[1:] + '.log')
        with log_path.open('w') as output:
            process = subprocess.Popen([
                str(executable), '--ros-args', '--params-file', str(parameters),
                '-r', '__ns:=' + namespace, '-r', '__node:=preview_state_publisher',
                '-r', 'joint_states:=vr/preview_joint_states',
                '-r', '/tf:=' + tf_topic, '-r', '/tf_static:=' + static_topic],
                stdout=output, stderr=subprocess.STDOUT, env=os.environ.copy())
        executor.add_node(node)
        tree = PreviewTree(node, executor, process, log_path, names)
        trees.append(tree)
        return tree

    try:
        yield create
    finally:
        for tree in trees:
            tree.listener.unregister()
            executor.remove_node(tree.node)
            tree.node.destroy_node()
            tree.process.terminate()
            try:
                tree.process.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                tree.process.kill()
                tree.process.wait(timeout=5.)
        executor.shutdown()
        rclpy.shutdown(context=context)


@pytest.mark.parametrize('names', [ARM_JOINTS, JOINTS], ids=['arms-14', 'arms-grippers-16'])
def test_all_four_preview_fingers_connect_to_world_root(tree_factory, names):
    tree = tree_factory(names)
    tree.wait(lambda: all(tree.buffer.can_transform(ROOT, frame, Time()) for frame in FINGERS))
    # The arm-only publisher retains the 14-joint contract; its visualization
    # model must supply the uncontrolled fingers without fake hardware states.
    assert tree.names == tuple(names)


@pytest.mark.parametrize('names', [ARM_JOINTS, JOINTS], ids=['arms-14', 'arms-grippers-16'])
def test_diagnostic_out_of_range_positions_keep_every_model_link_connected(tree_factory, names):
    tree = tree_factory(names)
    # Display unmodified measured positions, even when the motion engine rejects
    # their calibration. All arms, fingers, head/waist fixed links stay connected.
    tree.positions['left_shoulder_pitch'] = 1.2
    tree.positions['right_elbow_pitch'] = -0.4
    if 'left_gripper' in names:
        tree.positions['left_gripper'] = 0.06
    tree.wait(lambda: all(tree.buffer.can_transform(ROOT, frame, Time())
                          for frame in tree.frames))
    assert len(tree.frames) > len(names)


def test_uncontrolled_prismatic_fingers_reproduce_the_original_missing_tf(tree_factory):
    # Retaining a full movable model while publishing only 14 arm positions is
    # the original defect. It leaves each active finger and its mimic without TF.
    tree = tree_factory(ARM_JOINTS, model_joint_names=JOINTS)
    tree.wait(lambda: all(tree.buffer.can_transform(
        ROOT, f'vr_preview/{side}_wrist_pitch_link', Time()) for side in ('left', 'right')))
    assert not any(tree.buffer.can_transform(ROOT, frame, Time()) for frame in FINGERS)


def test_controlled_gripper_opening_moves_both_mimic_fingers_in_opposite_directions(tree_factory):
    tree = tree_factory(tuple(reversed(JOINTS)))
    tree.wait(lambda: all(tree.buffer.can_transform(ROOT, frame, Time()) for frame in FINGERS))
    initial = {(side, finger): tree.translation(side, finger)
               for side in ('left', 'right') for finger in ('left', 'right')}
    for side in ('left', 'right'):
        tree.positions[side + '_gripper'] = .02

    def moved():
        return all(math.dist(tree.translation(side, finger), initial[side, finger]) > .019
                   for side in ('left', 'right') for finger in ('left', 'right'))

    tree.wait(moved)
    for side in ('left', 'right'):
        deltas = []
        for finger in ('left', 'right'):
            current = tree.translation(side, finger)
            delta = tuple(value - old for value, old in zip(current, initial[side, finger]))
            assert math.sqrt(sum(value * value for value in delta)) == pytest.approx(.02, abs=1e-8)
            deltas.append(delta)
        assert tuple(a + b for a, b in zip(*deltas)) == pytest.approx((0., 0., 0.), abs=1e-8)
