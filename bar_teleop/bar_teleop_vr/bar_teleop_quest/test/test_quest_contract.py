"""Quest Demo parity checks without initializing its reader, GUI, or hardware."""

import ast
import importlib.util
from pathlib import Path
from types import SimpleNamespace

from bar_teleop_quest.reader import QuestPacketBuffer, parse_packet
from bar_teleop_vr.devices import DeviceSample, fill_vr_state, quaternion_matrix, quest_buttons
import numpy as np
import pytest
from scipy.spatial.transform import Rotation


DEMO_TO_ROS = np.array([[0., 1., 0.], [-1., 0., 0.], [0., 0., 1.]])


def packet(transforms, buttons='L,R'):
    return '|'.join(side + ':' + ' '.join(format(value, '.17g') for value in matrix.flat)
                    for side, matrix in transforms.items()) + '&' + buttons


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope='module')
def upstream():
    source = next((parent / 'Lite-teleop-quest'
                   for parent in Path(__file__).resolve().parents
                   if (parent / 'Lite-teleop-quest/src/bridge.py').is_file()), None)
    if source is None:
        pytest.skip('Optional local Quest Demo checkout is unavailable')
    bridge = load_module('quest_demo_bridge_contract', source / 'src' / 'bridge.py')
    parser = load_module('quest_demo_buttons_contract',
                         source / 'deps/oculus_reader/oculus_reader/buttons_parser.py')
    tree = ast.parse((source / 'deps/oculus_reader/oculus_reader/reader.py').read_text())
    reader = next(node for node in tree.body
                  if isinstance(node, ast.ClassDef) and node.name == 'OculusReader')
    process = next(node for node in reader.body
                   if isinstance(node, ast.FunctionDef) and node.name == 'process_data')
    process.decorator_list = []
    namespace = {'np': np, 'parse_buttons': parser.parse_buttons}
    # Extract only the original pure parser, bypassing ADB construction/imports.
    exec(compile(ast.Module(body=[process], type_ignores=[]), '<Quest Demo parser>', 'exec'),
         namespace)
    return source, bridge, namespace['process_data']


@pytest.mark.parametrize('rotvec', [
    [0., 0., 0.], [.3, -.7, 1.1], [np.pi, 0., 0.],
    [0., -np.pi, 0.], [0., 0., np.pi - 1e-8],
])
def test_apk_matrix_order_and_rotations_match_original_reader_and_bridge(upstream, rotvec):
    _, bridge, original_parse = upstream
    transform = np.eye(4)
    transform[:3, 3] = [.23, -.11, -.52]
    transform[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    text = packet({'l': transform, 'r': transform}, 'L,R,X,B,leftTrig 0.7,rightGrip 0.8')
    raw, original_buttons = original_parse(text)
    poses, buttons = parse_packet(text)
    np.testing.assert_allclose(raw['l'], transform, atol=1e-15)
    for side in ('left', 'right'):
        position, wxyz = bridge.matrix_to_bhl_pose(raw[side[0]])
        original_rotation = Rotation.from_quat(np.asarray(wxyz)[[1, 2, 3, 0]]).as_matrix()
        np.testing.assert_allclose(poses[side][0], DEMO_TO_ROS @ position, atol=1e-14)
        np.testing.assert_allclose(
            quaternion_matrix(poses[side][1]),
            DEMO_TO_ROS @ original_rotation @ DEMO_TO_ROS.T, atol=1e-14)
    reference_buttons = bridge.normalize_buttons(original_buttons)
    for key, value in buttons.items():
        assert value == pytest.approx(reference_buttons[key])


@pytest.mark.parametrize('raw', [
    {'X': True, 'B': True, 'leftTrig': (.2,), 'rightGrip': (.8,)},
    {'leftTrig': (0.75, 0.1), 'leftGrip': (.25,), 'LTr': False, 'LG': True},
    {'LTr': True, 'RTr': False, 'LG': False, 'RG': True},
    {'leftTrig': -1., 'leftGrip': 2., 'rightTrig': True, 'rightGrip': False},
])
def test_trigger_grip_normalization_matches_demo_with_analog_precedence(upstream, raw):
    _, bridge, _ = upstream
    expected = bridge.normalize_buttons(raw)
    actual = quest_buttons(raw)
    assert {key: expected[key] for key in actual} == actual


@pytest.mark.parametrize('raw', [None, (), [], 'bad', (float('nan'),), float('inf')])
def test_nonfinite_or_malformed_analog_is_neutral_in_ros(raw):
    buttons = quest_buttons({'leftTrig': raw, 'rightGrip': raw})
    assert buttons['left_trigger'] == 0. and buttons['right_grip'] == 0.


def test_source_fields_keep_return_and_gripper_independent_of_follow():
    matrix = np.eye(4)
    poses, buttons = parse_packet(packet(
        {'l': matrix, 'r': matrix}, 'L,R,Y,B,leftTrig 0.75,rightGrip 0.8'))

    def pose():
        return SimpleNamespace(position=SimpleNamespace(x=0., y=0., z=0.),
                               orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))

    message = SimpleNamespace(header=SimpleNamespace(
        stamp=SimpleNamespace(sec=0, nanosec=0), frame_id=''),
        left_pose=pose(), right_pose=pose(), head_pose=pose(),
        head_header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id=''))
    fill_vr_state(message, DeviceSample(123, 1, poses, buttons), 'vr_head_dynamic')
    assert message.left_reset and message.right_reset
    assert not message.left_follow and not message.right_follow
    assert message.left_trigger == .75 and message.right_grip == .8
    assert message.header.frame_id == 'vr_head_dynamic/epoch_0'


def test_quest_dynamic_head_frame_is_preserved_without_a_fictitious_freeze():
    world_hand = np.eye(4)
    world_hand[:3, 3] = [.25, 1.1, -.6]
    world_hand[:3, :3] = Rotation.from_euler('xyz', [.2, -.1, .3]).as_matrix()
    heads = [np.eye(4), np.eye(4)]
    heads[0][:3, 3] = heads[1][:3, 3] = [0., 1., 0.]
    heads[1][:3, :3] = Rotation.from_euler('y', .6).as_matrix()
    actual = []
    # Both APK versions send inverse(headPose) * handPose for l/r each frame.
    # The wire parser preserves this convention; QuestControlReference handles
    # the default frozen-yaw control mapping separately from raw poses and TF.
    conversion = np.array([[-1., 0., 0.], [0., 0., 1.], [0., 1., 0.]])
    for head in heads:
        raw = np.linalg.inv(head) @ world_hand
        poses, buttons = parse_packet(packet({'l': raw}, 'L,X'))
        actual.append(poses['left'])
        np.testing.assert_allclose(poses['left'][0], conversion @ raw[:3, 3])
        np.testing.assert_allclose(quaternion_matrix(poses['left'][1]),
                                   conversion @ raw[:3, :3] @ conversion.T)
        assert buttons['X']
    assert not np.allclose(actual[0][0], actual[1][0])
    assert not np.allclose(quaternion_matrix(actual[0][1]), quaternion_matrix(actual[1][1]))


def test_tracking_hands_compose_same_frame_head_and_relative_hand_with_full_rotation():
    head = np.eye(4)
    head[:3, :3] = Rotation.from_euler('xyz', [.43, -.61, .29]).as_matrix()
    head[:3, 3] = [.4, 1.6, -.8]
    hands = {}
    for side, position, angles in (
        ('left', [.23, -.11, -.52], [-.32, .7, .14]),
        ('right', [-.27, -.21, -.46], [.66, -.2, -.43]),
    ):
        matrix = np.eye(4)
        matrix[:3, :3] = Rotation.from_euler('xyz', angles).as_matrix()
        matrix[:3, 3] = position
        hands[side] = matrix
    buffer = QuestPacketBuffer(lambda: 1_234_567_890)
    assert buffer.accept_line('I wE9ryARX: ' + packet(
        {'h': head, 'l': hands['left'], 'r': hands['right']}, 'L,R,X,A'))
    sample = buffer.snapshot()
    assert set(sample.tracking_poses) == {'head', 'left_hand', 'right_hand'}
    assert sample.tracking_poses['head'] is sample.head
    axes = np.eye(4)
    axes[:3, :3] = [[-1., 0., 0.], [0., 0., 1.], [0., 1., 0.]]
    for side, relative in hands.items():
        tracking = sample.tracking_poses[side + '_hand']
        expected_tracking = axes @ head @ relative @ axes.T
        np.testing.assert_allclose(tracking.pose[0], expected_tracking[:3, 3], atol=1e-12)
        np.testing.assert_allclose(quaternion_matrix(tracking.pose[1]),
                                   expected_tracking[:3, :3], atol=1e-12)
        # TF composition must not mutate the existing relative hand controls.
        expected_relative = axes @ relative @ axes.T
        np.testing.assert_allclose(sample.poses[side][0], expected_relative[:3, 3], atol=1e-12)
        np.testing.assert_allclose(quaternion_matrix(sample.poses[side][1]),
                                   expected_relative[:3, :3], atol=1e-12)
        assert tracking.acquired_ns == sample.acquired_ns == sample.head.acquired_ns
        assert tracking.sequence == sample.sequence == sample.head.sequence
        assert tracking.reference_epoch == sample.head.reference_epoch

    # A following legacy frame cannot borrow the head from this complete frame.
    assert buffer.accept_line('I wE9ryARX: ' + packet({'l': hands['left']}, 'L,X'))
    assert buffer.snapshot().tracking_poses == {}
    assert set(buffer.snapshot().poses) == {'left'}


def test_demo_gui_default_return_contact_parameters_are_not_implicitly_disabled(upstream):
    source, _, _ = upstream
    tree = ast.parse((source / 'src/gui.py').read_text())
    defaults = {}
    for node in ast.walk(tree):
        if (isinstance(node, ast.Assign) and isinstance(node.value, ast.Call)
                and len(node.targets) == 1 and isinstance(node.targets[0], ast.Attribute)):
            for keyword in node.value.keywords:
                if keyword.arg == 'value' and isinstance(keyword.value, ast.Constant):
                    defaults[node.targets[0].attr] = keyword.value.value
    assert defaults['return_contact'] == '1.0'
    assert defaults['return_lift'] == '30'
    assert defaults['return_side_abduct'] == '80'
