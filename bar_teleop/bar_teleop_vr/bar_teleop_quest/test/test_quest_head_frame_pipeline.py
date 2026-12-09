"""Replay a physical forward reach through Quest packets and native robot IK.

The robot starts with its arms hanging down. Head tilt must not turn a small
world-space forward reach into an upward goal that folds the robot's elbow.
No ADB, ROS graph, controller command publisher or hardware is involved.
"""

from bar_msgs.msg import VRState
from bar_teleop_ik.kinematics import KinematicChain
from bar_teleop_ik.model import ARM_JOINTS, ARM_SUFFIXES, canonical_model_path
from bar_teleop_quest.control_reference import QuestControlReference
from bar_teleop_quest.reader import QuestPacketBuffer
from bar_teleop_vr.devices import fill_vr_state
from bar_teleop_vr.postures import DEMO_HOME
from bar_teleop_vr.safety import Hand, Settings, TeleopEngine
import numpy as np
import pytest
from scipy.spatial.transform import Rotation


def transform(position, rotation=None):
    value = np.eye(4)
    value[:3, 3] = position
    if rotation is not None:
        value[:3, :3] = rotation
    return value


def message_hands(message):
    """Decode the generated message using the ROS wrapper's pose convention."""
    result = {}
    for side in ('left', 'right'):
        value = getattr(message, side + '_pose')
        p, q = value.position, value.orientation
        pose = transform([p.x, p.y, p.z], Rotation.from_quat(
            [q.x, q.y, q.z, q.w]).as_matrix())
        result[side] = Hand(pose, getattr(message, side + '_valid'),
                            getattr(message, side + '_follow'),
                            getattr(message, side + '_reset'),
                            getattr(message, side + '_trigger'),
                            getattr(message, side + '_grip'))
    return result


@pytest.fixture(scope='module')
def robot_chains():
    xml = canonical_model_path().read_text()
    return {
        side: KinematicChain(xml, 'world_root', side + '_gripper_tip_middle_link',
                             [side + '_' + suffix for suffix in ARM_SUFFIXES])
        for side in ('left', 'right')
    }


def replay(chains, *, mode='latched', pitch=0., moving_head=False, move_hand=True):
    now_ns = [10_000_000_000]
    buffer = QuestPacketBuffer(lambda: now_ns[0])
    reference = QuestControlReference(mode=mode)
    initial = np.array(DEMO_HOME['left'] + DEMO_HOME['right'])
    engine = TeleopEngine(
        chains, ARM_JOINTS, hardware=False, posture_device='quest',
        settings=Settings(max_joint_speed=3., max_translation_speed=1.,
                          max_rotation_speed=5., filter_tau_s=.01))

    def source(fraction, follow):
        # OpenXR is Y-up, -Z-forward. A 56 cm radius models the small natural
        # arc of a hanging arm: forward 5 cm, upward only 2.24 mm.
        angle = np.arcsin(.05 / .56) * fraction if move_hand else 0.
        world_hand = transform(
            [.25, .9 + .56 * (1. - np.cos(angle)), -.2 - .56 * np.sin(angle)],
            Rotation.from_rotvec([angle, 0., 0.]).as_matrix())
        head_fraction = fraction if moving_head else 0.
        head_rotation = (
            Rotation.from_euler('y', 20. * head_fraction, degrees=True)
            * Rotation.from_euler('x', pitch - 30. * head_fraction, degrees=True)
        ).as_matrix()
        head = transform([.03 * head_fraction, 1.6, -.02 * head_fraction], head_rotation)
        relative = np.linalg.inv(head) @ world_hand
        records = '|'.join(
            name + ':' + ' '.join(format(value, '.17g') for value in pose.flat)
            for name, pose in (('h', head), ('r', relative)))
        buttons = 'R,A' if follow else 'R'
        assert buffer.accept_line('wE9ryARX: ' + records + '&' + buttons)
        packet = buffer.snapshot()
        converted = reference.convert(packet, now_ns[0])
        assert converted is not None
        message = VRState()
        fill_vr_state(message, converted, 'vr_head_latched/session_replay')
        assert message.right_valid and message.head_valid
        assert message.right_follow == follow
        # Control conversion must preserve world tracking for head/hand TF.
        assert converted.tracking_poses is packet.tracking_poses
        return message_hands(message)

    assert engine.update_state(ARM_JOINTS, initial, 10.)
    assert engine.update_input(source(0., False), 10.)
    assert engine.enable(10.)[0]
    commands, inputs = [], []
    for frame in range(151):
        now_ns[0] = 10_020_000_000 + frame * 20_000_000
        sample = source(min(frame / 100., 1.), True)
        now = now_ns[0] / 1e9
        assert engine.update_input(sample, now)
        command = engine.step(now)
        assert command is not None and engine.enabled, engine.status
        commands.append(command.copy())
        inputs.append(sample['right'].pose.copy())
    return np.array(commands), np.array(inputs), engine


@pytest.fixture(scope='module')
def forward_reference(robot_chains):
    return replay(robot_chains)


@pytest.mark.parametrize('pitch,moving_head', [
    (-30., False), (-60., False), (-30., True), (-60., True),
])
def test_same_physical_forward_reach_ignores_head_pitch_and_head_motion(
        robot_chains, forward_reference, pitch, moving_head):
    commands, inputs, engine = replay(robot_chains, pitch=pitch, moving_head=moving_head)
    reference_commands, reference_inputs, _ = forward_reference
    np.testing.assert_allclose(inputs, reference_inputs, atol=2e-14, rtol=0.)
    # All commanded configurations, not only the final Cartesian pose, agree.
    np.testing.assert_allclose(commands, reference_commands, atol=1e-7, rtol=0.)
    assert commands[-1, 7] < np.deg2rad(-2.)  # Shoulder starts lifting forward.
    assert 0. <= commands[-1, 10] < np.deg2rad(5.)  # No large elbow fold.
    assert engine.telemetry['right']['position_error_m'] < .001
    np.testing.assert_allclose(commands[:, :7], np.tile(DEMO_HOME['left'], (151, 1)))


@pytest.mark.parametrize('pitch,minimum_elbow_degrees', [(-30., 35.), (-60., 45.)])
def test_legacy_dynamic_head_frame_reproduces_the_reported_elbow_fold(
        robot_chains, pitch, minimum_elbow_degrees):
    commands, inputs, _ = replay(robot_chains, mode='dynamic', pitch=pitch)
    delta = inputs[-1, :3, 3] - inputs[0, :3, 3]
    assert delta[2] > .02  # Head pitch invents >2 cm upward travel from 2.24 mm.
    assert commands[-1, 10] > np.deg2rad(minimum_elbow_degrees)
    assert commands[-1, 7] > np.deg2rad(10.)  # Shoulder pitches backwards.


def test_stationary_world_hand_never_moves_robot_when_head_moves(robot_chains):
    commands, inputs, _ = replay(robot_chains, pitch=-30., moving_head=True, move_hand=False)
    expected = np.array(DEMO_HOME['left'] + DEMO_HOME['right'])
    np.testing.assert_array_equal(commands, np.tile(expected, (151, 1)))
    np.testing.assert_allclose(inputs, np.tile(inputs[0], (151, 1, 1)), atol=2e-14, rtol=0.)
