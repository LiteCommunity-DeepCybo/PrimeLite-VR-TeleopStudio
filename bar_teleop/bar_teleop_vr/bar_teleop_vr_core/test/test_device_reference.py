"""Device freshness identities and physical canonical-model directions."""

from types import SimpleNamespace
from uuid import UUID
import xml.etree.ElementTree as ET

from bar_teleop_vr.devices import (
    DeviceSample, fill_vr_state, matrix_quaternion, quaternion_matrix, robot_pose,
    session_frame_id,
)
import numpy as np
import pytest
from scipy.spatial.transform import Rotation


def canonical_urdf():
    from bar_teleop_ik.model import canonical_model_path
    return canonical_model_path()


@pytest.fixture
def physical_axes():
    """Derive robot left/front from geometry, independently of bridge matrices."""
    robot = ET.fromstring(canonical_urdf().read_text())

    def position(name):
        joint = robot.find(f"joint[@name='{name}']")
        assert joint.find('parent').get('link') == 'world_root'
        return np.fromstring(joint.find('origin').get('xyz'), sep=' ')

    left = position('left_shoulder_pitch')
    right = position('right_shoulder_pitch')
    front = position('head_camera_joint') - (left + right) / 2
    front[2] = 0
    side = left - right
    side[2] = 0
    return {'left': side / np.linalg.norm(side),
            'forward': front / np.linalg.norm(front), 'up': np.array([0, 0, 1])}


def message():
    def pose():
        return SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                               orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0))

    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id=''),
        left_pose=pose(), right_pose=pose(), head_pose=pose(),
        head_header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id=''))


def frame(sample, session):
    result = message()
    fill_vr_state(result, sample, session)
    return result.header.frame_id


def test_existing_sample_constructor_has_explicit_zero_epoch():
    sample = DeviceSample(1_000_000_123, 1, {}, {})
    assert sample.reference_epoch == 0
    assert frame(sample, 'vr_tracking/session_fixed') == 'vr_tracking/session_fixed/epoch_0'


def test_reference_epoch_survives_a_dropped_invalid_sample():
    session = session_frame_id('vr_tracking')
    before = frame(DeviceSample(10, 1, reference_epoch=0), session)
    # Sequence 2 carried the transient invalid event but was dropped in DDS.
    recovered = frame(DeviceSample(30, 3, reference_epoch=1), session)
    subsequent = frame(DeviceSample(40, 4, reference_epoch=1), session)
    assert recovered != before
    assert subsequent == recovered
    assert recovered == session + '/epoch_1'


def test_new_node_lifetime_has_unique_session_even_when_epoch_restarts():
    first = session_frame_id('vr_head_dynamic')
    restarted = session_frame_id('vr_head_dynamic')
    assert first != restarted
    for session in (first, restarted):
        prefix, identifier = session.rsplit('/session_', 1)
        assert prefix == 'vr_head_dynamic'
        assert len(identifier) == 32
        assert UUID(hex=identifier).version == 4
    assert frame(DeviceSample(10, 1), first) != frame(DeviceSample(10, 1), restarted)


def test_session_id_is_stable_across_samples_within_one_node_lifetime():
    session = session_frame_id('vr_tracking/')
    assert '//' not in session
    assert frame(DeviceSample(10, 1, reference_epoch=7), session) == frame(
        DeviceSample(20, 2, reference_epoch=7), session)


@pytest.mark.parametrize('openxr_axis, direction, sign', [
    ([0, 0, -1], 'forward', 1), ([0, 0, 1], 'forward', -1),
    ([-1, 0, 0], 'left', 1), ([1, 0, 0], 'left', -1),
    ([0, 1, 0], 'up', 1), ([0, -1, 0], 'up', -1),
])
def test_six_hand_directions_match_physical_urdf(
        openxr_axis, direction, sign, physical_axes):
    start = np.eye(4)
    start[:3, 3] = [0.3, 1.1, -0.4]
    moved = start.copy()
    moved[:3, 3] += np.asarray(openxr_axis) * 0.05
    delta = np.asarray(robot_pose(moved)[0]) - robot_pose(start)[0]
    # The exported shoulder CAD locations differ by 0.2 mm in Y; allow that
    # small geometric asymmetry, while catching the previous 90-degree error.
    np.testing.assert_allclose(delta / 0.05, physical_axes[direction] * sign,
                               atol=0.003)


@pytest.mark.parametrize('openxr_axis, direction, sign', [
    ([0, 0, -1], 'forward', 1), ([0, 0, 1], 'forward', -1),
    ([-1, 0, 0], 'left', 1), ([1, 0, 0], 'left', -1),
    ([0, 1, 0], 'up', 1), ([0, -1, 0], 'up', -1),
])
def test_wrist_rotation_axes_match_translation_and_urdf(
        openxr_axis, direction, sign, physical_axes):
    start = np.eye(4)
    start[:3, :3] = Rotation.from_euler('xyz', [0.4, -0.2, 0.7]).as_matrix()
    moved = start.copy()
    moved[:3, :3] = (
        Rotation.from_rotvec(np.asarray(openxr_axis) * 0.15).as_matrix()
        @ start[:3, :3]
    )
    r_start = quaternion_matrix(robot_pose(start)[1])
    r_moved = quaternion_matrix(robot_pose(moved)[1])
    rotation_delta = Rotation.from_matrix(r_moved @ r_start.T).as_rotvec()
    np.testing.assert_allclose(rotation_delta / 0.15, physical_axes[direction] * sign,
                               atol=0.003)


def test_reference_origin_does_not_change_basis_mapping():
    # A nontrivial frozen head pose must be removed in OpenXR coordinates
    # before the same world_root-axis mapping is applied to either arm.
    head = np.eye(4)
    head[:3, :3] = Rotation.from_euler('y', 0.7).as_matrix()
    head[:3, 3] = [0.5, 1.6, -0.3]
    local = np.eye(4)
    local[:3, :3] = Rotation.from_euler('xyz', [-0.2, 0.4, 0.1]).as_matrix()
    local[:3, 3] = [0.1, -0.2, -0.3]
    actual = robot_pose(np.linalg.inv(head) @ (head @ local))
    expected = robot_pose(local)
    np.testing.assert_allclose(actual[0], expected[0], atol=1e-12)
    np.testing.assert_allclose(quaternion_matrix(actual[1]),
                               quaternion_matrix(expected[1]), atol=1e-12)
    np.testing.assert_allclose(actual[0], [-0.1, -0.3, -0.2], atol=1e-12)


def test_identity_orientation_stays_identity_after_basis_change():
    _, quaternion = robot_pose(np.eye(4))
    np.testing.assert_allclose(quaternion, matrix_quaternion(np.eye(3)), atol=1e-12)
