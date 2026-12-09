"""OpenXR hand motion must move each real Lite model in its physical direction."""

from bar_teleop_ik.kinematics import KinematicChain
from bar_teleop_ik.model import ARM_JOINTS, ARM_SUFFIXES
from bar_teleop_vr.devices import quaternion_matrix, robot_pose
from bar_teleop_vr.safety import Hand, TeleopEngine
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from test_device_reference import canonical_urdf


DIRECTIONS = (
    ('forward', [0, 0, -1], [0, -1, 0]),
    ('backward', [0, 0, 1], [0, 1, 0]),
    ('left', [-1, 0, 0], [1, 0, 0]),
    ('right', [1, 0, 0], [-1, 0, 0]),
    ('up', [0, 1, 0], [0, 0, 1]),
    ('down', [0, -1, 0], [0, 0, -1]),
)


@pytest.fixture(scope='module')
def chains():
    xml = canonical_urdf().read_text()
    return {
        side: KinematicChain(xml, 'world_root', f'{side}_gripper_tip_middle_link',
                             [f'{side}_{suffix}' for suffix in ARM_SUFFIXES])
        for side in ('left', 'right')
    }


def converted_hand(openxr_pose, follow):
    position, quaternion = robot_pose(openxr_pose)
    matrix = np.eye(4)
    matrix[:3, 3] = position
    matrix[:3, :3] = quaternion_matrix(quaternion)
    return Hand(matrix, True, follow)


@pytest.mark.parametrize('kind', ['translation', 'rotation'])
@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('name, openxr_axis, physical_axis', DIRECTIONS,
                         ids=[entry[0] for entry in DIRECTIONS])
def test_openxr_to_engine_to_real_fk_has_correct_physical_direction(
        chains, kind, side, name, openxr_axis, physical_axis):
    engine = TeleopEngine(chains, ARM_JOINTS, hardware=False)
    initial = np.array([.3, -1., 0., -1.7, -.7, 0., .3,
                        .3, 1., 0., 1.7, .7, 0., -.3])
    raw_origin = np.eye(4)
    raw_origin[:3, 3] = [.2, 1.1, -.3]
    raw_origin[:3, :3] = Rotation.from_euler('xyz', [.3, -.4, .2]).as_matrix()
    released = {arm: converted_hand(raw_origin, False) for arm in chains}
    assert engine.update_state(ARM_JOINTS, initial, 10.)
    assert engine.update_input(released, 10.)
    assert engine.enable(10.)[0]
    idx = engine.indices[side]
    other = engine.indices['right' if side == 'left' else 'left']
    before = chains[side].forward(initial[idx])
    amount = .003 if kind == 'translation' else .02
    previous = initial.copy()
    for frame in range(51):
        progress = min(frame / 15., 1.)
        raw = raw_origin.copy()
        if kind == 'translation':
            raw[:3, 3] += np.asarray(openxr_axis) * amount * progress
        else:
            raw[:3, :3] = (
                Rotation.from_rotvec(np.asarray(openxr_axis) * amount * progress)
                .as_matrix() @ raw_origin[:3, :3]
            )
        sample = {arm: converted_hand(raw if arm == side else raw_origin, arm == side)
                  for arm in chains}
        now = 10.02 + frame * .02
        assert engine.update_state(ARM_JOINTS, previous, now)
        assert engine.update_input(sample, now)
        command = engine.step(now)
        assert command is not None and engine.enabled and engine.holding[side]
        assert not engine.need_release[side]
        assert np.max(np.abs(command - previous)) <= .8 * .02 + 1e-12
        assert np.all(command[idx] >= chains[side].lower)
        assert np.all(command[idx] <= chains[side].upper)
        np.testing.assert_array_equal(command[other], initial[other])
        previous = command
    after = chains[side].forward(command[idx])
    translation = after[:3, 3] - before[:3, 3]
    rotation = Rotation.from_matrix(after[:3, :3] @ before[:3, :3].T).as_rotvec()
    delta, unrelated = ((translation, rotation) if kind == 'translation'
                        else (rotation, translation))
    projected = float(delta @ physical_axis)
    assert projected > .8 * amount, (side, kind, name, delta, engine.status)
    cross_axis = delta - projected * np.asarray(physical_axis)
    assert np.linalg.norm(cross_axis) < .2 * amount
    assert np.linalg.norm(unrelated) < (.002 if kind == 'translation' else .0002)
