"""START measurement recovery does not loosen normal motion model limits."""

import math

from bar_teleop_ik.model import ARM_JOINTS, JOINTS
from bar_teleop_ik.startup_recovery import (
    START_MEASUREMENT_TOLERANCE, start_recovery_targets,
)
import pytest


def state(names=JOINTS):
    limits = {name: ((0., .047) if name.endswith('_gripper') else (-2., 2.))
              for name in names}
    limits['right_elbow_pitch'] = (0., math.radians(135.))
    return [0.] * len(names), limits


@pytest.mark.parametrize('names', [ARM_JOINTS, JOINTS, tuple(reversed(JOINTS))])
def test_incident_right_elbow_recovers_inside_bound_without_changing_other_joints(names):
    positions, limits = state(names)
    index = names.index('right_elbow_pitch')
    positions[index] = -.0763
    original = positions.copy()
    targets, deviations = start_recovery_targets(names, positions, limits)
    assert deviations == {'right_elbow_pitch': -.0763}
    assert targets[index] == 0.
    assert positions == original
    assert all(target == measured for i, (target, measured) in enumerate(zip(targets, positions))
               if i != index)
    assert limits['right_elbow_pitch'] == (0., math.radians(135.))


@pytest.mark.parametrize('boundary', ['lower', 'upper'])
def test_ten_degree_band_is_inclusive_and_larger_offset_fails(boundary):
    positions, limits = state()
    name = 'right_elbow_pitch'
    index = JOINTS.index(name)
    sign = 1 if boundary == 'upper' else -1
    # Use a zero edge to exercise the exact floating-point boundary without
    # unrelated cancellation when adding/subtracting the upper joint limit.
    limits[name] = (-2., 0.) if boundary == 'upper' else (0., 2.)
    edge = 0.
    positions[index] = edge + sign * START_MEASUREMENT_TOLERANCE
    targets, deviations = start_recovery_targets(JOINTS, positions, limits)
    assert deviations[name] == sign * START_MEASUREMENT_TOLERANCE
    assert targets[index] == edge
    positions[index] += sign * 1e-8
    with pytest.raises(ValueError, match='10 degree'):
        start_recovery_targets(JOINTS, positions, limits)


@pytest.mark.parametrize('position', [0., .047])
def test_gripper_at_either_boundary_and_arm_at_boundary_hold_measured_values(position):
    positions, limits = state()
    positions[-1] = position
    targets, deviations = start_recovery_targets(JOINTS, positions, limits)
    assert targets == tuple(positions)
    assert not deviations


@pytest.mark.parametrize('position', [-1e-8, .04700001])
def test_grippers_never_receive_angular_tolerance(position):
    positions, limits = state()
    positions[-1] = position
    with pytest.raises(ValueError, match='gripper measured position'):
        start_recovery_targets(JOINTS, positions, limits)


@pytest.mark.parametrize('boundary', ['lower', 'upper'])
@pytest.mark.parametrize('noise', [0., .0001, .01])
def test_arm_sensor_noise_clamps_only_command_without_extra_recovery(boundary, noise):
    positions, limits = state()
    name = 'right_elbow_pitch'
    limits[name] = (0., 2.) if boundary == 'lower' else (-2., 0.)
    position = -noise if boundary == 'lower' else noise
    positions[JOINTS.index(name)] = position
    targets, deviations = start_recovery_targets(JOINTS, positions, limits)
    assert targets[JOINTS.index(name)] == 0.
    assert deviations == ({name: position} if noise else {})
    assert positions[JOINTS.index(name)] == position


@pytest.mark.parametrize('damage', ['missing', 'duplicate', 'unknown', 'one_gripper'])
def test_incomplete_or_noncanonical_inventory_is_rejected(damage):
    names = list(JOINTS)
    if damage == 'missing':
        names.pop(0)
    elif damage == 'duplicate':
        names[0] = names[1]
    elif damage == 'unknown':
        names[0] = 'extra_joint'
    else:
        names.pop()
    positions, limits = state(names)
    with pytest.raises(ValueError, match='inventory'):
        start_recovery_targets(names, positions, limits)


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf, True, None, 'invalid'])
def test_invalid_feedback_is_rejected(value):
    positions, limits = state()
    positions[0] = value
    with pytest.raises(ValueError, match='finite numeric'):
        start_recovery_targets(JOINTS, positions, limits)


@pytest.mark.parametrize('bound', [
    (math.nan, 1.), (-1., math.inf), (1., 1.), (2., 1.),
    (-1., True), None, (1.,), (-1., 0., 1.)])
def test_invalid_limits_are_rejected(bound):
    positions, limits = state()
    limits[JOINTS[0]] = bound
    with pytest.raises(ValueError):
        start_recovery_targets(JOINTS, positions, limits)


def test_missing_positions_or_limits_are_rejected():
    positions, limits = state()
    with pytest.raises(ValueError, match='complete positions and limits'):
        start_recovery_targets(JOINTS, positions[:-1], limits)
    del limits[JOINTS[0]]
    with pytest.raises(ValueError, match='complete positions and limits'):
        start_recovery_targets(JOINTS, positions, limits)


def test_narrow_range_target_stays_inside_unchanged_limits():
    positions, limits = state()
    index = JOINTS.index('right_elbow_pitch')
    limits['right_elbow_pitch'] = (0., .01)
    positions[index] = -.011
    targets, _ = start_recovery_targets(JOINTS, positions, limits)
    assert targets[index] == 0.
