"""Check hardware snapshot structure and host-stamp freshness without ROS or CAN."""

from types import SimpleNamespace

from bar_teleop_ik.model import ARM_JOINTS, JOINTS
from bar_teleop_vr.feedback import HardwareFeedback
import pytest


TIMEOUT_S = 0.125


def message(names=JOINTS, *, positions=None, velocities=None, efforts=None):
    """Model only the JointState fields consumed by the validator."""
    inventory = JOINTS + ('head_pan',)
    if positions is None:
        positions = {name: inventory.index(name) * 0.01 for name in names}
    if velocities is None:
        velocities = {name: inventory.index(name) * -0.02 for name in names}
    if efforts is None:
        efforts = {name: inventory.index(name) * 0.03 for name in names}
    return SimpleNamespace(
        name=list(names),
        position=[positions[name] for name in names],
        velocity=[velocities[name] for name in names],
        effort=[efforts[name] for name in names])


def set_field(sample, name, field, value):
    index = sample.name.index(name)
    getattr(sample, field)[index] = value


@pytest.mark.parametrize('names', [ARM_JOINTS, JOINTS], ids=['14-arm', '16-with-grippers'])
@pytest.mark.parametrize('include_extra', [False, True], ids=['exact', 'superset'])
def test_joint_permutations_preserve_canonical_snapshot(names, include_extra):
    input_names = tuple(reversed(names)) + (('head_pan',) if include_extra else ())
    sample = message(input_names)

    snapshot = HardwareFeedback(names, TIMEOUT_S).accept(sample, now=10.0)

    assert snapshot.names == tuple(names)
    indices = [JOINTS.index(name) for name in names]
    assert snapshot.positions == tuple(index * 0.01 for index in indices)
    assert snapshot.velocities == tuple(index * -0.02 for index in indices)
    assert snapshot.efforts == tuple(index * 0.03 for index in indices)
    assert snapshot.acquired_at == 10.0


@pytest.mark.parametrize('names', [ARM_JOINTS, JOINTS], ids=['14-arm', '16-with-grippers'])
def test_every_configured_joint_is_required(names):
    for missing in names:
        sample = message(tuple(name for name in names if name != missing))
        with pytest.raises(ValueError, match='incomplete or duplicate'):
            HardwareFeedback(names, TIMEOUT_S).accept(sample, now=10.0)


@pytest.mark.parametrize('field', ['position', 'velocity', 'effort'])
@pytest.mark.parametrize('value', [float('nan'), float('inf'), -float('inf')])
def test_every_hardware_value_must_be_finite(field, value):
    sample = message()
    set_field(sample, JOINTS[-1], field, value)
    with pytest.raises(ValueError, match='nonfinite hardware feedback'):
        HardwareFeedback(JOINTS, TIMEOUT_S).accept(sample, now=10.0)


@pytest.mark.parametrize('field', ['position', 'velocity', 'effort'])
@pytest.mark.parametrize('value', [None, 'not-a-number'])
def test_hardware_values_must_be_numeric(field, value):
    sample = message()
    set_field(sample, JOINTS[-1], field, value)
    with pytest.raises(ValueError, match='missing hardware feedback metadata'):
        HardwareFeedback(JOINTS, TIMEOUT_S).accept(sample, now=10.0)


@pytest.mark.parametrize('kind', [
    'duplicate-joint', 'duplicate-extra-joint', 'position-length',
    'velocity-length', 'effort-length',
])
def test_duplicate_names_and_mismatched_arrays_are_rejected(kind):
    sample = message(JOINTS + ('head_pan',))
    if kind == 'duplicate-joint':
        sample.name[1] = sample.name[0]
    elif kind == 'duplicate-extra-joint':
        sample.name.append('head_pan')
        sample.position.append(sample.position[-1])
        sample.velocity.append(sample.velocity[-1])
        sample.effort.append(sample.effort[-1])
    elif kind == 'position-length':
        sample.position.pop()
    elif kind == 'velocity-length':
        sample.velocity.pop()
    else:
        sample.effort.pop()
    with pytest.raises(ValueError, match='incomplete or duplicate|malformed hardware feedback'):
        HardwareFeedback(JOINTS, TIMEOUT_S).accept(sample, now=10.0)


@pytest.mark.parametrize('names,timeout_s', [
    ((), TIMEOUT_S), ((JOINTS[0], JOINTS[0]), TIMEOUT_S),
    (JOINTS, 0), (JOINTS, -1), (JOINTS, float('nan')), (JOINTS, float('inf')),
])
def test_inventory_and_timeout_must_be_valid(names, timeout_s):
    with pytest.raises(ValueError, match='invalid hardware feedback inventory or timeout'):
        HardwareFeedback(names, timeout_s)


@pytest.mark.parametrize('now,source_age_s', [
    (float('nan'), 0), (float('inf'), 0), (-float('inf'), 0),
    (10.0, float('nan')), (10.0, float('inf')), (10.0, -0.001),
])
def test_receipt_clock_and_source_age_must_be_valid(now, source_age_s):
    with pytest.raises(ValueError, match='invalid hardware feedback receipt time'):
        HardwareFeedback(JOINTS, TIMEOUT_S).accept(
            message(), now=now, source_age_s=source_age_s)


def test_source_age_establishes_the_host_receipt_snapshot_time():
    snapshot = HardwareFeedback(JOINTS, TIMEOUT_S).accept(
        message(), now=10.0, source_age_s=0.03125)
    assert snapshot.acquired_at == 9.96875


@pytest.mark.parametrize('source_age_s', [0.13, 0.2, 1.0])
def test_stale_host_receipt_is_rejected(source_age_s):
    with pytest.raises(ValueError, match='hardware CAN feedback timeout'):
        HardwareFeedback(JOINTS, TIMEOUT_S).accept(
            message(), now=10.0, source_age_s=source_age_s)


def test_velocity_and_effort_default_to_zero_when_omitted():
    sample = message()
    sample.velocity = []
    sample.effort = []
    snapshot = HardwareFeedback(JOINTS, TIMEOUT_S).accept(sample, now=10.0)
    assert snapshot.velocities == (0.0,) * len(JOINTS)
    assert snapshot.efforts == (0.0,) * len(JOINTS)
    assert snapshot.positions == tuple(message().position)


def test_fresh_samples_do_not_depend_on_any_previous_receipt():
    # Unlike the old sequence/age model, each host-stamped JointState is judged
    # on its own freshness and structure alone.
    feedback = HardwareFeedback(JOINTS, TIMEOUT_S)
    assert feedback.accept(message(), now=10.0).acquired_at == 10.0
    assert feedback.accept(message(), now=10.0625).acquired_at == 10.0625
    with pytest.raises(ValueError, match='hardware CAN feedback timeout'):
        feedback.accept(message(), now=10.126, source_age_s=0.126)
