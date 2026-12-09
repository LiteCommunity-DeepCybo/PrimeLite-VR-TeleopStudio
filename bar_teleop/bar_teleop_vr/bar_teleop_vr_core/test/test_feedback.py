"""Check hardware receipt identity and freshness without ROS or CAN access."""

from types import SimpleNamespace

from bar_teleop_ik.model import ARM_JOINTS, JOINTS
from bar_teleop_vr.feedback import HardwareFeedback
import pytest


FIELDS = ('position', 'velocity', 'effort', 'feedback_age_s', 'feedback_sequence')
TIMEOUT_S = 0.125


def message(names=JOINTS, *, sequence=10, age_s=0.0):
    """Model only the DynamicJointState fields consumed by the validator."""
    items = []
    inventory = JOINTS + ('head_pan',)
    for name in names:
        index = inventory.index(name)
        items.append(SimpleNamespace(
            interface_names=list(FIELDS),
            values=[index * 0.01, index * -0.02, index * 0.03, age_s, sequence],
        ))
    return SimpleNamespace(joint_names=list(names), interface_values=items)


def set_field(sample, name, field, value):
    item = sample.interface_values[sample.joint_names.index(name)]
    item.values[item.interface_names.index(field)] = value


@pytest.mark.parametrize('names', [ARM_JOINTS, JOINTS], ids=['14-arm', '16-with-grippers'])
@pytest.mark.parametrize('include_extra', [False, True], ids=['exact', 'superset'])
@pytest.mark.parametrize('rotation', [0, 1, 3])
def test_joint_and_interface_permutations_preserve_canonical_snapshot(
        names, include_extra, rotation):
    input_names = tuple(reversed(names)) + (('head_pan',) if include_extra else ())
    sample = message(input_names, age_s=0.03125)
    for index, item in enumerate(sample.interface_values):
        fields = dict(zip(item.interface_names, item.values))
        fields['temperature'] = 42.0
        order = list(fields)
        offset = (index + rotation) % len(order)
        order = order[offset:] + order[:offset]
        item.interface_names = order
        item.values = [fields[field] for field in order]

    snapshot = HardwareFeedback(names, TIMEOUT_S).accept(sample, now=10.0)

    assert snapshot.names == tuple(names)
    indices = [JOINTS.index(name) for name in names]
    assert snapshot.positions == tuple(index * 0.01 for index in indices)
    assert snapshot.velocities == tuple(index * -0.02 for index in indices)
    assert snapshot.efforts == tuple(index * 0.03 for index in indices)
    assert snapshot.acquired_at == 9.96875


@pytest.mark.parametrize('names', [ARM_JOINTS, JOINTS], ids=['14-arm', '16-with-grippers'])
def test_every_configured_joint_is_required(names):
    for missing in names:
        sample = message(tuple(name for name in names if name != missing))
        with pytest.raises(ValueError, match='incomplete or duplicate'):
            HardwareFeedback(names, TIMEOUT_S).accept(sample, now=10.0)


@pytest.mark.parametrize('field', FIELDS)
def test_all_five_hardware_interfaces_are_required(field):
    sample = message()
    item = sample.interface_values[-1]
    index = item.interface_names.index(field)
    del item.interface_names[index]
    del item.values[index]
    with pytest.raises(ValueError, match='missing hardware feedback metadata'):
        HardwareFeedback(JOINTS, TIMEOUT_S).accept(sample, now=10.0)


@pytest.mark.parametrize('field', FIELDS)
@pytest.mark.parametrize('value', [float('nan'), float('inf'), -float('inf')])
def test_every_hardware_value_must_be_finite(field, value):
    sample = message()
    set_field(sample, JOINTS[-1], field, value)
    with pytest.raises(ValueError, match='nonfinite hardware feedback'):
        HardwareFeedback(JOINTS, TIMEOUT_S).accept(sample, now=10.0)


@pytest.mark.parametrize('field', FIELDS)
@pytest.mark.parametrize('value', [None, 'not-a-number'])
def test_hardware_values_must_be_numeric(field, value):
    sample = message()
    set_field(sample, JOINTS[-1], field, value)
    with pytest.raises(ValueError, match='missing hardware feedback metadata'):
        HardwareFeedback(JOINTS, TIMEOUT_S).accept(sample, now=10.0)


@pytest.mark.parametrize('kind', [
    'duplicate-joint', 'duplicate-extra-joint', 'duplicate-interface',
    'joint-length', 'interface-length',
])
def test_duplicate_names_and_mismatched_arrays_are_rejected(kind):
    sample = message(JOINTS + ('head_pan',))
    if kind == 'duplicate-joint':
        sample.joint_names[1] = sample.joint_names[0]
    elif kind == 'duplicate-extra-joint':
        sample.joint_names.append('head_pan')
        sample.interface_values.append(sample.interface_values[-1])
    elif kind == 'duplicate-interface':
        item = sample.interface_values[-2]
        item.interface_names.append('position')
        item.values.append(item.values[0])
    elif kind == 'joint-length':
        sample.interface_values.pop()
    else:
        sample.interface_values[-2].values.pop()
    with pytest.raises(ValueError, match='incomplete or duplicate|malformed hardware interfaces'):
        HardwareFeedback(JOINTS, TIMEOUT_S).accept(sample, now=10.0)


@pytest.mark.parametrize('field,value', [
    ('feedback_age_s', -0.001), ('feedback_sequence', 0),
    ('feedback_sequence', -1), ('feedback_sequence', 1.5),
    ('feedback_sequence', 2**53 + 2),
])
def test_age_and_sequence_reject_invalid_domain_values(field, value):
    sample = message()
    set_field(sample, JOINTS[-1], field, value)
    with pytest.raises(ValueError, match='invalid hardware sample age or sequence'):
        HardwareFeedback(JOINTS, TIMEOUT_S).accept(sample, now=10.0)


@pytest.mark.parametrize('sequence', [1, 2**53])
def test_sequence_domain_includes_exact_representable_endpoints(sequence):
    snapshot = HardwareFeedback(JOINTS, TIMEOUT_S).accept(
        message(sequence=sequence), now=10.0)
    assert snapshot.acquired_at == 10.0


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


def test_unchanged_sequence_cannot_renew_freshness_even_when_reported_age_is_zero():
    feedback = HardwareFeedback(JOINTS, TIMEOUT_S)
    original = message()
    assert feedback.accept(original, now=10.0).acquired_at == 10.0
    # A newly published JointState broadcaster frame can still contain cached
    # CAN values. Even a misleading zero driver age cannot renew their identity.
    assert feedback.accept(original, now=10.0625).acquired_at == 10.0
    assert feedback.accept(original, now=10.125).acquired_at == 10.0
    with pytest.raises(ValueError, match='hardware CAN feedback timeout'):
        feedback.accept(original, now=10.126)


def test_increasing_sequences_provide_new_fresh_acquisitions():
    feedback = HardwareFeedback(JOINTS, TIMEOUT_S)
    feedback.accept(message(), now=10.0)
    assert feedback.accept(message(sequence=11), now=10.125).acquired_at == 10.125
    assert feedback.accept(message(sequence=12), now=10.25).acquired_at == 10.25


def test_new_sequence_with_backward_clock_estimate_keeps_snapshot_time_nondecreasing():
    feedback = HardwareFeedback(JOINTS, TIMEOUT_S)
    feedback.accept(message(), now=10.0)
    # A new CAN receipt can appear a millisecond earlier after conversion
    # between the ROS stamp and callback's monotonic clock.
    snapshot = feedback.accept(message(sequence=11, age_s=0.03225), now=10.03125)
    assert snapshot.acquired_at == 10.0
    snapshot = feedback.accept(message(sequence=12, age_s=0.015625), now=10.0625)
    assert snapshot.acquired_at == 10.046875


def test_new_sequence_can_refresh_after_previous_receipt_has_expired():
    feedback = HardwareFeedback(JOINTS, TIMEOUT_S)
    feedback.accept(message(), now=10.0)
    snapshot = feedback.accept(message(sequence=11, age_s=0.03125), now=10.25)
    assert snapshot.acquired_at == 10.21875


def test_stale_new_sequence_frame_cannot_partially_advance_accepted_samples():
    feedback = HardwareFeedback(JOINTS, TIMEOUT_S)
    feedback.accept(message(), now=10.0)
    stale = message(sequence=11)
    set_field(stale, JOINTS[0], 'position', 123.0)
    set_field(stale, JOINTS[-1], 'feedback_age_s', 0.140625)
    # Projecting the last joint's timestamp forward cannot hide raw age
    # evidence of expiry, or commit the earlier joint from this bad frame.
    with pytest.raises(ValueError, match='hardware CAN feedback timeout'):
        feedback.accept(stale, now=10.03125)
    assert feedback.accept(message(), now=10.0625).acquired_at == 10.0


@pytest.mark.parametrize('estimate_offset_s', [-0.001, 0.001])
def test_unchanged_sequence_clock_estimate_jitter_cannot_move_snapshot_time(estimate_offset_s):
    feedback = HardwareFeedback(JOINTS, TIMEOUT_S)
    assert feedback.accept(message(), now=10.0).acquired_at == 10.0
    # Callback time keeps advancing, while ROS-to-monotonic age conversion can
    # estimate the same CAN receipt a millisecond earlier or later each time.
    snapshot = feedback.accept(
        message(age_s=0.03125 - estimate_offset_s), now=10.03125)
    assert snapshot.acquired_at == 10.0
    snapshot = feedback.accept(
        message(age_s=0.0625 + estimate_offset_s), now=10.0625)
    assert snapshot.acquired_at == 10.0
    # A new source identity can establish a new acquisition normally.
    snapshot = feedback.accept(message(sequence=11, age_s=0.015625), now=10.09375)
    assert snapshot.acquired_at == 10.078125


@pytest.mark.parametrize('source_age_s', [0.0, 0.0625])
def test_new_age_evidence_can_expire_a_cached_sequence_before_retained_time(source_age_s):
    feedback = HardwareFeedback(JOINTS, TIMEOUT_S)
    feedback.accept(message(), now=10.0)
    # The retained receipt is only 0.0625 seconds old, but the newly reported
    # per-joint plus source age independently proves that this frame is stale.
    stale = message(age_s=0.140625 - source_age_s)
    with pytest.raises(ValueError, match='hardware CAN feedback timeout'):
        feedback.accept(stale, now=10.0625, source_age_s=source_age_s)
    assert feedback.accept(message(), now=10.09375).acquired_at == 10.0


def test_source_age_adds_to_per_joint_age_and_oldest_joint_sets_snapshot_time():
    sample = message(age_s=0.015625)
    set_field(sample, JOINTS[-1], 'feedback_age_s', 0.0625)
    snapshot = HardwareFeedback(JOINTS, TIMEOUT_S).accept(
        sample, now=10.0, source_age_s=0.03125)
    assert snapshot.acquired_at == 9.90625


def test_joint_age_and_source_age_can_be_fresh_separately_but_stale_together():
    sample = message()
    set_field(sample, JOINTS[-1], 'feedback_age_s', 0.078125)
    with pytest.raises(ValueError, match='hardware CAN feedback timeout'):
        HardwareFeedback(JOINTS, TIMEOUT_S).accept(
            sample, now=10.0, source_age_s=0.0625)


def test_one_cached_joint_keeps_complete_snapshot_at_its_original_acquisition():
    feedback = HardwareFeedback(JOINTS, TIMEOUT_S)
    feedback.accept(message(), now=10.0)
    newer = message(sequence=11)
    set_field(newer, JOINTS[-1], 'feedback_sequence', 10)
    assert feedback.accept(newer, now=10.0625).acquired_at == 10.0
    with pytest.raises(ValueError, match='hardware CAN feedback timeout'):
        feedback.accept(newer, now=10.126)


@pytest.mark.parametrize('field', ['position', 'velocity', 'effort'])
def test_cached_sequence_cannot_change_any_kinematic_value(field):
    feedback = HardwareFeedback(JOINTS, TIMEOUT_S)
    feedback.accept(message(), now=10.0)
    changed = message()
    set_field(changed, JOINTS[-1], field, 123.0)
    with pytest.raises(ValueError, match='cached hardware sample changed without sequence'):
        feedback.accept(changed, now=10.03125)
    assert feedback.accept(message(), now=10.0625).acquired_at == 10.0


@pytest.mark.parametrize('fault', ['missing', 'nonfinite', 'timeout', 'changed', 'regression'])
def test_rejected_later_joint_does_not_partially_advance_any_accepted_sample(fault):
    feedback = HardwareFeedback(JOINTS, TIMEOUT_S)
    feedback.accept(message(), now=10.0)
    rejected = message()
    set_field(rejected, JOINTS[0], 'feedback_sequence', 11)
    set_field(rejected, JOINTS[0], 'position', 123.0)
    if fault == 'missing':
        rejected.interface_values[-1].interface_names.pop()
        rejected.interface_values[-1].values.pop()
    elif fault == 'nonfinite':
        set_field(rejected, JOINTS[-1], 'effort', float('nan'))
    elif fault == 'timeout':
        set_field(rejected, JOINTS[-1], 'feedback_age_s', 1.0)
    elif fault == 'changed':
        set_field(rejected, JOINTS[-1], 'position', 123.0)
    else:
        set_field(rejected, JOINTS[-1], 'feedback_sequence', 9)
    with pytest.raises(ValueError):
        feedback.accept(rejected, now=10.03125)
    # The first joint must retain sequence 10 and every joint must retain the
    # old acquisition. Otherwise a rejected multi-joint frame mutates state.
    assert feedback.accept(message(), now=10.0625).acquired_at == 10.0


def test_replayed_regression_cannot_establish_a_new_baseline_without_explicit_reset():
    feedback = HardwareFeedback(JOINTS, TIMEOUT_S)
    feedback.accept(message(), now=10.0)
    restarted = message(sequence=1)
    for now in (10.03125, 10.0625, 10.09375):
        with pytest.raises(ValueError, match='sequence regressed; restart VR session'):
            feedback.accept(restarted, now=now)
    # Creating a new validator represents an explicit new source session;
    # replaying callbacks alone must never perform that reset implicitly.
    replacement = HardwareFeedback(JOINTS, TIMEOUT_S)
    assert replacement.accept(restarted, now=10.09375).acquired_at == 10.09375
