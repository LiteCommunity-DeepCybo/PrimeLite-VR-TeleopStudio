"""Physical hand motions must not acquire motion from the headset reference."""

from dataclasses import replace

from bar_teleop_quest.control_reference import QuestControlReference
from bar_teleop_quest.reader import QuestPacketBuffer
from bar_teleop_vr.devices import quaternion_matrix
import numpy as np
import pytest
from scipy.spatial.transform import Rotation


def transform(position, angles=(0., 0., 0.)):
    result = np.eye(4)
    result[:3, 3] = position
    result[:3, :3] = Rotation.from_euler('xyz', angles, degrees=True).as_matrix()
    return result


HEAD = transform([0., 1.6, 0.])
HANDS = {'left': transform([-.3, .8, -.15], [10., 20., 30.]),
         'right': transform([.3, .8, -.15], [-30., 10., -20.])}


def packet(sequence, head=HEAD, hands=HANDS, buttons='L,R,X,A', *, stamp=None):
    stamp = sequence * 10_000_000 if stamp is None else stamp
    raw = {}
    if head is not None:
        raw['h'] = head
    for side, world in hands.items():
        raw[side[0]] = np.linalg.inv(HEAD if head is None else head) @ world
    text = '|'.join(name + ':' + ' '.join(format(x, '.17g') for x in matrix.flat)
                    for name, matrix in raw.items()) + '&' + buttons
    buffer = QuestPacketBuffer(lambda: stamp)
    assert buffer.accept_line('I wE9ryARX: ' + text)
    sample = buffer.snapshot()
    # Each helper owns a fresh buffer; assign one consistent stream sequence.
    return replace(sample, sequence=sequence,
                   head=None if sample.head is None else replace(sample.head, sequence=sequence),
                   tracking_poses={name: replace(value, sequence=sequence)
                                   for name, value in sample.tracking_poses.items()})


def converted(reference, sequence, **kwargs):
    sample = packet(sequence, **kwargs)
    return reference.convert(sample, sample.acquired_ns)


def pose_matrix(pose):
    matrix = np.eye(4)
    matrix[:3, 3] = pose[0]
    matrix[:3, :3] = quaternion_matrix(pose[1])
    return matrix


@pytest.mark.parametrize('pitch', [-60., -30., 0., 30., 60.])
@pytest.mark.parametrize('delta,expected', [
    ([0., 0., -.05], [0., -.05, 0.]),
    ([.05, 0., 0.], [-.05, 0., 0.]),
    ([0., .05, 0.], [0., 0., .05]),
])
def test_world_hand_directions_remain_horizontal_despite_head_pitch(pitch, delta, expected):
    reference = QuestControlReference()
    head = transform([0., 1.6, 0.], [pitch, 0., 0.])
    before = converted(reference, 1, head=head)
    hands = {side: world.copy() for side, world in HANDS.items()}
    for world in hands.values():
        world[:3, 3] += delta
    after = converted(reference, 2, head=head, hands=hands)
    for side in HANDS:
        np.testing.assert_allclose(np.array(after.poses[side][0]) - before.poses[side][0],
                                   expected, atol=1e-12)
        np.testing.assert_allclose(pose_matrix(after.poses[side])[:3, :3],
                                   pose_matrix(before.poses[side])[:3, :3], atol=1e-12)


def test_stationary_world_hands_ignore_head_translation_pitch_roll_and_yaw():
    reference = QuestControlReference()
    before = converted(reference, 1)
    after = converted(reference, 2, head=transform([.2, 1.7, -.3], [-40., 50., 20.]))
    for side in HANDS:
        np.testing.assert_allclose(pose_matrix(after.poses[side]),
                                   pose_matrix(before.poses[side]), atol=1e-12)


def test_each_arm_freezes_its_own_heading_only_when_its_clutch_is_pressed():
    reference = QuestControlReference()
    first = converted(reference, 1, buttons='L,R,X')
    turned = transform([.2, 1.6, -.1], [0., 90., 0.])
    second = converted(reference, 2, head=turned, buttons='L,R,X,A')
    np.testing.assert_allclose(pose_matrix(first.poses['left']),
                               pose_matrix(second.poses['left']), atol=1e-12)
    assert not np.allclose(first.poses['right'][0], second.poses['right'][0])
    # A physical forward motion is forward in the old left reference, sideways
    # in the later right reference; neither frame follows subsequent head turns.
    hands = {side: matrix.copy() for side, matrix in HANDS.items()}
    for world in hands.values():
        world[:3, 3] += [0., 0., -.05]
    third = converted(reference, 3, head=HEAD, hands=hands)
    np.testing.assert_allclose(np.array(third.poses['left'][0]) - second.poses['left'][0],
                               [0., -.05, 0.], atol=1e-12)
    np.testing.assert_allclose(np.array(third.poses['right'][0]) - second.poses['right'][0],
                               [-.05, 0., 0.], atol=1e-12)
    assert first.reference_epoch == second.reference_epoch == third.reference_epoch


@pytest.mark.parametrize('missing', ['head', 'left', 'right'])
def test_missing_tracking_blocks_held_clutch_until_release(missing):
    reference = QuestControlReference()
    before = converted(reference, 1)
    bad = ({'head': None} if missing == 'head' else
           {'hands': {side: value for side, value in HANDS.items() if side != missing}})
    lost = converted(reference, 2, **bad)
    recovered = converted(reference, 3)
    affected = set(HANDS) if missing == 'head' else {missing}
    assert set(lost.poses) == set(recovered.poses) == set(HANDS) - affected
    assert lost.reference_epoch > before.reference_epoch
    assert recovered.reference_epoch == lost.reference_epoch
    released = converted(reference, 4, buttons='L,R')
    rearmed = converted(reference, 5)
    assert set(released.poses) == set(rearmed.poses) == set(HANDS)


def test_missing_head_at_first_held_sample_cannot_latch_on_recovery():
    reference = QuestControlReference()
    assert converted(reference, 1, head=None).poses == {}
    assert converted(reference, 2).poses == {}
    assert set(converted(reference, 3, buttons='L,R').poses) == set(HANDS)
    assert set(converted(reference, 4).poses) == set(HANDS)


@pytest.mark.parametrize('mode', ['latched', 'dynamic'])
def test_absent_controller_buttons_do_not_count_as_a_physical_release(mode):
    reference = QuestControlReference(mode)
    first = converted(reference, 1)
    # The real APK omits both the controller and its button record together.
    lost = converted(reference, 2, hands={'left': HANDS['left']}, buttons='L,X')
    assert set(lost.poses) == {'left'}
    assert lost.reference_epoch > first.reference_epoch
    assert set(converted(reference, 3).poses) == {'left'}
    assert set(converted(reference, 4, buttons='L,R,X').poses) == set(HANDS)
    assert set(converted(reference, 5).poses) == set(HANDS)


@pytest.mark.parametrize('poll_silence', [False, True])
def test_source_gap_latches_loss_even_without_an_observed_invalid_packet(poll_silence):
    reference = QuestControlReference(source_timeout_s=.25)
    first = converted(reference, 1)
    if poll_silence:
        reference.expire(500_000_000)
        reference.expire(500_000_001)  # The same silence must not keep raising epochs.
    recovered = converted(reference, 2, stamp=510_000_000)
    assert recovered.poses == {}
    assert recovered.reference_epoch == first.reference_epoch + 1
    assert set(converted(reference, 3, stamp=520_000_000, buttons='L,R').poses) == set(HANDS)
    assert set(converted(reference, 4, stamp=530_000_000).poses) == set(HANDS)


@pytest.mark.parametrize('age_ns', [-1, 250_000_001])
def test_stale_or_future_packets_are_not_returned(age_ns):
    reference = QuestControlReference()
    sample = packet(1)
    assert reference.convert(sample, sample.acquired_ns + age_ns) is None


def test_source_regression_never_moves_freshness_watermark_backwards():
    reference = QuestControlReference()
    first = converted(reference, 10)
    old = packet(11, stamp=90_000_000)
    assert reference.convert(old, 100_000_000) is None
    assert reference.convert(old, 100_000_000) is None
    assert reference._last_source_ns == 100_000_000
    assert reference._last_sequence == 10
    recovered = converted(reference, 12)
    assert recovered.poses == {}
    assert recovered.reference_epoch == first.reference_epoch + 1
    assert set(converted(reference, 13, buttons='L,R').poses) == set(HANDS)


def test_cached_sample_is_ignored_without_resetting_a_held_reference():
    reference = QuestControlReference()
    sample = packet(1)
    first = reference.convert(sample, sample.acquired_ns)
    assert reference.convert(sample, sample.acquired_ns + 1) is None
    second = converted(reference, 2)
    assert second.reference_epoch == first.reference_epoch
    assert set(second.poses) == set(HANDS)


def test_same_packet_identity_is_required_for_tracking_hands():
    reference = QuestControlReference()
    sample = packet(1)
    tracking = dict(sample.tracking_poses)
    tracking['right_hand'] = replace(tracking['right_hand'], sequence=0)
    output = reference.convert(replace(sample, tracking_poses=tracking), sample.acquired_ns)
    assert set(output.poses) == {'left'}


def test_reference_epoch_change_requires_release_despite_continuous_stamps():
    reference = QuestControlReference()
    first = converted(reference, 1)
    sample = replace(packet(2), reference_epoch=1)
    changed = reference.convert(sample, sample.acquired_ns)
    assert changed.poses == {} and changed.reference_epoch > first.reference_epoch


def test_head_and_tracking_tf_are_unchanged_and_the_reader_sample_is_not_mutated():
    reference = QuestControlReference()
    sample = packet(1, head=transform([0., 1.6, 0.], [-30., 0., 0.]))
    original = {side: pose_matrix(pose) for side, pose in sample.poses.items()}
    output = reference.convert(sample, sample.acquired_ns)
    assert output.head is sample.head and output.tracking_poses is sample.tracking_poses
    assert output.buttons is sample.buttons
    assert output.acquired_ns == sample.acquired_ns and output.sequence == sample.sequence
    for side in HANDS:
        np.testing.assert_allclose(pose_matrix(sample.poses[side]), original[side])
        assert not np.allclose(pose_matrix(output.poses[side]), original[side])


def test_explicit_dynamic_mode_retains_legacy_no_head_support():
    reference = QuestControlReference('dynamic')
    sample = packet(1, head=None)
    output = reference.convert(sample, sample.acquired_ns)
    assert set(output.poses) == set(HANDS)
    for side in HANDS:
        np.testing.assert_allclose(pose_matrix(output.poses[side]), pose_matrix(sample.poses[side]))


def test_bad_mode_rejected():
    with pytest.raises(ValueError, match='head_reference_mode'):
        QuestControlReference('automatic')
