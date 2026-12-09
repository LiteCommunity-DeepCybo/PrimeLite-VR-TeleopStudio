import math

import numpy as np
import pytest

from bar_teleop_pico.reader import PicoReader
from bar_teleop_vr.devices import (
    HeadFrameLatch, matrix_quaternion, pose7_matrix, robot_pose,
)


class FakeSDK:
    SNAPSHOT_API_VERSION = 1
    timestamp = 1
    head = [0, 0, 0, 0, 0, 0, 1]
    left = [0.2, 0.3, -0.5, 0, 0, 0, 1]
    right = [0, 0, 0, 0, 0, 0, 0]
    follow = True
    epoch = 0

    left_age = 0.0
    right_age = 0.0
    left_timestamp = None
    right_timestamp = None
    right_follow = None
    right_reset = False
    head_age = 0.0
    head_timestamp = None

    def get_snapshot(self):
        def state(pose, age=0.0, source=None):
            return dict(pose=pose, valid=True,
                        source_timestamp_ns=self.timestamp if source is None else source,
                        age_s=age, primary=self.follow)
        snapshot = dict(
            sequence=self.timestamp, epoch=self.epoch, source_timestamp_ns=self.timestamp,
            head=state(self.head, self.head_age, self.head_timestamp),
            left=state(self.left, self.left_age, self.left_timestamp),
            right=state(self.right, self.right_age, self.right_timestamp))
        if self.right_follow is not None:
            snapshot['right']['primary'] = self.right_follow
        snapshot['right']['secondary'] = self.right_reset
        return snapshot


def test_timestamp_does_not_refresh_a_cached_source_and_invalid_side_is_omitted():
    sdk = FakeSDK()
    reader = PicoReader(sdk)
    sample = reader.read(100, now_monotonic=1.0)
    assert sample.acquired_ns == 100
    assert sample.poses['left'][0] == pytest.approx([-0.2, -0.5, 0.3])
    assert 'right' not in sample.poses
    assert reader.read(200, now_monotonic=1.1) is None
    sdk.timestamp = 2
    assert reader.read(300, now_monotonic=1.2).acquired_ns == 300


def test_missing_timestamp_api_fails_closed():
    with pytest.raises(RuntimeError, match='get_snapshot'):
        PicoReader(object())


def test_controller_with_pose_only_still_tracks_but_cannot_control_the_arm(monkeypatch):
    sdk = FakeSDK()
    sdk.right = sdk.left[:]
    unmodified_snapshot = sdk.get_snapshot

    def snapshot():
        state = unmodified_snapshot()
        state['left']['controls_valid'] = sdk.timestamp == 1
        return state

    monkeypatch.setattr(sdk, 'get_snapshot', snapshot)
    reader = PicoReader(sdk)
    assert set(reader.read(100).poses) == {'left', 'right'}
    sdk.timestamp = 2
    assert not reader.read(200).poses  # Loss revokes the previous control reference.
    sdk.timestamp = 3
    sample = reader.read(300)
    assert set(sample.poses) == {'right'} and not sample.buttons['X']
    assert reader.tracking_samples['left_hand'].pose is not None
    assert reader.tracking_samples['left_hand'].acquired_ns == 300


def test_one_controller_cannot_be_kept_fresh_by_global_head_packets():
    sdk = FakeSDK()
    reader = PicoReader(sdk, source_timeout_s=0.15)
    assert 'left' in reader.read(100, now_monotonic=1.0).poses
    sdk.timestamp = 2
    sdk.left_age = 0.2
    sample = reader.read(200, now_monotonic=1.1)
    assert 'left' not in sample.poses
    assert not sample.buttons.get('X', False)


def test_header_is_backdated_to_oldest_valid_native_controller_receipt():
    sdk = FakeSDK()
    sdk.left_age = 0.14
    reader = PicoReader(sdk)
    sample = reader.read(1_000_000_000, now_monotonic=1.0)
    assert sample.acquired_ns <= 860_000_000
    assert 1_000_000_000 - sample.acquired_ns <= 140_000_001
    # A newer right-hand acquisition cannot refresh the cached left hand.
    sdk.timestamp = 2
    sdk.right = sdk.left[:]
    sdk.right_age = 0.01
    sdk.left_age = 0.145
    sample = reader.read(1_005_000_000, now_monotonic=1.005)
    assert sample.acquired_ns <= 860_000_000


def test_expired_invalid_side_does_not_backdate_fresh_valid_hand():
    sdk = FakeSDK()
    sdk.left_age = 0.3
    sdk.right = sdk.left[:]
    sdk.right_age = 0.01
    reader = PicoReader(sdk)
    sample = reader.read(1_000_000_000, now_monotonic=1.0)
    assert set(sample.poses) == {'right'}
    assert sample.acquired_ns == 990_000_000


def test_head_or_newer_hand_updates_do_not_republish_same_common_source_stamp():
    sdk = FakeSDK()
    sdk.right = sdk.left[:]
    sdk.left_timestamp = 1
    reader = PicoReader(sdk)
    first = reader.read(1_000_000_000, now_monotonic=1.0)
    assert first.poses
    # Only head/right update; the oldest valid controller is still the same
    # acquisition. Re-publishing would repeat its header (or jitter backwards).
    sdk.timestamp = 2
    sdk.left_age = 0.03
    assert reader.read(1_030_000_000, now_monotonic=1.03) is None
    sdk.timestamp = 3
    sdk.left_age = 0.06
    assert reader.read(1_059_999_900, now_monotonic=1.06) is None
    sdk.timestamp = 4
    sdk.left_timestamp = 4
    sdk.left_age = 0.0
    next_sample = reader.read(1_090_000_000, now_monotonic=1.09)
    assert next_sample.poses and next_sample.reference_epoch == 0
    assert next_sample.acquired_ns > first.acquired_ns
    # Tracking loss is delivered immediately even if common source cannot advance.
    sdk.timestamp = 5
    sdk.left_age = 0.2
    lost = reader.read(1_100_000_000, now_monotonic=1.1)
    assert not lost.poses and lost.reference_epoch == 1


def test_head_only_updates_are_available_without_refreshing_cached_controllers():
    sdk = FakeSDK()
    sdk.left_timestamp = 1
    reader = PicoReader(sdk)
    first = reader.read(1_000_000_000, now_monotonic=1.0)
    assert first.head is reader.head_sample
    sdk.timestamp = 2
    sdk.left_age = 0.03
    sdk.head = [0.1, 1.6, -0.2, 0, 0, 0, 1]
    assert reader.read(1_030_000_000, now_monotonic=1.03) is None
    head = reader.head_sample
    assert head.sequence > first.head.sequence
    assert head.acquired_ns == 1_030_000_000
    assert head.pose[0] == pytest.approx([-0.1, -0.2, 1.6])
    assert head.reference_epoch == first.head.reference_epoch


def test_hand_updates_do_not_refresh_or_recompute_a_cached_head_pose():
    sdk = FakeSDK()
    sdk.head_timestamp = 1
    sdk.head_age = 0.04
    reader = PicoReader(sdk)
    first = reader.read(1_000_000_000, now_monotonic=1.0)
    head = reader.head_sample
    assert head.acquired_ns == 960_000_000
    sdk.timestamp = 2
    sdk.head_age = 0.07
    sdk.head = [0.5, 0, 0, 0, 0, 0, 1]
    sample = reader.read(1_030_000_000, now_monotonic=1.03)
    assert sample.acquired_ns > first.acquired_ns
    assert sample.head is head
    assert reader.head_sample is head
    assert reader.read(1_040_000_000, now_monotonic=1.04) is None
    assert reader.head_sample is head


def test_head_expiry_is_checked_without_new_sdk_packets_and_recovers_only_on_new_source():
    sdk = FakeSDK()
    reader = PicoReader(sdk)
    first = reader.read(1_000_000_000, now_monotonic=1.0)
    sdk.head_age = 0.16
    assert reader.read(1_160_000_000, now_monotonic=1.16) is None
    invalid = reader.head_sample
    assert invalid.pose is None
    assert invalid.sequence > first.head.sequence
    assert reader.read(1_170_000_000, now_monotonic=1.17) is None
    assert reader.head_sample is invalid
    # An impossible age decrease on the same source cannot resurrect it.
    sdk.head_age = 0.0
    reader.read(1_180_000_000, now_monotonic=1.18)
    assert reader.head_sample is invalid
    sdk.timestamp = 2
    reader.read(1_190_000_000, now_monotonic=1.19)
    assert reader.head_sample.pose is not None
    assert reader.head_sample.sequence > invalid.sequence


@pytest.mark.parametrize('invalid_pose', [
    [0, 0, 0, 0, 0, 0, 0], [0, 0, float('nan'), 0, 0, 0, 1],
])
def test_invalid_head_does_not_invalidate_or_reset_valid_controllers(invalid_pose):
    sdk = FakeSDK()
    reader = PicoReader(sdk)
    first = reader.read(1_000_000_000, now_monotonic=1.0)
    sdk.timestamp = 2
    sdk.head = invalid_pose
    sample = reader.read(1_030_000_000, now_monotonic=1.03)
    assert sample.poses == first.poses
    assert sample.reference_epoch == first.reference_epoch
    assert sample.head.pose is None


@pytest.mark.parametrize('world_frame', [False, True])
def test_head_always_reports_full_tracking_pose_despite_hand_reference_settings(world_frame):
    sdk = FakeSDK()
    sdk.head = [0.3, 1.4, -0.2, 0.2, 0.3, 0.4, 0.8]
    reader = PicoReader(sdk, world_frame=world_frame, head_yaw_only=True)
    first = reader.read(1_000_000_000, now_monotonic=1.0)
    position, quaternion = robot_pose(pose7_matrix(sdk.head))
    assert first.head.pose[0] == pytest.approx(position)
    assert first.head.pose[1] == pytest.approx(quaternion)
    sdk.timestamp = 2
    sdk.head = [0.5, 1.6, 0.1, -0.3, 0.2, 0.1, 0.9]
    second = reader.read(1_030_000_000, now_monotonic=1.03)
    # A held hand keeps its own initial frame while head tracking remains live.
    assert second.poses == first.poses
    position, quaternion = robot_pose(pose7_matrix(sdk.head))
    assert second.head.pose[0] == pytest.approx(position)
    assert second.head.pose[1] == pytest.approx(quaternion)


def test_head_reference_epoch_is_independent_of_controller_tracking_loss():
    sdk = FakeSDK()
    reader = PicoReader(sdk)
    first = reader.read(1_000_000_000, now_monotonic=1.0)
    sdk.timestamp = 2
    sdk.left_age = 0.2
    sample = reader.read(1_030_000_000, now_monotonic=1.03)
    assert not sample.poses
    assert sample.reference_epoch > first.reference_epoch
    assert sample.head.pose is not None
    assert sample.head.reference_epoch == first.head.reference_epoch


@pytest.mark.parametrize('restart', ['native_epoch', 'source_clock'])
def test_head_restart_changes_its_reference_epoch_and_accepts_new_native_source(restart):
    sdk = FakeSDK()
    sdk.timestamp = 100
    reader = PicoReader(sdk)
    first = reader.read(1_000_000_000, now_monotonic=1.0)
    if restart == 'native_epoch':
        sdk.epoch = 1
        sdk.timestamp = 101
    else:
        sdk.timestamp = 1
    sample = reader.read(1_030_000_000, now_monotonic=1.03)
    assert not sample.poses  # Existing controller restart barrier is unchanged.
    assert sample.head.pose is not None
    assert sample.head.reference_epoch > first.head.reference_epoch
    assert sample.head.sequence > first.head.sequence
    assert sample.head.acquired_ns == 1_030_000_000


def test_tracking_hand_poses_keep_native_origin_despite_independent_clutch_frames():
    sdk = FakeSDK()
    sdk.head = [0.1, 1.0, -0.2, 0, 0, 0, 1]
    sdk.left = [0.4, 1.2, -0.6, 0.2, 0.3, 0.4, 0.8]
    sdk.right = [-0.4, 1.2, -0.6, 0, 0, 0, 1]
    sdk.right_follow = False
    reader = PicoReader(sdk)
    first = reader.read(1_000_000_000, now_monotonic=1.0)
    raw_left = robot_pose(pose7_matrix(sdk.left))
    assert reader.tracking_samples['head'] is first.head
    assert reader.tracking_samples['left_hand'].pose == raw_left
    assert first.poses['left'][0] != raw_left[0]

    sdk.timestamp = 2
    sdk.head = [0.3, 1.1, -0.4, 0, math.sin(0.2), 0, math.cos(0.2)]
    sdk.right_follow = True  # Right freezes a different reference than left.
    second = reader.read(1_030_000_000, now_monotonic=1.03)
    assert second.poses['left'] == first.poses['left']
    assert second.poses['right'] != first.poses['right']
    assert reader.tracking_samples['left_hand'].pose == raw_left
    assert reader.tracking_samples['right_hand'].pose == robot_pose(pose7_matrix(sdk.right))
    assert all(sample.reference_epoch == 0 for sample in reader.tracking_samples.values())


def test_fresh_tracking_hand_advances_when_combined_control_sample_cannot_advance():
    sdk = FakeSDK()
    sdk.left_timestamp = sdk.head_timestamp = 1
    sdk.right = sdk.left[:]
    reader = PicoReader(sdk)
    reader.read(1_000_000_000, now_monotonic=1.0)
    old = reader.tracking_samples.copy()
    sdk.timestamp = 2
    sdk.left_age = sdk.head_age = 0.03
    sdk.right_age = 0.01
    sdk.right = [0.6, 0.7, -0.8, 0, 0, 0, 1]
    assert reader.read(1_030_000_000, now_monotonic=1.03) is None
    assert reader.tracking_samples['left_hand'] is old['left_hand']
    assert reader.tracking_samples['head'] is old['head']
    right = reader.tracking_samples['right_hand']
    assert right.sequence > old['right_hand'].sequence
    assert right.acquired_ns == 1_020_000_000
    assert right.pose[0] == pytest.approx([-0.6, -0.8, 0.7])


def test_raw_hand_expiry_does_not_require_an_sdk_packet_or_recover_a_cached_source():
    sdk = FakeSDK()
    reader = PicoReader(sdk)
    reader.read(1_000_000_000, now_monotonic=1.0)
    previous = reader.tracking_samples['left_hand']
    sdk.left_age = 0.16
    assert reader.read(1_160_000_000, now_monotonic=1.16) is None
    invalid = reader.tracking_samples['left_hand']
    assert invalid.pose is None and invalid.sequence > previous.sequence
    sdk.left_age = 0.0
    reader.read(1_170_000_000, now_monotonic=1.17)
    assert reader.tracking_samples['left_hand'] is invalid
    sdk.timestamp = 2
    reader.read(1_180_000_000, now_monotonic=1.18)
    recovered = reader.tracking_samples['left_hand']
    assert recovered.pose is not None and recovered.sequence > invalid.sequence
    assert recovered.reference_epoch == previous.reference_epoch


def test_native_hand_tracking_remains_available_when_head_is_invalid():
    sdk = FakeSDK()
    sdk.head = [0, 0, 0, 0, 0, 0, 0]
    reader = PicoReader(sdk)
    reader.read(1_000_000_000, now_monotonic=1.0)
    assert reader.tracking_samples['head'].pose is None
    assert reader.tracking_samples['left_hand'].pose == robot_pose(pose7_matrix(sdk.left))
    assert reader.tracking_samples['right_hand'].pose is None


def test_raw_hand_reference_changes_only_with_native_tracking_restart():
    sdk = FakeSDK()
    reader = PicoReader(sdk)
    reader.read(1_000_000_000, now_monotonic=1.0)
    sdk.timestamp = 2
    sdk.left_age = 0.2
    lost = reader.read(1_030_000_000, now_monotonic=1.03)
    assert lost.reference_epoch == 1
    assert reader.tracking_samples['left_hand'].reference_epoch == 0
    sdk.timestamp = 3
    sdk.left_age = 0.0
    sdk.epoch = 1
    restarted = reader.read(1_060_000_000, now_monotonic=1.06)
    assert restarted.reference_epoch == 2
    assert all(sample.reference_epoch == 1 for sample in reader.tracking_samples.values())
    assert reader.tracking_samples['left_hand'].pose is not None


@pytest.mark.parametrize('control', ['follow', 'reset'])
def test_control_edge_is_faulted_and_persisted_when_common_source_cannot_advance(control):
    sdk = FakeSDK()
    sdk.right = sdk.left[:]
    sdk.left_timestamp = 1
    reader = PicoReader(sdk)
    assert reader.read(1_000_000_000, now_monotonic=1.0).reference_epoch == 0
    sdk.timestamp = 2
    sdk.left_age = 0.03
    if control == 'follow':
        sdk.right_follow = False
    else:
        sdk.right_reset = True
    edge = reader.read(1_030_000_000, now_monotonic=1.03)
    assert not edge.poses and edge.reference_epoch == 1
    sdk.timestamp = 3
    sdk.left_timestamp = 3
    sdk.left_age = 0.0
    recovered = reader.read(1_060_000_000, now_monotonic=1.06)
    assert recovered.poses and recovered.reference_epoch == 1


def test_source_gap_emits_invalid_before_rebuilding_frozen_head_reference():
    sdk = FakeSDK()
    reader = PicoReader(sdk)
    assert reader.read(1_000_000_000, now_monotonic=1.0).poses
    # No new SDK packet during the gap must not silently reset the latch.
    assert reader.read(1_190_000_000, now_monotonic=1.19) is None
    sdk.timestamp = 2
    sdk.head = [0, 0, 0, 0, math.sin(0.1), 0, math.cos(0.1)]
    sample = reader.read(1_200_000_000, now_monotonic=1.2)
    assert not sample.poses and not sample.buttons
    assert sample.reference_epoch == 1
    sdk.timestamp = 3
    recovered = reader.read(1_210_000_000, now_monotonic=1.21)
    assert recovered.poses and recovered.reference_epoch == 1


def test_native_epoch_change_emits_invalid_even_if_disconnect_sample_was_coalesced():
    sdk = FakeSDK()
    reader = PicoReader(sdk)
    assert reader.read(100, now_monotonic=1.0).poses
    sdk.timestamp = 2
    sdk.epoch = 1
    sample = reader.read(200, now_monotonic=1.1)
    assert not sample.poses and not sample.buttons
    assert sample.reference_epoch == 1
    sdk.timestamp = 3
    # Later valid samples persist the epoch even if DDS drops the invalid one.
    recovered = reader.read(300, now_monotonic=1.2)
    assert recovered.poses and recovered.reference_epoch == 1


def test_single_side_tracking_loss_persists_reference_epoch_after_recovery():
    sdk = FakeSDK()
    reader = PicoReader(sdk)
    assert reader.read(100, now_monotonic=1.0).reference_epoch == 0
    sdk.timestamp = 2
    sdk.left_age = 0.2
    lost = reader.read(200, now_monotonic=1.1)
    assert not lost.poses and lost.reference_epoch == 1
    sdk.timestamp = 3
    sdk.left_age = 0.0
    recovered = reader.read(300, now_monotonic=1.2)
    assert recovered.poses and recovered.reference_epoch == 1


def test_timestamp_regression_cannot_emit_held_pose_in_old_reference_frame():
    sdk = FakeSDK()
    sdk.timestamp = 100
    reader = PicoReader(sdk)
    assert reader.read(100, now_monotonic=1.0).poses
    sdk.timestamp = 1
    assert not reader.read(200, now_monotonic=1.1).poses


def test_freeze_head_yaw_until_release_and_missing_head_does_not_recover_mid_hold():
    latch = HeadFrameLatch()
    head0 = pose7_matrix([0, 0, 0, 0, 0, 0, 1])
    head1 = pose7_matrix([1, 0, 0, 0, math.sin(0.3), 0, math.cos(0.3)])
    assert np.allclose(latch.resolve('left', head0, True), head0)
    assert np.allclose(latch.resolve('left', head1, True), head0)
    latch.resolve('left', head1, False)
    assert np.allclose(latch.resolve('left', head1, True), head1)
    assert latch.resolve('right', None, True) is None
    assert latch.resolve('right', head1, True) is None


def test_head_yaw_latch_discards_pitch_and_roll():
    latch = HeadFrameLatch()
    pitched = pose7_matrix([0, 0, 0, math.sin(0.2), 0, 0, math.cos(0.2)])
    frame = latch.resolve('left', pitched, True)
    assert np.allclose(frame[:3, :3], np.eye(3))


def test_orientation_and_position_share_the_same_axis_mapping():
    transform = pose7_matrix([1, 2, 3, 0, math.sin(math.pi / 4), 0, math.cos(math.pi / 4)])
    position, quaternion = robot_pose(transform)
    assert position == pytest.approx([-1, 3, 2])
    # A rotation about OpenXR +Y becomes rotation about robot +Z.
    assert abs(quaternion[2]) == pytest.approx(math.sin(math.pi / 4))
    assert abs(quaternion[3]) == pytest.approx(math.cos(math.pi / 4))


@pytest.mark.parametrize('quaternion', [[0, 0, 0, 0], [0, 0, 0, float('nan')]])
def test_untracked_or_nonfinite_pose_is_rejected(quaternion):
    with pytest.raises(ValueError):
        pose7_matrix([0, 0, 0] + quaternion)


@pytest.mark.parametrize('axis', [0, 1, 2])
def test_half_turn_matrix_conversion(axis):
    quaternion = np.zeros(4)
    quaternion[axis] = 1
    transform = pose7_matrix([0, 0, 0] + quaternion.tolist())
    assert abs(np.dot(matrix_quaternion(transform[:3, :3]), quaternion)) == pytest.approx(1)
