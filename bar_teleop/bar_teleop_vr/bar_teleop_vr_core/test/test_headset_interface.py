"""Head telemetry has its own frame/time and never changes hand control data."""

from types import SimpleNamespace

import pytest

from bar_teleop_vr.devices import DeviceSample, HeadSample, fill_head_pose, fill_vr_state


def header():
    return SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id='')


def pose():
    return SimpleNamespace(position=SimpleNamespace(x=0., y=0., z=0.),
                           orientation=SimpleNamespace(x=0., y=0., z=0., w=0.))


def state():
    return SimpleNamespace(header=header(), left_pose=pose(), right_pose=pose(),
                           head_header=header(), head_pose=pose())


def test_head_and_hands_keep_independent_time_and_reference_frames():
    head = HeadSample(2_000_000_123, 17, ([.2, -.3, 1.6], [0., .6, 0., .8]), 3)
    sample = DeviceSample(1_950_000_000, 9,
                          {'left': ([.1, .2, .3], [0., 0., 0., 1.])},
                          {'X': True}, reference_epoch=7, head=head)
    msg = state()
    fill_vr_state(msg, sample, 'hands/session_one', 'tracking/session_one')
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (1, 950_000_000)
    assert msg.header.frame_id == 'hands/session_one/epoch_7'
    assert (msg.head_header.stamp.sec, msg.head_header.stamp.nanosec) == (2, 123)
    assert msg.head_header.frame_id == 'tracking/session_one/epoch_3'
    assert msg.head_valid and msg.left_valid and msg.left_follow
    assert not msg.right_valid
    assert msg.head_pose.position.z == pytest.approx(1.6)
    assert msg.head_pose.orientation.y == pytest.approx(.6)
    assert msg.head_pose.orientation.w == pytest.approx(.8)
    separate = SimpleNamespace(header=header(), pose=pose())
    assert fill_head_pose(separate, head, 'tracking/session_one')
    assert separate.header == msg.head_header
    assert separate.pose == msg.head_pose


@pytest.mark.parametrize('invalid', [
    None, HeadSample(1, 1),
    HeadSample(1, 1, ([float('nan'), 0., 0.], [0., 0., 0., 1.])),
    HeadSample(1, 1, ([0., 0., 0.], [0., 0., 0., 0.])),
    HeadSample(1, 1, ([0., 0.], [0., 0., 0., 1.])),
    HeadSample(-1, 1, ([0., 0., 0.], [0., 0., 0., 1.])),
])
def test_invalid_head_does_not_reuse_previous_pose_or_disable_valid_hand(invalid):
    msg = state()
    valid = DeviceSample(100, 1, {'left': ([1., 2., 3.], [0., 0., 0., 1.])},
                         head=HeadSample(90, 1, ([4., 5., 6.], [0., 0., 0., 1.])))
    fill_vr_state(msg, valid, 'hands')
    assert msg.head_valid
    invalid_sample = DeviceSample(200, 2, valid.poses, head=invalid)
    fill_vr_state(msg, invalid_sample, 'hands')
    assert not msg.head_valid and msg.left_valid
    assert msg.head_pose.position.x == msg.head_pose.position.y == msg.head_pose.position.z == 0.
    assert msg.head_header.stamp.sec == msg.head_header.stamp.nanosec == 0
    separate = SimpleNamespace(header=header(), pose=pose())
    assert not fill_head_pose(separate, invalid, 'tracking')


def test_legacy_sample_has_no_invented_head_pose():
    msg = state()
    fill_vr_state(msg, DeviceSample(123, 1), 'vr_head_dynamic/session_abc')
    assert not msg.head_valid
    assert msg.head_header.frame_id == 'vr_head_tracking/session_abc/epoch_0'
    assert msg.head_header.stamp.sec == msg.head_header.stamp.nanosec == 0
