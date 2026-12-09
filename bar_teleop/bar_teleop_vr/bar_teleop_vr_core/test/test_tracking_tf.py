"""TF follows source identities, tracking frames and ages, never timer ticks."""

from types import SimpleNamespace

import pytest

pytest.importorskip('tf2_ros')
from bar_teleop_vr.devices import PoseSample
from bar_teleop_vr import tracking_tf


def make_broadcaster(monkeypatch, *, namespace='/robot1', overrides=None,
                     reference_frame='tracking/session_test'):
    params = {'source_timeout_s': .15, **(overrides or {})}
    batches = []
    factories = []

    def factory(node):
        factories.append(node)
        return SimpleNamespace(sendTransform=batches.append)

    monkeypatch.setattr(tracking_tf, 'TransformBroadcaster', factory)
    node = SimpleNamespace(
        declare_parameter=lambda name, default: params.setdefault(name, default),
        get_parameter=lambda name: SimpleNamespace(value=params[name]),
        get_namespace=lambda: namespace,
    )
    broadcaster = tracking_tf.TrackingTFBroadcaster(
        node, device='pico', reference_frame=reference_frame)
    return broadcaster, batches, factories


def sample(stamp=950_000_000, sequence=1, epoch=0):
    return PoseSample(stamp, sequence, ([.1, -.3, 1.5], [0., 0., 0., 2.]), epoch)


def test_tf_uses_tracking_frame_and_per_device_acquisition_time(monkeypatch):
    broadcaster, batches, _ = make_broadcaster(monkeypatch)
    broadcaster.publish({'head': sample(), 'left_hand': sample(900_000_000)}, 1_000_000_000)
    assert len(batches) == 1
    head, left = batches[0]
    assert head.header.frame_id == left.header.frame_id == 'tracking/session_test/epoch_0'
    assert head.child_frame_id == 'robot1/pico/head'
    assert left.child_frame_id == 'robot1/pico/left_hand'
    assert head.header.stamp.nanosec == 950_000_000
    assert left.header.stamp.nanosec == 900_000_000
    assert head.transform.translation.z == 1.5
    assert head.transform.rotation.w == 1.0
    # New head cannot cause the older left-hand timestamp to advance.
    broadcaster.publish({'head': sample(990_000_000, 2), 'left_hand': sample(900_000_000)},
                        1_000_000_000)
    assert [tf.child_frame_id for tf in batches[-1]] == ['robot1/pico/head']
    assert len(batches) == 2


def test_cache_invalid_and_expired_samples_never_refresh_tf(monkeypatch):
    broadcaster, batches, _ = make_broadcaster(monkeypatch)
    broadcaster.publish({'head': sample()}, 1_000_000_000)
    for now in (1_010_000_000, 2_000_000_000):
        broadcaster.publish({'head': sample()}, now)
    broadcaster.publish({'head': PoseSample(1_000_000_000, 2)}, 1_000_000_000)
    broadcaster.publish({'head': sample(700_000_000, 3)}, 1_000_000_000)
    broadcaster.publish({'head': sample(1_100_000_000, 4)}, 1_000_000_000)
    broadcaster.publish({'head': sample(940_000_000, 5)}, 1_000_000_000)
    assert len(batches) == 1
    broadcaster.publish({'head': sample(990_000_000, 6)}, 1_000_000_000)
    assert len(batches) == 2


def test_reference_restart_does_not_reuse_previous_epoch(monkeypatch):
    broadcaster, batches, _ = make_broadcaster(monkeypatch)
    broadcaster.publish({'head': sample()}, 1_000_000_000)
    broadcaster.publish({'head': sample(900_000_000, 1, epoch=1)}, 1_000_000_000)
    assert len(batches) == 2
    assert batches[-1][0].header.frame_id == 'tracking/session_test/epoch_1'


def test_explicit_prefix_and_disable_support_embedding_in_another_stack(monkeypatch):
    broadcaster, batches, _ = make_broadcaster(
        monkeypatch, overrides={'tf_frame_prefix': '/operator/one/'})
    broadcaster.publish({'right_hand': sample()}, 1_000_000_000)
    assert batches[0][0].child_frame_id == 'operator/one/right_hand'
    disabled, batches, factories = make_broadcaster(monkeypatch, overrides={'publish_tf': False})
    disabled.publish({'head': sample()}, 1_000_000_000)
    assert not batches and not factories


@pytest.mark.parametrize('prefix', ['has spaces', 'foo//bar', '\ninvalid'])
def test_invalid_tf_prefix_fails_early(monkeypatch, prefix):
    with pytest.raises(ValueError, match='tf_frame_prefix'):
        make_broadcaster(monkeypatch, overrides={'tf_frame_prefix': prefix})
