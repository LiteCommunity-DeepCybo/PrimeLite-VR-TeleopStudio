"""VR 策略源契约测试：无 ROS、无硬件。

位姿语义来自共享的 ``PoseTeleopSource``，这里验证：
契约形状/顺序、VR 的预览帧命名、失败语义、以及经 ``MoveControllerSink``
下发到 ``task_target`` 的端到端行为。
"""

from __future__ import annotations

import numpy as np
import pytest

pytest.importorskip('dcpolicy', reason='optional Cartesian policy dependency')

from dcpolicy.clock import FakeClock
from dcpolicy.conformance import FakeSink, SourceConformance
from dcpolicy.runtime import ControlLoop, SourceArbiter
from dcpolicy.schema import ObservationSchema
from dcpolicy.source import ArmTipPose
from integrations.lite_move_controller import TARGET_POSE, MoveControllerSink

from bar_teleop_vr.abc_pose_source import VrFollowPoseSource, preview_frames, vr_pose_schema

pytestmark = pytest.mark.contract

LEFT = (0.25, -0.10, 0.40)
RIGHT = (0.25, 0.10, 0.40)
IDENTITY_Q = (0.0, 0.0, 0.0, 1.0)


def tip(position=LEFT, *, age_s=None, tracked=True) -> ArmTipPose:
    return ArmTipPose(position, IDENTITY_Q, age_s=age_s, tracked=tracked)


class FakeProvider:
    def __init__(self, payload=None):
        self.payload = payload if payload is not None else {"left": tip(LEFT), "right": tip(RIGHT)}

    def sample(self):
        return self.payload


def make_source(provider=None, **kwargs):
    clock = FakeClock(domain="control")
    source = VrFollowPoseSource(provider or FakeProvider(), clock=clock, frame="world_root", **kwargs)
    return source, clock


class TestVrFollowPoseSourceContract(SourceConformance):
    def make_source(self):
        source, clock = make_source()
        return source, clock


def test_preview_frame_names_follow_the_interface_doc() -> None:
    parent, children = preview_frames("world_root")
    assert parent == "vr_preview/world_root"
    assert children == {
        "left": "vr_preview/follow/left_hand",
        "right": "vr_preview/follow/right_hand",
    }
    # 带 namespace 的 base_link 也不应有双斜杠
    parent_ns, children_ns = preview_frames("/robot1/world_root/")
    assert parent_ns == "vr_preview/robot1/world_root"
    assert children_ns["left"] == "vr_preview/follow/left_hand"


def test_schema_matches_controller_pose_contract() -> None:
    schema = vr_pose_schema(frame="world_root")
    assert schema.ndim == 14
    assert schema.names[:7] == ("left_x", "left_y", "left_z", "left_qx", "left_qy", "left_qz", "left_qw")
    assert schema.space.value == "cartesian"
    assert schema.frame == "world_root"


def test_packet_values_keep_schema_order() -> None:
    source, clock = make_source()
    packet = source.poll(None, clock.now())
    assert packet is not None
    np.testing.assert_allclose(packet.values[:3], LEFT)
    np.testing.assert_allclose(packet.values[7:10], RIGHT)
    assert packet.source.name == "vr-teleop"


def test_released_hand_stops_the_tick() -> None:
    """松键/停用时 vr_teleop 不再发布预览 TF → provider 缺该侧 → 本拍不下发。"""
    source, clock = make_source()
    provider = source._provider  # noqa: SLF001 - 测试里直接换 payload
    provider.payload = {"left": tip(LEFT)}
    assert source.poll(None, clock.now()) is None
    assert source.stats()["missing"] == 1


def test_stale_preview_stops_the_tick() -> None:
    source, clock = make_source(max_age_s=0.05)
    source._provider.payload = {"left": tip(age_s=0.5), "right": tip(RIGHT, age_s=0.5)}  # noqa: SLF001
    assert source.poll(None, clock.now()) is None
    assert source.stats()["stale"] == 1


def test_loop_publishes_pose_targets_for_both_hands() -> None:
    source, clock = make_source()
    published: list[dict] = []
    sink = MoveControllerSink(
        source.schema,
        clock=clock,
        publish_pose=published.append,
        read_state=lambda: None,
        frame_id="world_root",
        timeout_ms=60.0,
        obs_schema=ObservationSchema(state_dims=source.schema.dims, frame=source.schema.frame),
    )
    loop = ControlLoop(sink, SourceArbiter(policy=source, clock=clock), clock=clock)
    loop.run(1, advance=1 / 30)

    assert len(published) == 1
    targets = published[0]["targets"]
    assert [t["arm"] for t in targets] == ["left", "right"]
    assert all(t["target_type"] == TARGET_POSE for t in targets)
    assert targets[0]["position"] == pytest.approx(list(LEFT))
    assert targets[0]["orientation"] == pytest.approx(list(IDENTITY_Q))


def test_recording_sink_receives_released_hand_as_hold() -> None:
    source, clock = make_source()
    sink = FakeSink(source.schema, clock=clock)
    loop = ControlLoop(sink, SourceArbiter(policy=source, clock=clock), clock=clock)
    assert loop.tick().applied is not None
    source._provider.payload = {"left": tip(LEFT)}  # noqa: SLF001
    assert loop.tick().applied is None
    assert sink.hold_count >= 1
