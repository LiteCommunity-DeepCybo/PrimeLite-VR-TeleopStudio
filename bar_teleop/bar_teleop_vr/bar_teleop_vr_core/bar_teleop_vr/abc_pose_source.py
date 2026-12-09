"""VR 遥操的策略源：共享抽象 + 本后端的命名与 RViz 预览帧约定。

* 位姿语义（缺臂/丢跟踪/过龄 → ``None``、``require_both_arms``、统计）来自
  ``dcpolicy.source.PoseTeleopSource``；
* 本模块只额外提供**纯函数** ``preview_frames()``，把 RViz 预览帧的名字规则
  （见 INTERFACE.md：父帧 ``vr_preview/<base_link>``，子帧
  ``vr_preview/follow/<side>_hand``）集中到一处，便于测试与复用。
"""

from __future__ import annotations

from typing import Mapping

from dcpolicy.clock import Clock
from dcpolicy.schema import ActionSchema
from dcpolicy.source import PoseProvider, PoseTeleopSource, pose_schema

PREVIEW_PREFIX = "vr_preview"
ARMS: tuple[str, ...] = ("left", "right")


def preview_frames(base_link: str = "world_root") -> tuple[str, Mapping[str, str]]:
    """返回 RViz 预览树的父帧与每侧子帧（INTERFACE.md §3）。"""
    base = base_link.strip("/")
    return (
        f"{PREVIEW_PREFIX}/{base}",
        {side: f"{PREVIEW_PREFIX}/follow/{side}_hand" for side in ARMS},
    )


def vr_pose_schema(*, frame: str = "world_root", control_period: float = 1 / 30) -> ActionSchema:
    """VR 的位姿契约（双臂 14 维，CARTESIAN/ABSOLUTE，单位 m + 单位四元数）。"""
    return pose_schema(frame=frame, arms=ARMS, control_period=control_period)


class VrFollowPoseSource(PoseTeleopSource):
    """VR 跟随目标 → ``ActionPacket``。

    位姿来自 ``vr_teleop`` 每个控制周期发布的**跟随目标**（``desired_pose``，
    已应用跟随原点、position_scale、相对旋转与低通），不是原始设备 tracking 位姿；
    这让"抽象层只负责契约与派发"，而不复制 VR 侧的运动学。
    """

    def __init__(
        self,
        provider: PoseProvider,
        *,
        clock: Clock,
        schema: ActionSchema | None = None,
        frame: str = "world_root",
        max_age_s: float | None = 0.15,
        require_both_arms: bool = True,
    ) -> None:
        super().__init__(
            provider,
            clock=clock,
            schema=schema or vr_pose_schema(frame=frame),
            frame=frame,
            max_age_s=max_age_s,
            require_both_arms=require_both_arms,
            name="vr-teleop",
            version="vr-preview-follow",
        )
