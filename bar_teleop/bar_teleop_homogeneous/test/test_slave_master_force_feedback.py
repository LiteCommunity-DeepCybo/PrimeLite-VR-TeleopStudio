from __future__ import annotations

from bar_teleop.master_slave_bridge import TELEOP_JOINTS
from bar_teleop.slave_master_force_feedback import (
    build_effort_command,
    ForceFeedbackConfig,
    LowpassEffortMapper,
)
from builtin_interfaces.msg import Time


def test_effort_feedback_uses_configured_sign_and_scale() -> None:
    mapper = LowpassEffortMapper(
        ForceFeedbackConfig(
            feedback_joints=("left_gripper",),
            feedback_scale=0.5,
            feedback_sign=-1.0,
            max_effort=10.0,
            effort_deadband=0.0,
            lowpass_cutoff_hz=0.0,
        )
    )

    assert mapper.map_efforts({"left_gripper": 2.0}, dt=None) == {
        "left_gripper": -1.0,
    }


def test_deadband_removes_small_effort_noise() -> None:
    mapper = LowpassEffortMapper(
        ForceFeedbackConfig(
            feedback_joints=("right_gripper",),
            feedback_scale=1.0,
            max_effort=10.0,
            effort_deadband=0.2,
            lowpass_cutoff_hz=0.0,
        )
    )

    assert mapper.map_efforts({"right_gripper": 0.19}, dt=None) == {
        "right_gripper": 0.0,
    }


def test_lowpass_filter_converges_toward_input() -> None:
    mapper = LowpassEffortMapper(
        ForceFeedbackConfig(
            feedback_joints=("left_gripper",),
            feedback_scale=1.0,
            feedback_sign=1.0,
            max_effort=10.0,
            effort_deadband=0.0,
            lowpass_cutoff_hz=1.0,
        )
    )

    first = mapper.map_efforts({"left_gripper": 1.0}, dt=0.1)["left_gripper"]
    second = mapper.map_efforts({"left_gripper": 1.0}, dt=0.1)["left_gripper"]

    assert 0.0 < first < second < 1.0


def test_effort_is_clamped_per_joint() -> None:
    mapper = LowpassEffortMapper(
        ForceFeedbackConfig(
            feedback_joints=("left_gripper", "right_gripper"),
            feedback_scale=10.0,
            feedback_sign=1.0,
            max_effort=0.4,
            effort_deadband=0.0,
            lowpass_cutoff_hz=0.0,
        )
    )

    assert mapper.map_efforts(
        {"left_gripper": 1.0, "right_gripper": -1.0}, dt=None
    ) == {
        "left_gripper": 0.4,
        "right_gripper": -0.4,
    }


def test_effort_slew_rate_limits_output_step() -> None:
    mapper = LowpassEffortMapper(
        ForceFeedbackConfig(
            feedback_joints=("left_gripper",),
            feedback_scale=1.0,
            feedback_sign=1.0,
            max_effort=10.0,
            effort_deadband=0.0,
            lowpass_cutoff_hz=0.0,
            effort_slew_rate=0.5,
        )
    )

    assert mapper.map_efforts({"left_gripper": 2.0}, dt=0.1) == {
        "left_gripper": 0.05,
    }


def test_reset_clears_filtered_state() -> None:
    mapper = LowpassEffortMapper(
        ForceFeedbackConfig(
            feedback_joints=("left_gripper",),
            feedback_scale=1.0,
            feedback_sign=1.0,
            max_effort=10.0,
            effort_deadband=0.0,
            lowpass_cutoff_hz=1.0,
        )
    )
    mapper.map_efforts({"left_gripper": 1.0}, dt=0.1)

    mapper.reset()

    assert mapper.filtered == {"left_gripper": 0.0}


def test_missing_effort_outputs_zero_feedback() -> None:
    mapper = LowpassEffortMapper(
        ForceFeedbackConfig(
            feedback_joints=("left_gripper",),
            feedback_scale=1.0,
            max_effort=10.0,
            effort_deadband=0.0,
            lowpass_cutoff_hz=0.0,
        )
    )

    assert mapper.map_efforts({}, dt=None) == {"left_gripper": 0.0}


def test_build_effort_command_preserves_full_joint_order() -> None:
    master_positions = {
        "left_shoulder_pitch": 0.25,
        "left_gripper": 0.032,
        "right_gripper": 0.014,
    }
    feedback_efforts = {
        "left_gripper": -0.2,
        "right_gripper": 0.1,
    }

    msg = build_effort_command(
        TELEOP_JOINTS,
        master_positions,
        feedback_efforts,
        Time(sec=12, nanosec=34),
        {"left_gripper": 0.3},
    )

    assert tuple(msg.joint_names) == TELEOP_JOINTS
    assert msg.header.stamp.sec == 12
    assert msg.position[TELEOP_JOINTS.index("left_shoulder_pitch")] == 0.25
    assert msg.position[TELEOP_JOINTS.index("left_gripper")] == 0.032
    assert msg.effort[TELEOP_JOINTS.index("left_gripper")] == -0.2
    assert msg.effort[TELEOP_JOINTS.index("right_gripper")] == 0.1
    assert msg.damping[TELEOP_JOINTS.index("left_gripper")] == 0.3
    assert msg.damping[TELEOP_JOINTS.index("right_gripper")] == 0.0
    assert sum(
        abs(value)
        for index, value in enumerate(msg.effort)
        if msg.joint_names[index] not in feedback_efforts
    ) == 0.0
    assert list(msg.velocity) == [0.0] * len(TELEOP_JOINTS)
    assert list(msg.stiffness) == [0.0] * len(TELEOP_JOINTS)
    assert sum(
        abs(value)
        for index, value in enumerate(msg.damping)
        if msg.joint_names[index] != "left_gripper"
    ) == 0.0
