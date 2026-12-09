from bar_teleop.master_slave_bridge import (
    clamp_gripper_position,
    GRIPPER_MAX_POSITION_M,
    GRIPPER_MIN_POSITION_M,
)


def test_gripper_position_clamp_uses_meter_limits() -> None:
    assert clamp_gripper_position(-1.0) == GRIPPER_MIN_POSITION_M
    assert clamp_gripper_position(0.02) == 0.02
    assert clamp_gripper_position(1.0) == GRIPPER_MAX_POSITION_M
