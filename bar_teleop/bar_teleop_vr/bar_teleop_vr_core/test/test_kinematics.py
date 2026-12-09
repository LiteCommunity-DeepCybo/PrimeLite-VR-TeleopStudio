"""Meaningful kinematic/safety checks without ROS or VR hardware."""

from bar_teleop_ik.model import canonical_model_path
from bar_teleop_vr.kinematics import _rotation_error, KinematicChain
import numpy as np
import pytest


MIXED_URDF = """<robot name="mixed">
  <link name="base"/><link name="mount"/><link name="a"/>
  <link name="b"/><link name="tip"/>
  <joint name="mount" type="fixed"><parent link="base"/><child link="mount"/>
    <origin xyz="1 0 0" rpy="0 0 1.5707963267948966"/></joint>
  <joint name="rotate" type="revolute"><parent link="mount"/><child link="a"/>
    <axis xyz="0 0 2"/><limit lower="-3.141592653589793" upper="3.141592653589793"/></joint>
  <joint name="slide" type="prismatic"><parent link="a"/><child link="b"/>
    <origin xyz="1 0 0"/><axis xyz="1 0 0"/><limit lower="0" upper="1"/></joint>
  <joint name="tool" type="fixed"><parent link="b"/><child link="tip"/>
    <origin xyz="0 0 0.2" rpy="0.3 -0.2 0.4"/></joint>
</robot>"""


@pytest.fixture
def mixed():
    # Deliberately reverse the serial order to check the public joint order.
    return KinematicChain(MIXED_URDF, "base", "tip", ["slide", "rotate"])


def test_fixed_origins_prismatic_and_caller_order(mixed):
    pose = mixed.forward([0.25, np.pi / 2])
    np.testing.assert_allclose(pose[:3, 3], [-0.25, 0, 0.2], atol=1e-12)
    np.testing.assert_allclose(mixed.lower, [0, -np.pi])
    np.testing.assert_allclose(mixed.upper, [1, np.pi])


def test_analytic_jacobian_matches_finite_differences(mixed):
    q = np.array([0.4, -0.6])
    reference = mixed.forward(q)
    numerical = np.zeros((6, 2))
    epsilon = 1e-6
    for index in range(2):
        plus, minus = q.copy(), q.copy()
        plus[index] += epsilon
        minus[index] -= epsilon
        forward, backward = mixed.forward(plus), mixed.forward(minus)
        numerical[:3, index] = (forward[:3, 3] - backward[:3, 3]) / (2 * epsilon)
        numerical[3:, index] = (
            _rotation_error(forward[:3, :3], reference[:3, :3])
            - _rotation_error(backward[:3, :3], reference[:3, :3])
        ) / (2 * epsilon)
    np.testing.assert_allclose(mixed.jacobian(q), numerical, atol=1e-8)


def test_reachable_pose_solves_and_seed_is_not_mutated(mixed):
    seed = np.array([0.1, -0.2])
    result = mixed.solve(mixed.forward([0.7, 0.8]), seed)
    assert result.success
    assert result.position_error < 0.002
    assert result.orientation_error < 0.02
    np.testing.assert_array_equal(seed, [0.1, -0.2])


def test_unreachable_target_never_exceeds_limits(mixed):
    target = mixed.forward([0, 0])
    target[:3, 3] = [30, 20, 10]
    result = mixed.solve(target, [20, -20], timeout_s=0.02)
    assert not result.success
    assert np.all(np.isfinite(result.q))
    assert np.all(result.q >= mixed.lower)
    assert np.all(result.q <= mixed.upper)


def test_exact_pi_rotation_does_not_disappear(mixed):
    target = mixed.forward([0.3, np.pi])
    result = mixed.solve(target, [0.3, 0.0], timeout_s=0.05)
    assert result.success
    assert result.orientation_error < 0.02
    error = _rotation_error(np.diag([1, -1, -1]), np.eye(3))
    np.testing.assert_allclose(np.linalg.norm(error), np.pi)


@pytest.mark.parametrize("replacement, message", [
    ('<axis xyz="0 0 0"/>', "zero axis"),
    ('<axis xyz="nan 0 1"/>', "finite numbers"),
    ('<axis xyz="0 1"/>', "finite numbers"),
])
def test_invalid_axes_fail_loud(replacement, message):
    xml = MIXED_URDF.replace('<axis xyz="0 0 2"/>', replacement)
    with pytest.raises(ValueError, match=message):
        KinematicChain(xml, "base", "tip", ["slide", "rotate"])


@pytest.mark.parametrize("replacement", [
    '<limit lower="-inf" upper="3"/>',
    '<limit upper="3"/>',
    '<limit lower="2" upper="1"/>',
    '',
])
def test_unbounded_or_bad_limits_fail_loud(replacement):
    xml = MIXED_URDF.replace(
        '<limit lower="-3.141592653589793" upper="3.141592653589793"/>', replacement
    )
    with pytest.raises(ValueError, match="limits"):
        KinematicChain(xml, "base", "tip", ["slide", "rotate"])


def test_missing_joint_or_disconnected_tip_fail_loud():
    with pytest.raises(ValueError, match="Joint names do not match"):
        KinematicChain(MIXED_URDF, "base", "tip", ["rotate"])
    with pytest.raises(ValueError, match="No URDF path"):
        KinematicChain(MIXED_URDF, "tip", "base", ["slide", "rotate"])


def test_invalid_input_is_rejected(mixed):
    with pytest.raises(ValueError, match="finite joint positions"):
        mixed.forward([np.nan, 0])
    target = np.eye(4)
    target[0, 0] = -1  # A reflection is not a rotation.
    with pytest.raises(ValueError, match="proper rotation"):
        mixed.solve(target, [0, 0])
    with pytest.raises(ValueError, match="positive"):
        mixed.solve(np.eye(4), [0, 0], timeout_s=0)


@pytest.mark.parametrize("side", ["left", "right"])
def test_canonical_lite_seven_dof_chain(side):
    try:
        source = canonical_model_path()
    except FileNotFoundError:
        pytest.skip('Canonical lite_urdf is neither checked out nor installed')
    suffixes = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch",
                "wrist_yaw", "wrist_roll", "wrist_pitch"]
    chain = KinematicChain(source.read_text(), "world_root", f"{side}_gripper_tip_middle_link",
                           [f"{side}_{suffix}" for suffix in suffixes])
    # Its geometric sections are numeric even before ros2_control xacro is expanded.
    seed = (chain.lower + chain.upper) / 2
    target_q = np.clip(
        seed + [0.12, -0.08, 0.1, 0.08, 0.04, -0.06, 0.07], chain.lower, chain.upper)
    result = chain.solve(chain.forward(target_q), seed)
    assert result.success
    assert result.position_error <= 0.002
    assert result.orientation_error <= 0.02
    assert np.all(result.q >= chain.lower)
    assert np.all(result.q <= chain.upper)
    stationary = chain.solve(chain.forward(seed), seed)
    assert stationary.success and stationary.iterations == 0
    np.testing.assert_array_equal(stationary.q, seed)
