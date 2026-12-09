"""Exercise native MoveIt 2 FK/Jacobians and the real KDL IK plugin."""

import subprocess
import sys

from bar_teleop_ik._moveit_backend import NativeChain
from bar_teleop_ik.kinematics import _rotation_error, KinematicChain
import numpy as np
import pytest
from scipy.spatial.transform import Rotation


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

ANCESTOR = """<link name="root"/>
  <joint name="upstream" type="revolute"><parent link="root"/><child link="base"/>
    <origin xyz="2 -3 4" rpy="0.4 -0.7 1.1"/>
    <axis xyz="1 -2 3"/><limit lower="-2" upper="2"/></joint>"""

IRRELEVANT_BRANCH = """<link name="unused"><visual><geometry>
    <mesh filename="package://does_not_exist/missing.stl"/></geometry></visual></link>
  <link name="passive"/>
  <joint name="continuous_unused" type="continuous">
    <parent link="base"/><child link="unused"/><axis xyz="0 0 1"/></joint>
  <joint name="mimic_unused" type="revolute">
    <parent link="unused"/><child link="passive"/>
    <mimic joint="continuous_unused"/></joint>"""


@pytest.fixture
def mixed():
    return KinematicChain(MIXED_URDF, 'base', 'tip', ['slide', 'rotate'])


def assert_numerical_jacobian(chain, q):
    epsilon = 1e-6
    reference = chain.forward(q)
    numerical = np.zeros((6, len(q)))
    for index in range(len(q)):
        # Native FK enforces limits. Use a second-order one-sided derivative
        # at a boundary instead of asking it to evaluate an invalid state.
        if q[index] - epsilon < chain.lower[index]:
            offsets, coefficients = (0, epsilon, 2 * epsilon), (-3, 4, -1)
        elif q[index] + epsilon > chain.upper[index]:
            offsets, coefficients = (0, -epsilon, -2 * epsilon), (3, -4, 1)
        else:
            offsets, coefficients = (epsilon, -epsilon), (1, -1)
        for offset, coefficient in zip(offsets, coefficients):
            sample = np.array(q, dtype=float)
            sample[index] += offset
            pose = chain.forward(sample)
            numerical[:3, index] += coefficient * pose[:3, 3] / (2 * epsilon)
            numerical[3:, index] += coefficient * _rotation_error(
                pose[:3, :3], reference[:3, :3]) / (2 * epsilon)
    np.testing.assert_allclose(chain.jacobian(q), numerical, atol=2e-8)


def test_real_backend_fixed_tcp_and_caller_order(mixed):
    assert isinstance(mixed._native, NativeChain)
    pose = mixed.forward([0.25, np.pi / 2])
    np.testing.assert_allclose(pose[:3, 3], [-0.25, 0, 0.2], atol=1e-12)
    np.testing.assert_allclose(mixed.lower, [0, -np.pi])
    np.testing.assert_allclose(mixed.upper, [1, np.pi])
    assert_numerical_jacobian(mixed, [0.4, -0.6])
    assert not mixed.lower.flags.writeable and not mixed.upper.flags.writeable


def test_native_boundary_uses_python_lists_independent_of_numpy_abi(mixed):
    native = mixed._native
    seed = [0.1, -0.2]
    assert isinstance(native.lower, list) and isinstance(native.upper, list)
    pose = native.forward(seed)
    jacobian = native.jacobian(seed)
    assert isinstance(pose, list) and len(pose) == 4
    assert all(isinstance(row, list) and len(row) == 4 for row in pose)
    assert isinstance(jacobian, list) and len(jacobian) == 6
    assert all(isinstance(row, list) and len(row) == 2 for row in jacobian)
    q, success, pe, oe = native.solve(
        mixed.forward([0.7, 0.8]).tolist(), seed, 0.05, 0.0, 0.002, 0.02)
    assert isinstance(q, list) and all(isinstance(value, float) for value in q)
    assert success and pe <= 0.002 and oe <= 0.02


def test_nonroot_base_ignores_ancestors_and_non_target_mimic_continuous_branches(mixed):
    xml = MIXED_URDF.replace('</robot>', ANCESTOR + IRRELEVANT_BRANCH + '</robot>')
    chain = KinematicChain(xml, 'base', 'tip', ['slide', 'rotate'])
    np.testing.assert_allclose(chain.forward([0.4, -0.6]), mixed.forward([0.4, -0.6]))
    assert_numerical_jacobian(chain, [0.4, -0.6])
    # Relative-to-base placement must cancel a rotated, moving ancestor.
    world_chain = KinematicChain(xml, 'root', 'tip', ['rotate', 'upstream', 'slide'])
    base_chain = KinematicChain(xml, 'root', 'base', ['upstream'])
    for angle in (-1.2, 0.7):
        base_pose = base_chain.forward([angle])
        tip_pose = world_chain.forward([-0.6, angle, 0.4])
        np.testing.assert_allclose(
            np.linalg.inv(base_pose) @ tip_pose, chain.forward([0.4, -0.6]), atol=1e-12)


def test_moving_ancestor_can_be_continuous_when_outside_selected_chain(mixed):
    continuous = ANCESTOR.replace('type="revolute"', 'type="continuous"')
    xml = MIXED_URDF.replace('</robot>', continuous + '</robot>')
    chain = KinematicChain(xml, 'base', 'tip', ['slide', 'rotate'])
    np.testing.assert_allclose(chain.forward([0.2, 0.3]), mixed.forward([0.2, 0.3]))
    with pytest.raises(ValueError, match='Unsupported joint type'):
        KinematicChain(xml, 'root', 'tip', ['slide', 'rotate', 'upstream'])


def test_native_state_reuse_does_not_mutate_returned_arrays(mixed):
    pose, jacobian = mixed.forward([0.4, -0.6]), mixed.jacobian([0.4, -0.6])
    saved_pose, saved_jacobian = pose.copy(), jacobian.copy()
    mixed.forward([0.8, 1.2])
    mixed.jacobian([0.8, 1.2])
    np.testing.assert_array_equal(pose, saved_pose)
    np.testing.assert_array_equal(jacobian, saved_jacobian)


@pytest.mark.parametrize('angle', [np.pi, np.pi - 1e-8, -np.pi + 1e-8])
def test_near_pi_rotation_error_never_disappears(angle):
    vector = np.array([1, 2, -3]) / np.sqrt(14) * angle
    rotation = Rotation.from_rotvec(vector).as_matrix()
    current = Rotation.from_euler('xyz', [0.5, -0.6, 0.7]).as_matrix()
    error = _rotation_error(rotation @ current, current)
    assert np.isfinite(error).all()
    assert np.linalg.norm(error) == pytest.approx(abs(angle), abs=1e-7)
    np.testing.assert_allclose(Rotation.from_rotvec(error).as_matrix(), rotation, atol=1e-7)


def test_kdl_solves_reachable_low_dof_pose_with_finite_bounds(mixed):
    # A two-DOF chain cannot reach an arbitrary 6D pose, but this target is on
    # its reachable manifold. Require both position and orientation accuracy.
    seed = np.array([0.1, -0.2])
    target = mixed.forward([0.7, 0.8])
    result = mixed.solve(target, seed, timeout_s=0.05)
    assert result.success and result.iterations == 1
    assert result.position_error <= 0.002 and result.orientation_error <= 0.02
    np.testing.assert_array_equal(seed, [0.1, -0.2])
    assert np.all(result.q >= mixed.lower) and np.all(result.q <= mixed.upper)


def test_kdl_approximate_solution_must_satisfy_requested_pose_tolerances(mixed):
    seed = np.array([0.1, -0.2])
    target = mixed.forward([0.7, 0.8])
    # This chain's tip Z is always 0.2m. A small off-manifold target can be
    # accepted within an explicit position tolerance, never as an exact IK.
    target[2, 3] += 0.0015
    accepted = mixed.solve(target, seed, timeout_s=0.05, position_tolerance=0.002)
    assert accepted.success and accepted.iterations == 1
    assert accepted.position_error == pytest.approx(0.0015, abs=1e-5)
    assert accepted.orientation_error <= 0.02
    rejected = mixed.solve(target, seed, position_tolerance=0.0001)
    assert not rejected.success
    assert rejected.position_error > 0.0001

    target = mixed.forward([0.7, 0.8])
    target[:3, :3] = Rotation.from_rotvec([0.005, 0, 0]).as_matrix() @ target[:3, :3]
    accepted = mixed.solve(target, seed, timeout_s=0.05, orientation_tolerance=0.02)
    assert accepted.success and accepted.orientation_error <= 0.02
    rejected = mixed.solve(target, seed, orientation_tolerance=0.0001)
    assert not rejected.success and rejected.orientation_error > 0.0001


@pytest.mark.parametrize('bad_joint', [
    'type="continuous"', 'type="floating"', 'type="planar"',
])
def test_unsupported_selected_dofs_fail_loud(bad_joint):
    xml = MIXED_URDF.replace('type="revolute"', bad_joint)
    with pytest.raises(ValueError, match='Unsupported joint type'):
        KinematicChain(xml, 'base', 'tip', ['slide', 'rotate'])


def test_selected_mimic_and_nonfinite_origin_fail_loud():
    xml = MIXED_URDF.replace('<axis xyz="0 0 2"/>', '<mimic joint="slide"/>')
    with pytest.raises(ValueError, match='Mimic joint'):
        KinematicChain(xml, 'base', 'tip', ['slide', 'rotate'])
    xml = MIXED_URDF.replace('rpy="0.3 -0.2 0.4"', 'rpy="nan 0 0"')
    with pytest.raises(ValueError, match='finite numbers'):
        KinematicChain(xml, 'base', 'tip', ['slide', 'rotate'])


@pytest.mark.parametrize('replacement, message', [
    ('<axis xyz="0 0 0"/>', 'zero axis'),
    ('<axis xyz="nan 0 1"/>', 'finite numbers'),
    ('<axis xyz="0 1"/>', 'finite numbers'),
])
def test_invalid_axis_is_rejected_before_native_parser(replacement, message):
    xml = MIXED_URDF.replace('<axis xyz="0 0 2"/>', replacement)
    with pytest.raises(ValueError, match=message):
        KinematicChain(xml, 'base', 'tip', ['slide', 'rotate'])


@pytest.mark.parametrize('replacement', [
    '<limit lower="-inf" upper="3"/>', '<limit upper="3"/>',
    '<limit lower="2" upper="1"/>', '',
])
def test_invalid_position_limits_are_not_inferred_by_backend(replacement):
    xml = MIXED_URDF.replace(
        '<limit lower="-3.141592653589793" upper="3.141592653589793"/>', replacement)
    with pytest.raises(ValueError, match='limits'):
        KinematicChain(xml, 'base', 'tip', ['slide', 'rotate'])


def test_unreachable_target_and_clipped_seed_return_bounded_explicit_failure(mixed):
    target = mixed.forward([0, 0])
    target[:3, 3] = [30, 20, 10]
    result = mixed.solve(target, [20, -20])
    assert not result.success and np.isfinite(result.q).all()
    assert np.all(result.q >= mixed.lower) and np.all(result.q <= mixed.upper)
    pose = mixed.forward(result.q)
    assert result.position_error == pytest.approx(np.linalg.norm(target[:3, 3] - pose[:3, 3]))
    assert result.orientation_error == pytest.approx(
        np.linalg.norm(_rotation_error(target[:3, :3], pose[:3, :3])))


@pytest.mark.parametrize('budget', [0, -0.01, np.nan, np.inf, 0.101])
def test_invalid_native_search_budget_fails_loud(mixed, budget):
    with pytest.raises(ValueError, match='timeout_s|positive'):
        mixed.solve(np.eye(4), [0.1, -0.2], timeout_s=budget)


@pytest.mark.parametrize('limit', [-1, np.nan, np.inf])
def test_invalid_consistency_limit_fails_loud(mixed, limit):
    with pytest.raises(ValueError, match='consistency_limit'):
        mixed.solve(np.eye(4), [0.1, -0.2], consistency_limit=limit)


def test_seed_consistency_window_cannot_be_bypassed(mixed):
    seed = np.array([0.1, -0.2])
    target = mixed.forward([0.7, 0.8])
    result = mixed.solve(target, seed, consistency_limit=0.05)
    assert not result.success
    assert np.all(np.abs(result.q - seed) <= 0.05)


def test_invalid_input_and_removed_algorithm_options_fail_loud(mixed):
    with pytest.raises(ValueError, match='finite joint positions'):
        mixed.forward([np.nan, 0])
    target = np.eye(4)
    target[0, 0] = -1
    with pytest.raises(ValueError, match='proper rotation'):
        mixed.solve(target, [0, 0])
    for name in ('max_iterations', 'max_step', 'damping', 'orientation_weight'):
        with pytest.raises(TypeError, match='unexpected keyword'):
            mixed.solve(np.eye(4), [0, 0], **{name: 1})


def test_missing_native_moveit_extension_never_falls_back():
    code = (
        "import builtins\noriginal = builtins.__import__\n"
        "def importing(name, *args, **kwargs):\n"
        "    if name == 'bar_teleop_ik._moveit_backend':\n"
        "        raise ImportError('missing test binding')\n"
        "    return original(name, *args, **kwargs)\n"
        "builtins.__import__ = importing\n"
        "import bar_teleop_ik.kinematics\n")
    result = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True)
    assert result.returncode != 0
    assert 'ImportError' in result.stderr
    assert 'native MoveIt 2 backend is required' in result.stderr


def canonical_urdf():
    from bar_teleop_ik.model import canonical_model_path
    return canonical_model_path().read_text()


@pytest.fixture(params=['left', 'right'])
def tracking_chain(request):
    side = request.param
    names = [f'{side}_{suffix}' for suffix in (
        'shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow_pitch',
        'wrist_yaw', 'wrist_roll', 'wrist_pitch')]
    chain = KinematicChain(canonical_urdf(), 'world_root',
                           f'{side}_gripper_tip_middle_link', names)
    seed = np.array([.3, -1, 0, -1.7, -.7, 0, .3] if side == 'left'
                    else [.3, 1, 0, 1.7, .7, 0, -.3])
    return chain, seed


def test_tracking_exact_pose_returns_identical_seed_and_native_lists(tracking_chain):
    chain, seed = tracking_chain
    target = chain.forward(seed)
    native = chain._native.track(target.tolist(), seed.tolist(), .016, .35)
    assert isinstance(native[0], list)
    assert native[1] and native[-1] == 'at_target'
    result = chain.track(target, seed, max_joint_step=.016)
    assert result.accepted and result.status == 'at_target'
    np.testing.assert_array_equal(result.q, seed)
    assert result.cost_after == result.cost_before


def test_tracking_micro_motion_moves_and_partial_progress_is_not_pose_success(tracking_chain):
    chain, seed = tracking_chain
    target = chain.forward(seed)
    target[0, 3] += .0005
    micro = chain.track(target, seed, max_joint_step=.016)
    assert micro.accepted and micro.status == 'progress'
    assert np.max(np.abs(micro.q - seed)) > 1e-5
    target[0, 3] += .02
    result = chain.track(target, seed, max_joint_step=.001)
    assert result.accepted and result.status == 'progress'
    assert result.position_error > .004  # Accepted step has not reached the target.
    assert 0 < np.max(np.abs(result.q - seed)) <= .001 + 1e-12
    actual = chain.forward(result.q)
    pe = np.linalg.norm(target[:3, 3] - actual[:3, 3])
    oe = np.linalg.norm(_rotation_error(target[:3, :3], actual[:3, :3]))
    np.testing.assert_allclose(result.cost_after, pe * pe + .01 * oe * oe, rtol=1e-10)
    assert result.cost_after < result.cost_before


def test_tracking_stationary_convergence_does_not_report_false_waiting(tracking_chain):
    chain, seed = tracking_chain
    desired = seed.copy()
    desired[0] -= .1
    target = chain.forward(desired)
    q = seed.copy()
    tail = []
    for frame in range(100):
        result = chain.track(target, q, max_joint_step=.016)
        assert result.accepted, (result.status, result.position_error, result.orientation_error)
        assert np.max(np.abs(result.q - q)) <= .016 + 1e-12
        if result.status == 'progress':
            assert result.cost_after < result.cost_before
        q = result.q
        if frame >= 90:
            tail.append(result.status)
    assert set(tail) == {'at_target'}
    assert result.position_error <= 1e-8 and result.orientation_error <= 1e-7


def test_tracking_same_input_is_repeatable_and_does_not_mutate_seed(tracking_chain):
    chain, seed = tracking_chain
    saved = seed.copy()
    target = chain.forward(seed)
    target[:3, 3] += [.005, -.002, .003]
    results = [chain.track(target, seed, max_joint_step=.016) for _ in range(10)]
    assert all(result.accepted and result.status == 'progress' for result in results)
    for result in results[1:]:
        np.testing.assert_array_equal(result.q, results[0].q)
    np.testing.assert_array_equal(seed, saved)


def test_tracking_unobservable_target_holds_seed_without_random_wiggle(mixed):
    seed = np.array([.2, 0.])
    target = mixed.forward(seed)
    target[2, 3] += .05  # Neither planar joint can affect this direction.
    for _ in range(10):
        result = mixed.track(target, seed, max_joint_step=.016)
        assert not result.accepted and result.status == 'stalled'
        np.testing.assert_array_equal(result.q, seed)
        assert result.cost_after == result.cost_before


def test_tracking_svd_truncated_direction_is_deterministic_for_500_calls():
    xml = '<robot name="planar"><link name="base"/>'
    for index in range(3):
        parent = 'base' if index == 0 else f'l{index - 1}'
        xml += (f'<link name="l{index}"/><joint name="j{index}" type="revolute">'
                f'<parent link="{parent}"/><child link="l{index}"/>'
                f'<origin xyz="{0 if index == 0 else 1} 0 0"/>'
                '<axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>')
    xml += ('<link name="tip"/><joint name="tool" type="fixed">'
            '<parent link="l2"/><child link="tip"/><origin xyz="1 0 0"/></joint></robot>')
    chain = KinematicChain(xml, 'base', 'tip', ['j0', 'j1', 'j2'])
    seed = np.array([0., 1e-5, 0.])
    target = chain.forward(seed)
    weighted_jacobian = np.diag([1, 1, 1, .1, .1, .1]) @ chain.jacobian(seed)
    u, singular_values, _ = np.linalg.svd(weighted_jacobian, full_matrices=False)
    assert singular_values[-1] < .001  # Official kernel's truncation threshold.
    task = u[:, -1] * .01
    target[:3, 3] += task[:3]
    target[:3, :3] = Rotation.from_rotvec(task[3:] / .1).as_matrix() @ target[:3, :3]
    # The pose plugin's internal random wiggle previously leaked different
    # accepted bend directions through a valid cost-decrease check in this case.
    for _ in range(500):
        result = chain.track(target, seed, max_joint_step=.016)
        assert not result.accepted and result.status == 'stalled'
        np.testing.assert_array_equal(result.q, seed)
        assert result.cost_after == result.cost_before


def test_tracking_fixed_mount_and_shuffled_caller_order(mixed):
    seed = np.array([.4, -.6])  # slide then rotate; chain order is the reverse.
    target = mixed.forward([.42, -.58])
    result = mixed.track(target, seed, max_joint_step=.016)
    assert result.accepted and result.status == 'progress'
    assert np.all(result.q - seed > 0)
    assert np.max(result.q - seed) <= .016 + 1e-12
    assert result.cost_after < result.cost_before


def test_tracking_limit_redistribution_and_margin_do_not_freeze_free_joint():
    xml = '''<robot name="slides"><link name="base"/><link name="a"/><link name="tip"/>
      <joint name="x" type="prismatic"><parent link="base"/><child link="a"/>
        <axis xyz="1 0 0"/><limit lower="0" upper="1"/></joint>
      <joint name="y" type="prismatic"><parent link="a"/><child link="tip"/>
        <axis xyz="0 1 0"/><limit lower="0" upper="1"/></joint></robot>'''
    chain = KinematicChain(xml, 'base', 'tip', ['y', 'x'])
    target = chain.forward([.55, 1.])
    target[0, 3] += .1  # The x goal is outside the workspace.
    seed = np.array([.5, 1.])
    result = chain.track(target, seed, max_joint_step=.016)
    assert result.accepted and result.q[0] > seed[0]
    assert result.q[1] == 1.  # Bound x cannot block available y progress.
    assert result.cost_after < result.cost_before
    seed = np.array([.5, .995])
    result = chain.track(target, seed, max_joint_step=.016)
    assert result.accepted and np.max(np.abs(result.q - seed)) <= .016 + 1e-12
    assert result.q[1] <= 1.
    assert result.q[1] > .995  # A large lookahead near a limit is shortened, not frozen.
    for seed in (np.ones(2), np.full(2, 1. - 5e-11)):
        goal = chain.forward([1., 1.])
        goal[:2, 3] += .1
        result = chain.track(goal, seed, max_joint_step=.016)
        assert not result.accepted and result.status == 'stalled'
        np.testing.assert_array_equal(result.q, seed)


@pytest.mark.parametrize('step,window', [
    (0, .35), (-.01, .35), (.016, 0), (.016, -.35), (.36, .35),
    (np.nan, .35), (.016, np.nan), (np.inf, .35), (.016, np.inf),
    (None, .35), (True, .35), (.016, True),
])
def test_tracking_invalid_step_bounds_fail_loud(mixed, step, window):
    with pytest.raises(ValueError):
        mixed.track(mixed.forward([.2, 0.]), [.2, 0.],
                    max_joint_step=step, consistency_limit=window)


def test_tracking_invalid_target_and_unbounded_seed_fail_loud(mixed):
    target = mixed.forward([.2, 0.])
    for seed in ([np.nan, 0], [1.1, 0], [0.2], [0.2, np.inf]):
        with pytest.raises(ValueError):
            mixed.track(target, seed, max_joint_step=.016)
    for bad in (np.full((4, 4), np.nan), np.zeros((3, 3)), np.diag([1., -1., 1., 1.])):
        with pytest.raises(ValueError):
            mixed.track(bad, [.2, 0.], max_joint_step=.016)


GOLDEN = {
    'left': [
        [0.11387711377617375, -0.9247280639751844, 0.3631941776167616, 0.2830258516335486],
        [0.18726957631745833, -0.33903944861006297, -0.9219448780008834, -0.31600062859611466],
        [0.9756854558431661, 0.17300364153072548, 0.1345645988855169, 0.6318416235371208],
        [0.0, 0.0, 0.0, 1.0]],
    'right': [
        [0.3562834180461955, 0.9343776289691463, -0.0007566421322078053, -0.22255633747545728],
        [-0.22059488225959364, 0.08332711711959985, -0.9717996138471201, -0.32269922464837797],
        [-0.907964770212036, 0.3464029994594918, 0.2358069931517538, 0.6488724865819226],
        [0.0, 0.0, 0.0, 1.0]],
}


@pytest.mark.parametrize('side', ['left', 'right'])
def test_canonical_lite_fk_regression_and_seven_dof_jacobian_and_ik(side):
    suffixes = ['shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow_pitch',
                'wrist_yaw', 'wrist_roll', 'wrist_pitch']
    names = [f'{side}_{suffix}' for suffix in suffixes]
    permutation = np.array([4, 1, 6, 0, 3, 5, 2])
    chain = KinematicChain(canonical_urdf(), 'world_root', f'{side}_gripper_tip_middle_link',
                           [names[index] for index in permutation])
    q = np.array([.3, -1, .15, -1.7, -.7, .2, .3] if side == 'left'
                 else [.3, 1, -.15, 1.7, .7, -.2, -.3])[permutation]
    # Golden transforms captured before replacing the existing URDF backend.
    np.testing.assert_allclose(chain.forward(q), GOLDEN[side], atol=1e-12)
    assert_numerical_jacobian(chain, q)
    target_q = np.clip(q + [0.04, -0.08, 0.07, 0.12, 0.08, -0.06, 0.10],
                       chain.lower, chain.upper)
    result = chain.solve(chain.forward(target_q), q, consistency_limit=0.35)
    assert result.success and result.iterations == 1
    assert result.position_error <= 0.002 and result.orientation_error <= 0.02
    assert np.all(result.q >= chain.lower) and np.all(result.q <= chain.upper)
    assert np.all(np.abs(result.q - q) <= 0.35)
    stationary = chain.solve(chain.forward(q), q)
    assert stationary.success and stationary.iterations == 0
    np.testing.assert_array_equal(stationary.q, q)


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('backend', ['native', 'wrapper'])
@pytest.mark.parametrize('motion', ['translation', 'rotation'])
def test_submillimetre_and_tenth_degree_motion_is_not_an_acceptance_dead_zone(
        side, backend, motion):
    suffixes = ['shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow_pitch',
                'wrist_yaw', 'wrist_roll', 'wrist_pitch']
    chain = KinematicChain(canonical_urdf(), 'world_root', f'{side}_gripper_tip_middle_link',
                           [f'{side}_{suffix}' for suffix in suffixes])
    seed = np.array([.3, -1, 0, -1.7, -.7, 0, .3] if side == 'left'
                    else [.3, 1, 0, 1.7, .7, 0, -.3])
    target = chain.forward(seed)
    if motion == 'translation':
        target[0, 3] += 0.0005
    else:
        target[:3, :3] = Rotation.from_euler('z', 0.1, degrees=True).as_matrix() @ target[:3, :3]
    # Both motions fall well inside the VR candidate acceptance tolerances.
    # They still require real IK and must not return the unchanged seed.
    if backend == 'native':
        q, success, _, _ = chain._native.solve(
            target.tolist(), seed.tolist(), 0.02, 0.35, 0.004, 0.04)
        q = np.asarray(q)
    else:
        result = chain.solve(target, seed, timeout_s=0.02, consistency_limit=0.35,
                             position_tolerance=0.004, orientation_tolerance=0.04)
        assert result.iterations == 1
        q, success = result.q, result.success
    assert success
    assert np.max(np.abs(q - seed)) > 1e-5
    actual = chain.forward(q)
    assert np.linalg.norm(target[:3, 3] - actual[:3, 3]) < 2e-5
    assert np.linalg.norm(_rotation_error(target[:3, :3], actual[:3, :3])) < 2e-4
    assert np.all(np.abs(q - seed) <= 0.35)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_singular_canonical_seed_is_finite_and_unreachable_target_stays_bounded(side):
    suffixes = ['shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow_pitch',
                'wrist_yaw', 'wrist_roll', 'wrist_pitch']
    chain = KinematicChain(canonical_urdf(), 'world_root', f'{side}_gripper_tip_middle_link',
                           [f'{side}_{suffix}' for suffix in suffixes])
    seed = np.zeros(7)
    assert_numerical_jacobian(chain, seed)
    stationary = chain.solve(chain.forward(seed), seed)
    assert stationary.success and stationary.iterations == 0
    target = chain.forward(seed)
    target[0, 3] += 100
    failed = chain.solve(target, seed, consistency_limit=0.35)
    assert not failed.success and failed.iterations == 1
    assert np.isfinite(failed.q).all()
    assert np.all(failed.q >= chain.lower) and np.all(failed.q <= chain.upper)
    assert np.all(np.abs(failed.q - seed) <= 0.35)
