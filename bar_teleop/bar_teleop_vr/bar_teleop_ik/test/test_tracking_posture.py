"""Rest-swivel control with a stationary TCP and no human-elbow measurement."""

from bar_teleop_ik import _moveit_backend
from bar_teleop_ik.kinematics import KinematicChain
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from test_moveit_kinematics import canonical_urdf, MIXED_URDF


SUFFIXES = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow_pitch',
            'wrist_yaw', 'wrist_roll', 'wrist_pitch')
SWIVEL_WEIGHTS = np.array([0., 0., 1., 0., 0., 0., 0.])


@pytest.fixture(params=['left', 'right'], scope='module')
def arm(request):
    side = request.param
    chain = KinematicChain(canonical_urdf(), 'world_root', f'{side}_gripper_tip_middle_link',
                           [f'{side}_{suffix}' for suffix in SUFFIXES])
    seed = np.array([.3, -1., 0., -1.7, -.7, 0., .3] if side == 'left'
                    else [.3, 1., 0., 1.7, .7, 0., -.3])
    return side, chain, seed


def test_native_posture_api_has_an_explicit_doctor_version():
    assert _moveit_backend.TRACKING_POSTURE_API_VERSION >= 1


def test_stationary_tcp_allows_smooth_swivel_change_and_return(arm):
    _, chain, seed = arm
    target = chain.forward(seed)
    q = seed.copy()
    for yaw in (.5, 0.):
        reference = seed.copy()
        reference[2] = yaw
        previous_error = abs(q[2] - yaw)
        initial_error = previous_error
        statuses = set()
        for _ in range(300):
            result = chain.track(target, q, max_joint_step=.06,
                                 posture_reference=reference, posture_weight=.1,
                                 posture_joint_weights=SWIVEL_WEIGHTS)
            assert result.accepted
            statuses.add(result.status)
            assert np.max(np.abs(result.q - q)) <= .06 + 1e-12
            assert np.all(result.q >= chain.lower) and np.all(result.q <= chain.upper)
            assert result.position_error <= 2e-4 and result.orientation_error <= 2e-3
            error = abs(result.q[2] - yaw)
            # Once the 0.1 mrad posture convergence band is reached, primary
            # TCP correction may change yaw by numerical microradians.
            if previous_error > 1e-4:
                assert error <= previous_error + 1e-9
            assert result.posture_error_after == pytest.approx(error)
            q, previous_error = result.q, error
        assert previous_error < .002 and previous_error < .01 * initial_error
        assert 'posture' in statuses  # The TCP already matched before changing the preference.


@pytest.mark.parametrize('increment', [5e-6, 20e-6, 50e-6])
def test_active_swivel_preference_does_not_create_a_small_motion_dead_zone(arm, increment):
    _, chain, seed = arm
    target = chain.forward(seed)
    origin = target.copy()
    reference = seed.copy()
    reference[2] = np.radians(20.)
    q = seed.copy()
    for _ in range(100):
        target[0, 3] += increment
        result = chain.track(target, q, max_joint_step=.06,
                             posture_reference=reference, posture_weight=.1,
                             posture_joint_weights=SWIVEL_WEIGHTS)
        assert result.accepted
        assert np.max(np.abs(result.q - q)) <= .06 + 1e-12
        q = result.q
    actual = chain.forward(q)
    assert actual[0, 3] - origin[0, 3] >= .95 * 100 * increment
    assert np.linalg.norm(target[:3, 3] - actual[:3, 3]) < 5e-5


def test_posture_uses_caller_order_and_the_total_original_seed_budget(arm):
    side, chain, seed = arm
    permutation = np.array([4, 1, 6, 0, 3, 5, 2])
    shuffled = KinematicChain(
        canonical_urdf(), 'world_root', f'{side}_gripper_tip_middle_link',
        [chain.joint_names[index] for index in permutation])
    target = chain.forward(seed)
    target[:3, 3] += [.006, -.008, .004]
    target[:3, :3] = Rotation.from_rotvec([.02, -.01, .01]).as_matrix() @ target[:3, :3]
    reference = seed.copy()
    reference[2] = .5
    result = chain.track(target, seed, max_joint_step=.016,
                         posture_reference=reference, posture_joint_weights=SWIVEL_WEIGHTS)
    other = shuffled.track(target, seed[permutation], max_joint_step=.016,
                           posture_reference=reference[permutation],
                           posture_joint_weights=SWIVEL_WEIGHTS[permutation])
    assert result.accepted and other.accepted
    np.testing.assert_allclose(other.q, result.q[permutation], atol=1e-10)
    assert np.max(np.abs(result.q - seed)) <= .016 + 1e-12
    assert result.cost_after < result.cost_before


def test_disabled_or_unweighted_preference_preserves_primary_tracking(arm):
    _, chain, seed = arm
    target = chain.forward(seed)
    target[0, 3] += .01
    reference = seed.copy()
    reference[2] = .5
    baseline = chain.track(target, seed, max_joint_step=.06)
    for kwargs in ({'posture_weight': 0.}, {'posture_joint_weights': np.zeros(7)}):
        result = chain.track(target, seed, max_joint_step=.06,
                             posture_reference=reference, **kwargs)
        np.testing.assert_array_equal(result.q, baseline.q)
        assert result.status == baseline.status
        assert result.posture_error_before == result.posture_error_after == 0.
    reference = seed.copy()
    reference[3] *= .5  # PICO's yaw-only task must not fix elbow flexion.
    held = chain.track(chain.forward(seed), seed, max_joint_step=.06,
                       posture_reference=reference, posture_joint_weights=SWIVEL_WEIGHTS)
    assert held.status == 'at_target'
    np.testing.assert_array_equal(held.q, seed)


def test_an_unavailable_posture_is_explicit_without_false_ik_waiting():
    chain = KinematicChain(MIXED_URDF, 'base', 'tip', ['slide', 'rotate'])
    seed = np.array([.2, .1])
    reference = np.array([.4, .5])
    result = chain.track(chain.forward(seed), seed, max_joint_step=.016,
                         posture_reference=reference)
    assert result.accepted and result.status == 'posture_limited'
    np.testing.assert_array_equal(result.q, seed)
    assert result.posture_error_after == result.posture_error_before > .1


@pytest.mark.parametrize('weight', [-.01, 1.01, np.nan, np.inf, None, True, 'bad'])
def test_invalid_posture_weight_is_rejected(arm, weight):
    _, chain, seed = arm
    with pytest.raises(ValueError, match='posture_weight'):
        chain.track(chain.forward(seed), seed, max_joint_step=.06,
                    posture_reference=seed, posture_weight=weight)


@pytest.mark.parametrize('kind', [
    'short', 'nan', 'outside', 'weights_short', 'weights_nan',
    'weights_negative', 'weights_large', 'weights_without_ref'])
def test_invalid_posture_reference_or_weights_are_rejected(arm, kind):
    _, chain, seed = arm
    reference = seed.copy()
    weights = SWIVEL_WEIGHTS.copy()
    if kind == 'short':
        reference = reference[:-1]
    elif kind == 'nan':
        reference[2] = np.nan
    elif kind == 'outside':
        reference[2] = chain.upper[2] + .01
    elif kind == 'weights_short':
        weights = weights[:-1]
    elif kind == 'weights_nan':
        weights[2] = np.nan
    elif kind == 'weights_negative':
        weights[2] = -.1
    elif kind == 'weights_large':
        weights[2] = 1.1
    else:
        reference = None
    with pytest.raises(ValueError):
        chain.track(chain.forward(seed), seed, max_joint_step=.06,
                    posture_reference=reference, posture_joint_weights=weights)
