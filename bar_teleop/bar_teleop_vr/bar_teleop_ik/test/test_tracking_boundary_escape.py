"""Replay real straight-elbow stalls with unchanged joint/Cartesian speed limits."""

from bar_teleop_ik import _moveit_backend
from bar_teleop_ik.kinematics import KinematicChain
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from test_moveit_kinematics import canonical_urdf


SUFFIXES = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow_pitch',
            'wrist_yaw', 'wrist_roll', 'wrist_pitch')
# 2026-10-15 11:33 session, diagnostic windows 2 and 55. These are commanded
# configurations and independent hand goals, not goals generated from IK output.
RIGHT_Q = np.array([-.4016903468803883, 1.3571142834169787, .062369129311133975,
                    .00013020550576043385, .23368153143188222,
                    -.5074800113284812, -.4169234700698185])
LEFT_Q = np.array([-.24433339258444978, -1.2195356077634427, -.017998758633432477,
                  -.110908039941738, .031265584579313506, .03722797326685158,
                  -.021754611980915134])


def pose(position, quaternion):
    value = np.eye(4)
    value[:3, 3] = position
    value[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    return value


RIGHT_GOAL = pose([-.22578023763020966, -.29789258373376276, .4098849305784641],
                  [.929062830496926, .07691393256717648,
                   -.17634853049179114, .31595521796526455])
LEFT_GOAL = pose([.30688953350114906, -.19659994512283857, .20353792860969416],
                 [.971883147686193, -.04878309957224704,
                  .15245103094269624, .172690589217279])
PICO_POSTURE = {
    'posture_reference': [0., np.deg2rad(80.) + .02, 0., 1.68, 0., 0., 0.],
    'posture_joint_weights': [0., 0., 1., 0., 0., 0., 0.],
    'posture_weight': .1,
}


def test_native_exposes_full_goal_api_version():
    assert _moveit_backend.TRACKING_GOAL_API_VERSION == 1


def arm(side='right'):
    return KinematicChain(canonical_urdf(), 'world_root',
                          f'{side}_gripper_tip_middle_link',
                          [f'{side}_{suffix}' for suffix in SUFFIXES])


def errors(goal, actual):
    return (np.linalg.norm(goal[:3, 3] - actual[:3, 3]),
            Rotation.from_matrix(goal[:3, :3] @ actual[:3, :3].T).magnitude())


def attempted(current, goal):
    translation = goal[:3, 3] - current[:3, 3]
    rotation = Rotation.from_matrix(goal[:3, :3] @ current[:3, :3].T).as_rotvec()
    ratio = min(1., .02 / max(np.linalg.norm(translation), 1e-12),
                .1 / max(np.linalg.norm(rotation), 1e-12))
    value = current.copy()
    value[:3, 3] += ratio * translation
    value[:3, :3] = Rotation.from_rotvec(ratio * rotation).as_matrix() @ current[:3, :3]
    return value


def step(chain, q, goal, *, escape=True, posture=False):
    current = chain.forward(q)
    target = attempted(current, goal)
    result = chain.track(target, q, max_joint_step=.06,
                         **({'goal': goal} if escape else {}),
                         **(PICO_POSTURE if posture else {}))
    assert np.max(np.abs(result.q - q)) <= .06 + 1e-12
    assert np.all(result.q >= chain.lower) and np.all(result.q <= chain.upper)
    actual = chain.forward(result.q)
    pe, oe = errors(target, actual)
    assert result.position_error == pytest.approx(pe)
    assert result.orientation_error == pytest.approx(oe)
    if result.status == 'branch_escape':
        moved, turned = errors(actual, current)
        budget_p, budget_o = errors(target, current)
        assert moved <= budget_p + 1e-8 and turned <= budget_o + 1e-7
    elif result.status == 'progress':
        assert result.cost_after < result.cost_before
    return result


def begin_escape(chain, *, posture=False):
    q = RIGHT_Q.copy()
    for _ in range(15):
        result = step(chain, q, RIGHT_GOAL, posture=posture)
        q = result.q
        if result.status == 'branch_escape':
            return q
    pytest.fail('recorded reachable boundary stall did not start bounded escape')


@pytest.mark.parametrize('posture', [False, True])
def test_recorded_reachable_stall_escapes_without_faster_commands_or_elbow_jump(posture):
    chain = arm()
    q = RIGHT_Q.copy()
    for _ in range(250):
        q = step(chain, q, RIGHT_GOAL, escape=False).q
    assert errors(RIGHT_GOAL, chain.forward(q))[0] > .03

    q = RIGHT_Q.copy()
    escape_anchor = None
    escaped = False
    elbow = []
    for _ in range(100):
        before = errors(RIGHT_GOAL, chain.forward(q))
        result = step(chain, q, RIGHT_GOAL, posture=posture)
        if result.status == 'branch_escape':
            escaped = True
            if escape_anchor is None:
                escape_anchor = before
            after = errors(RIGHT_GOAL, chain.forward(result.q))
            # Fixed anchor: no repeated per-frame 2 mm / .02 rad allowance.
            assert after[0] <= escape_anchor[0] + .002 + 1e-10
            assert after[1] <= escape_anchor[1] + .02 + 1e-10
        else:
            escape_anchor = None
        q = result.q
        elbow.append(q[3])
    assert escaped
    pe, oe = errors(RIGHT_GOAL, chain.forward(q))
    assert pe < .001 and oe < .01
    assert np.min(np.diff(elbow)) > -.001  # No alternating elbow branch flips.


@pytest.mark.parametrize('posture', [False, True])
def test_reverse_goal_cancels_old_branch_on_the_very_next_tick(posture):
    chain = arm()
    q = begin_escape(chain, posture=posture)
    reverse = chain.forward(RIGHT_Q)
    independent = arm()
    expected = step(independent, q, reverse, posture=posture)
    first = step(chain, q, reverse, posture=posture)
    np.testing.assert_allclose(first.q, expected.q, atol=1e-12)
    q = first.q
    for _ in range(150):
        q = step(chain, q, reverse, posture=posture).q
    pe, oe = errors(reverse, chain.forward(q))
    assert pe < .001 and oe < .01


def test_millimetre_hand_jitter_with_demo_posture_keeps_one_escape_error_anchor():
    chain = arm()
    q = RIGHT_Q.copy()
    anchor = None
    escaped = 0
    elbows = []
    for frame in range(100):
        goal = RIGHT_GOAL.copy()
        goal[0, 3] += .001 * np.sin(frame * .7)
        goal[:3, :3] = Rotation.from_rotvec(
            [0., .005 * np.sin(frame * 1.3), 0.]).as_matrix() @ RIGHT_GOAL[:3, :3]
        previous_pose = chain.forward(q)
        result = step(chain, q, goal, posture=True)
        if result.status == 'branch_escape':
            if anchor is None:
                anchor = (goal.copy(), errors(goal, previous_pose))
            escaped += 1
            fixed_goal, initial_error = anchor
            current_error = errors(fixed_goal, chain.forward(result.q))
            assert current_error[0] <= initial_error[0] + .002 + 1e-10
            assert current_error[1] <= initial_error[1] + .02 + 1e-10
        q = result.q
        elbows.append(q[3])
    assert escaped > 1
    pe, oe = errors(goal, chain.forward(q))
    assert pe < .002 and oe < .01
    assert np.min(np.diff(elbows[:30])) > -.001


def test_reclutch_holds_current_pose_and_discontinuous_seed_discards_old_branch():
    chain = arm()
    q = begin_escape(chain)
    held = chain.forward(q)
    result = chain.track(held, q, max_joint_step=.06, goal=held)
    np.testing.assert_array_equal(result.q, q)
    assert result.status == 'at_target'

    q = begin_escape(chain)
    q[0] += .025  # A new captured state cannot execute the old cached segment.
    expected = step(arm(), q, RIGHT_GOAL)
    actual = step(chain, q, RIGHT_GOAL)
    np.testing.assert_allclose(actual.q, expected.q, atol=1e-12)


def test_recorded_unreachable_goal_retains_real_residual_and_recovers_on_return():
    chain = arm('left')
    q = LEFT_Q.copy()
    origin = chain.forward(q)
    for _ in range(150):
        result = step(chain, q, LEFT_GOAL)
        assert result.status != 'at_target'
        assert result.status != 'branch_escape'
        q = result.q
    assert errors(LEFT_GOAL, chain.forward(q))[0] > .08
    for _ in range(150):
        q = step(chain, q, origin).q
    pe, oe = errors(origin, chain.forward(q))
    assert pe < .001 and oe < .01


@pytest.mark.parametrize('goal', [np.full((4, 4), np.nan), np.zeros((4, 4)), np.eye(3)])
def test_explicit_goal_requires_a_finite_rigid_transform(goal):
    chain = arm()
    with pytest.raises(ValueError, match='goal'):
        chain.track(chain.forward(RIGHT_Q), RIGHT_Q, max_joint_step=.06, goal=goal)


def test_small_consistency_budget_remains_valid_during_probe_search():
    chain = arm()
    target = attempted(chain.forward(RIGHT_Q), RIGHT_GOAL)
    result = chain.track(target, RIGHT_Q, max_joint_step=.005, consistency_limit=.01,
                         goal=RIGHT_GOAL)
    assert np.max(np.abs(result.q - RIGHT_Q)) <= .005 + 1e-12
