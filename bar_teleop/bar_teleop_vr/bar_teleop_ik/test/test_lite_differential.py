"""The Lite_IK_node differential solver drives both VR arms within their budget."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from bar_teleop_ik.kinematics import KinematicChain
from test_moveit_kinematics import canonical_urdf


SUFFIXES = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow_pitch',
            'wrist_yaw', 'wrist_roll', 'wrist_pitch')
SWIVEL_WEIGHTS = np.array([0., 0., 1., 0., 0., 0., 0.])

LIMIT_URDF = """<robot name="one_axis">
  <link name="base"/><link name="tip"/>
  <joint name="slide" type="prismatic">
    <parent link="base"/><child link="tip"/>
    <axis xyz="1 0 0"/><limit lower="0" upper="1"/>
  </joint>
</robot>"""


@pytest.mark.parametrize('side', ('left', 'right'))
def test_lite_differential_tracks_bounded_pose_steps(side):
    chain = KinematicChain(
        canonical_urdf(), 'world_root', f'{side}_gripper_tip_middle_link',
        [f'{side}_{suffix}' for suffix in SUFFIXES],
        tracking_backend='lite_differential')
    q = np.array([.3, -1., 0., -1.7, -.7, 0., .3] if side == 'left'
                 else [.3, 1., 0., 1.7, .7, 0., -.3])
    goal_q = q.copy()
    goal_q[3] += .025 if side == 'left' else -.025
    goal = chain.forward(goal_q)
    before = np.linalg.norm(goal[:3, 3] - chain.forward(q)[:3, 3])
    statuses = set()
    for _ in range(25):
        result = chain.track(goal, q, max_joint_step=.04)
        assert np.isfinite(result.q).all()
        assert np.max(np.abs(result.q - q)) <= .04 + 1e-12
        assert np.all(result.q >= chain.lower)
        assert np.all(result.q <= chain.upper)
        if result.accepted and result.status != 'at_target':
            assert result.cost_after < result.cost_before
        if not result.accepted:
            np.testing.assert_array_equal(result.q, q)
        statuses.add(result.status)
        q = result.q
    after = np.linalg.norm(goal[:3, 3] - chain.forward(q)[:3, 3])
    assert 'lite_differential' in statuses
    assert after < before * .2


@pytest.mark.parametrize('side', ('left', 'right'))
def test_lite_differential_applies_pico_swivel_without_moving_tcp(side):
    chain = KinematicChain(
        canonical_urdf(), 'world_root', f'{side}_gripper_tip_middle_link',
        [f'{side}_{suffix}' for suffix in SUFFIXES],
        tracking_backend='lite_differential')
    seed = np.array([.3, -1., 0., -1.7, -.7, 0., .3] if side == 'left'
                    else [.3, 1., 0., 1.7, .7, 0., -.3])
    target = chain.forward(seed)
    reference = seed.copy()
    reference[2] = .5
    q = seed.copy()
    statuses = set()
    for _ in range(300):
        previous_error = abs(q[2] - reference[2])
        result = chain.track(
            target, q, max_joint_step=.06, posture_reference=reference,
            posture_weight=.1, posture_joint_weights=SWIVEL_WEIGHTS)
        assert result.accepted
        assert np.max(np.abs(result.q - q)) <= .06 + 1e-12
        # A primary Lite correction can briefly sit within numerical tolerance
        # of the 0.2 mm secondary-task boundary before the next frame removes it.
        assert result.position_error <= 2.1e-4
        assert result.orientation_error <= 2e-3
        assert abs(result.q[2] - reference[2]) <= previous_error + 1e-9
        statuses.add(result.status)
        q = result.q
    assert abs(q[2] - reference[2]) < .002
    assert 'posture' in statuses


def test_lite_differential_omitted_posture_preserves_stationary_configuration():
    chain = KinematicChain(
        canonical_urdf(), 'world_root', 'left_gripper_tip_middle_link',
        [f'left_{suffix}' for suffix in SUFFIXES],
        tracking_backend='lite_differential')
    seed = np.array([.3, -1., .4, -1.7, -.7, 0., .3])
    result = chain.track(chain.forward(seed), seed, max_joint_step=.06)
    assert result.accepted and result.status == 'at_target'
    np.testing.assert_array_equal(result.q, seed)


def test_lite_differential_rejects_invalid_backend():
    with pytest.raises(ValueError, match='tracking_backend'):
        KinematicChain('', 'base', 'tip', ['joint'], tracking_backend='unknown')


def test_lite_differential_holds_at_unreachable_limit_without_legacy_ik():
    chain = KinematicChain(LIMIT_URDF, 'base', 'tip', ['slide'],
                           tracking_backend='lite_differential')
    seed = np.array([1.0])
    target = chain.forward(seed)
    target[0, 3] += .2
    result = chain.track(target, seed, max_joint_step=.04)
    assert not result.accepted
    assert result.status == 'lite_no_progress'
    np.testing.assert_array_equal(result.q, seed)

    inward = chain.forward(seed)
    inward[0, 3] -= .2
    recovered = chain.track(inward, seed, max_joint_step=.04)
    assert recovered.accepted
    assert recovered.status == 'lite_differential'
    assert recovered.cost_after < recovered.cost_before
    assert recovered.q[0] < seed[0]


def test_lite_differential_recovers_from_pico_near_limit_pose():
    chain = KinematicChain(
        canonical_urdf(), 'world_root', 'left_gripper_tip_middle_link',
        [f'left_{suffix}' for suffix in SUFFIXES],
        tracking_backend='lite_differential')
    # A near-limit configuration recorded during the PICO simulation test.
    q = np.array([.7703984, -.184339857, .016444452, -.015138550,
                  .05259005, .393830837, -.541263519])
    reachable = np.array([-.738440126, -.973711512, -.482367531, -.997308174,
                          -.719064999, .384575402, .085896513])
    result = chain.track(chain.forward(reachable), q, max_joint_step=.06)
    assert result.accepted and result.status == 'lite_differential'
    assert result.cost_after < result.cost_before
    assert np.max(np.abs(result.q - q)) <= .06 + 1e-12


def test_lite_differential_uses_local_step_when_multistep_stalls():
    chain = KinematicChain(
        canonical_urdf(), 'world_root', 'left_gripper_tip_middle_link',
        [f'left_{suffix}' for suffix in SUFFIXES],
        tracking_backend='lite_differential')
    # This PICO frame returned lite_no_progress before the local Lite retry.
    q = np.array([.6680956809, -.1596367017, -.1207860178, -.0668736477,
                  -.0373929400, .5277567270, -.4243383257])
    target = np.eye(4)
    target[:3, 3] = [.6192248855, .1864842362, .7390773708]
    target[:3, :3] = Rotation.from_quat(
        [.7293667609, .0006287623, .4631382803, -.5035143157]).as_matrix()
    result = chain.track(target, q, max_joint_step=.06)
    assert result.accepted and result.status == 'lite_differential'
    assert result.cost_after < result.cost_before
    assert np.max(np.abs(result.q - q)) <= .06 + 1e-12


def test_lite_differential_reallocates_motion_at_left_wrist_limit():
    chain = KinematicChain(
        canonical_urdf(), 'world_root', 'left_gripper_tip_middle_link',
        [f'left_{suffix}' for suffix in SUFFIXES],
        tracking_backend='lite_differential')
    # Replayed PICO frame: the wrist pitch is exactly at its upper stop. The
    # unrestricted local step held all seven joints despite other joints
    # having room to reduce the target error.
    q = np.array([.05817945003225533, -1.2330888092490613, .421594568210978,
                  -1.7830672545911843, -.8160132461897538, -.17596440470364264,
                  .7854])
    target = np.eye(4)
    target[:3, 3] = [.2723977125953252, -.250634018669302, .8023262449047103]
    target[:3, :3] = Rotation.from_quat([
        .18330393004666712, -.01556340622427848,
        .7199701140111243, .6691789630188277]).as_matrix()
    result = chain.track(target, q, max_joint_step=.062, consistency_limit=.35)
    assert result.accepted and result.status == 'lite_differential'
    assert result.cost_after < .97 * result.cost_before
    assert np.max(np.abs(result.q - q)) <= .062 + 1e-12
    assert np.all(result.q >= chain.lower) and np.all(result.q <= chain.upper)


def test_lite_differential_recovers_inside_left_wrist_limit_margin():
    chain = KinematicChain(
        canonical_urdf(), 'world_root', 'left_gripper_tip_middle_link',
        [f'left_{suffix}' for suffix in SUFFIXES],
        tracking_backend='lite_differential')
    # Replayed PICO frame: the wrist yaw is 11 mrad from its hard lower limit.
    # The primary 15 mrad clamp makes its step worse, but recovery can still
    # reduce the Cartesian error without moving any joint outside URDF limits.
    q = np.array([.6297444561928748, .10020997094477058, -.8006151902715153,
                  -2.3355129202853107, -1.559978313827948,
                  .27873248230049424, .08310440129336596])
    target = np.eye(4)
    target[:3, 3] = [.06430130494618892, -.07734179083654544,
                     .5529718766753337]
    target[:3, :3] = Rotation.from_quat([
        .03398761112908819, .9092983153968507,
        -.269696278857945, -.3150957522347209]).as_matrix()
    result = chain.track(target, q, max_joint_step=.062, consistency_limit=.35)
    assert result.accepted and result.status == 'lite_differential'
    assert result.cost_after < result.cost_before
    assert result.position_error < np.linalg.norm(target[:3, 3] - chain.forward(q)[:3, 3])
    assert np.max(np.abs(result.q - q)) <= .062 + 1e-12
    assert np.all(result.q >= chain.lower) and np.all(result.q <= chain.upper)
