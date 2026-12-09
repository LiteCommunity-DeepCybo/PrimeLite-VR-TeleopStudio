"""Real Cartesian response and elbow continuity at unchanged 2 rad/s limits."""

from bar_teleop_ik.kinematics import KinematicChain
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from test_moveit_kinematics import canonical_urdf


SUFFIXES = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow_pitch',
            'wrist_yaw', 'wrist_roll', 'wrist_pitch')
DT = .02


@pytest.fixture(params=['left', 'right'], scope='module')
def arm(request):
    side = request.param
    chain = KinematicChain(canonical_urdf(), 'world_root', f'{side}_gripper_tip_middle_link',
                           [f'{side}_{suffix}' for suffix in SUFFIXES])
    seed = np.array([.3, -1., 0., -1.7, -.7, 0., .3] if side == 'left'
                    else [.3, 1., 0., 1.7, .7, 0., -.3])
    assert chain.tracking_kernel == 'orocos_kdl_wdls'
    return side, chain, seed


def pose_error(target, actual):
    return (np.linalg.norm(target[:3, 3] - actual[:3, 3]),
            Rotation.from_matrix(target[:3, :3] @ actual[:3, :3].T).magnitude())


def drive(chain, seed, translation, rotvec, *, periodic=False):
    """Stream independent free Cartesian goals using the 50 Hz control budget.

    The input goals are not generated from known joint solutions. The outer
    filter and Cartesian rate limits match the simulation response contract;
    the native solver alone decides all joint motion.
    """
    origin = chain.forward(seed)
    filtered, q = origin.copy(), seed.copy()
    rows = []
    count = 300 if periodic else 510
    for frame in range(count):
        t = (frame + 1) * DT
        if periodic:
            fraction, phase = np.sin(2 * np.pi * t), 'periodic'
        elif t <= .3:
            fraction, phase = t / .3, 'ramp'
        elif t <= 2.3:
            fraction, phase = 1., 'hold'
        elif t <= 2.6:
            fraction, phase = (2.6 - t) / .3, 'return'
        else:
            fraction, phase = 0., 'settle'
        target = origin.copy()
        target[:3, 3] += np.asarray(translation) * fraction
        target[:3, :3] = Rotation.from_rotvec(np.asarray(rotvec) * fraction).as_matrix() @ (
            origin[:3, :3])
        alpha = 1 - np.exp(-DT / .01)
        filtered[:3, 3] += alpha * (target[:3, 3] - filtered[:3, 3])
        change = Rotation.from_matrix(target[:3, :3] @ filtered[:3, :3].T).as_rotvec()
        filtered[:3, :3] = Rotation.from_rotvec(alpha * change).as_matrix() @ filtered[:3, :3]
        current = chain.forward(q)
        translation_step = filtered[:3, 3] - current[:3, 3]
        rotation_step = Rotation.from_matrix(filtered[:3, :3] @ current[:3, :3].T).as_rotvec()
        ratio = min(1., .5 * DT / max(np.linalg.norm(translation_step), 1e-12),
                    2.5 * DT / max(np.linalg.norm(rotation_step), 1e-12))
        attempted = current.copy()
        attempted[:3, 3] += ratio * translation_step
        attempted[:3, :3] = Rotation.from_rotvec(ratio * rotation_step).as_matrix() @ (
            current[:3, :3])
        result = chain.track(attempted, q, max_joint_step=2. * DT)
        delta = result.q - q
        assert np.isfinite(result.q).all()
        assert np.max(np.abs(delta)) <= 2. * DT + 1e-12
        assert np.all(result.q >= chain.lower) and np.all(result.q <= chain.upper)
        if result.accepted and result.status == 'progress':
            assert result.cost_after < result.cost_before
        elif not result.accepted:
            np.testing.assert_array_equal(result.q, q)
        q = result.q
        actual = chain.forward(q)
        pe, oe = pose_error(target, actual)
        rows.append({'time': t, 'phase': phase, 'pe': pe, 'oe': oe, 'delta': delta,
                     'position': actual[:3, 3] - origin[:3, 3], 'q': q.copy()})
    return origin, rows


@pytest.mark.parametrize('translation, rotvec', [
    ([0, -.30, 0], [0, 0, 0]),
    ([0, -.35, .15], [.8, 0, .5]),
    ([0, 0, .30], [0, .8, 0]),
], ids=['forward30cm', 'forward_up_wrist_boundary', 'up30cm_wrist'])
def test_large_boundary_motion_has_stable_elbow_and_returns_without_reseeding(
        arm, translation, rotvec):
    side, chain, seed = arm
    origin, rows = drive(chain, seed, translation, rotvec)
    hold = [row for row in rows if row['phase'] == 'hold']
    steps = np.array([row['delta'][3] for row in hold])
    reversals = np.count_nonzero(steps[1:] * steps[:-1] < -1e-7)
    # Commit 4e752c9 reversed the elbow about 70 times on the same held goal.
    # A physical transient may reverse once; persistent 25 Hz flipping may not.
    assert reversals <= 2, (side, reversals)
    actual = chain.forward(rows[-1]['q'])
    pe, oe = pose_error(origin, actual)
    assert pe < .005 and oe < .02, (side, pe, oe)


def test_fast_free_cartesian_response_does_not_slow_entire_arm_for_one_joint(arm):
    side, chain, seed = arm
    translation = np.array([0, -.06, .04])
    _, rows = drive(chain, seed, translation, [.2, 0, .25], periodic=True)
    steady = [row for row in rows if row['time'] >= 2.]
    times = np.array([row['time'] for row in steady])
    output = np.array([row['position'] for row in steady]) @ (
        translation / np.linalg.norm(translation))
    design = np.column_stack((np.sin(2 * np.pi * times), np.cos(2 * np.pi * times),
                              np.ones(len(times))))
    coefficients = np.linalg.lstsq(design, output, rcond=None)[0]
    lag = np.arctan2(-coefficients[1], coefficients[0]) / (2 * np.pi)
    rms_position = np.sqrt(np.mean([row['pe'] ** 2 for row in steady]))
    rms_orientation = np.sqrt(np.mean([row['oe'] ** 2 for row in steady]))
    # Same target and unchanged speed in 4e752c9: L/R lag .094/.058 s,
    # position RMS .0297/.0203 m. Assertions use simulated time, not CPU timing.
    assert lag < (.065 if side == 'left' else .035)
    assert rms_position < (.020 if side == 'left' else .010)
    assert rms_orientation < (.15 if side == 'left' else .07)


def test_a_velocity_saturated_joint_does_not_divide_independent_joint_progress():
    xml = '''<robot name="slides"><link name="base"/><link name="a"/><link name="tip"/>
      <joint name="x" type="prismatic"><parent link="base"/><child link="a"/>
        <axis xyz="1 0 0"/><limit lower="0" upper="1"/></joint>
      <joint name="y" type="prismatic"><parent link="a"/><child link="tip"/>
        <axis xyz="0 1 0"/><limit lower="0" upper="1"/></joint></robot>'''
    normal = KinematicChain(xml, 'base', 'tip', ['x', 'y'])
    shuffled = KinematicChain(xml, 'base', 'tip', ['y', 'x'])
    assert normal.tracking_kernel == 'moveit_kdl_svd'
    for x in (.5, .995, 1.):
        seed = np.array([x, .5])
        target = normal.forward(seed)
        target[:2, 3] += [.1, .01]
        result = normal.track(target, seed, max_joint_step=.016)
        permuted = shuffled.track(target, seed[::-1], max_joint_step=.016)
        assert result.accepted and result.cost_after < result.cost_before
        np.testing.assert_allclose(result.q, permuted.q[::-1], atol=1e-12)
        assert result.q[1] == pytest.approx(.51, abs=1e-12)
        assert result.q[0] == pytest.approx(min(x + .016, 1.), abs=1e-12)
