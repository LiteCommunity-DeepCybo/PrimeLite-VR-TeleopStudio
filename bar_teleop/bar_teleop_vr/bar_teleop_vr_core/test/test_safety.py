"""Independent safety-gate checks with deterministic solver and monotonic time."""

import math
from types import SimpleNamespace

from bar_teleop_ik.model import canonical_model_path
from bar_teleop_vr.kinematics import KinematicChain
from bar_teleop_vr.safety import (
    ARM_JOINTS, ARM_SUFFIXES, Hand, JOINTS, Settings, TeleopEngine, valid_transform,
)
import numpy as np
import pytest
from scipy.spatial.transform import Rotation


class FakeChain:
    """Expose predictable pose motion without relying on an IK implementation."""

    def __init__(self):
        self.lower = np.full(7, -1.0)
        self.upper = np.full(7, 1.0)
        self.success = True
        self.forced_q = None
        self.targets = []

    def forward(self, q):
        pose = np.eye(4)
        pose[:3, 3] = q[:3]
        pose[:3, :3] = Rotation.from_rotvec([0, 0, q[3]]).as_matrix()
        return pose

    def track(self, target, seed, **kwargs):
        self.targets.append(target.copy())
        q = seed.copy()
        q[:3] = target[:3, 3]
        q[3] = Rotation.from_matrix(target[:3, :3]).as_rotvec()[2]
        if self.forced_q is not None:
            q = np.asarray(self.forced_q, dtype=float).copy()
        return SimpleNamespace(q=q, accepted=self.success,
                               status='progress' if self.success else 'stalled')


class AllowCollision:
    """Explicit permissive oracle for tests that exercise nongeometry gates."""

    def __init__(self):
        self.paths = []

    def check(self, _q):
        return SimpleNamespace(safe=True, reason='')

    def check_path(self, start, end):
        self.paths.append((np.asarray(start).copy(), np.asarray(end).copy()))
        return SimpleNamespace(safe=True, reason='')


def hands(*, left_follow=False, right_follow=False, left_pose=None, right_pose=None,
          left_valid=True, right_valid=True, left_reset=False, right_reset=False,
          left_trigger=0.0, right_trigger=0.0, left_grip=0.0, right_grip=0.0):
    return {
        'left': Hand(np.eye(4) if left_pose is None else left_pose.copy(), left_valid,
                     left_follow, left_reset, left_trigger, left_grip),
        'right': Hand(np.eye(4) if right_pose is None else right_pose.copy(), right_valid,
                      right_follow, right_reset, right_trigger, right_grip),
    }


def pose(x=0.0, y=0.0, z=0.0, yaw=0.0):
    result = np.eye(4)
    result[:3, 3] = [x, y, z]
    result[:3, :3] = Rotation.from_euler('z', yaw).as_matrix()
    return result


def make_engine(*, names=JOINTS, hardware=True, gripper_position=0.02):
    chains = {'left': FakeChain(), 'right': FakeChain()}
    engine = TeleopEngine(chains, names, hardware=hardware,
                          home_positions={side: np.zeros(7) for side in chains},
                          collision_checker=AllowCollision())
    q = np.zeros(len(names))
    for side in ('left', 'right'):
        if f'{side}_gripper' in names:
            q[list(names).index(f'{side}_gripper')] = gripper_position
    for now in np.linspace(9.76, 10., 13):
        assert engine.update_state(names, q, now)
    assert engine.update_input(hands(), 10.0)
    assert engine.enable(10.0)[0]
    return engine, q


def settle_return_feedback(engine, measured, start=10., duration=.24):
    """Provide fresh stationary samples, rather than assuming perfect arrival."""
    count = round(duration / .02)
    for frame in range(1, count + 1):
        now = start + .02 * frame
        assert engine.update_state(engine.names, measured, now,
                                   velocities=np.zeros(len(engine.names)))
        assert engine.update_input(hands(), now)
        assert engine.step(now) is not None
    return now


def tick(engine, sample, now, feedback=None):
    assert engine.update_state(engine.names, engine.state if feedback is None else feedback, now)
    assert engine.update_input(sample, now)
    return engine.step(now)


def test_clutch_engages_without_jump_and_reclutch_resets_relative_origin():
    engine, initial = make_engine()
    q = tick(engine, hands(left_follow=True, left_pose=pose(x=3)), 10.02)
    np.testing.assert_array_equal(q, initial)
    q = tick(engine, hands(left_follow=True, left_pose=pose(x=3.1)), 10.04)
    left = engine.indices['left']
    assert 0 < q[left[0]] <= engine.cfg.max_joint_speed * 0.02 + 1e-12
    held = tick(engine, hands(left_pose=pose(x=20)), 10.06)
    np.testing.assert_array_equal(held, q)
    reclutched = tick(engine, hands(left_follow=True, left_pose=pose(x=20)), 10.08)
    np.testing.assert_allclose(reclutched, held, atol=1e-12)
    np.testing.assert_allclose(engine.anchors['left'][0][:3, 3], [20, 0, 0])


def test_follow_has_no_clutch_radius_and_reclutches_after_limit():
    engine, initial = make_engine(hardware=False)
    engine.chains['left'].upper[0] = .6
    left = engine.indices['left']
    tick(engine, hands(left_follow=True), 10.02)
    previous = initial.copy()
    for frame in range(1, 61):
        now = 10.02 + .02 * frame
        x = min(1., .02 * frame)
        previous = tick(engine, hands(left_follow=True, left_pose=pose(x=x)),
                        now, feedback=previous)
    assert engine.filtered['left'][0, 3] > .9  # No old 45 cm clutch clamp.
    assert .55 < previous[left[0]] <= .6
    at_limit = tick(engine, hands(left_follow=True, left_pose=pose(x=1.)),
                    11.24, feedback=previous)
    assert at_limit[left[0]] == pytest.approx(.6)
    held = tick(engine, hands(left_follow=True, left_pose=pose(x=1.)),
                11.26, feedback=at_limit)
    np.testing.assert_array_equal(held, at_limit)
    # Release for 0.3 s, then X builds a fresh anchor at the held robot pose.
    for frame in range(1, 17):
        tick(engine, hands(left_pose=pose(x=1.)), 11.26 + .02 * frame,
             feedback=held)
    reclutched = tick(engine, hands(left_follow=True, left_pose=pose(x=1.)),
                      11.60, feedback=held)
    np.testing.assert_array_equal(reclutched, held)
    assert engine.anchors['left'][1][0, 3] == pytest.approx(held[left[0]])
    inward = tick(engine, hands(left_follow=True, left_pose=pose(x=.9)),
                  11.62, feedback=reclutched)
    assert inward[left[0]] < reclutched[left[0]]


def test_collision_hold_preserves_anchor_and_recovers_without_old_ik():
    class TorsoGuard(AllowCollision):
        def check_path(self, start, end):
            super().check_path(start, end)
            safe = end[JOINTS.index('left_shoulder_pitch')] <= .03
            return SimpleNamespace(safe=safe, reason='' if safe else 'left forearm / torso')

    engine, initial = make_engine(hardware=False)
    engine.cfg.max_translation_speed = 2.
    engine.cfg.filter_tau_s = .001
    guard = TorsoGuard()
    engine.collision_checker = guard
    left = engine.indices['left']
    right = engine.indices['right']
    tick(engine, hands(left_follow=True, right_follow=True), 10.02)
    first = tick(engine, hands(left_follow=True, right_follow=True,
                               left_pose=pose(x=.1), right_pose=pose(y=.1)), 10.04)
    assert 0 < first[left[0]] <= .03
    blocked = tick(engine, hands(left_follow=True, right_follow=True,
                                 left_pose=pose(x=.2), right_pose=pose(y=.2)), 10.06)
    assert blocked[left[0]] == first[left[0]]
    assert blocked[right[1]] > first[right[1]]
    assert engine.collision_hold['left'] == 'left forearm / torso'
    assert 'left collision hold' in engine.status
    assert engine.telemetry['left']['reason'].startswith('collision_hold:')
    anchor = tuple(item.copy() for item in engine.anchors['left'])
    previous = blocked
    previous = tick(engine, hands(left_follow=True, right_follow=True,
                                  left_pose=pose(x=.1), right_pose=pose(y=.2)),
                    10.08, feedback=previous)
    for frame in range(4, 45):
        now = 10.02 + .02 * frame
        previous = tick(engine, hands(left_follow=True, right_follow=True,
                                      right_pose=pose(y=.2)),
                        now, feedback=previous)
    assert previous[left[0]] < first[left[0]]
    assert not engine.collision_hold['left'] and engine.enabled
    for old, new in zip(anchor, engine.anchors['left']):
        np.testing.assert_array_equal(old, new)
    assert guard.paths  # Checks use complete left+right configurations.
    assert all(len(start) == len(JOINTS) for start, _ in guard.paths)


def test_collision_model_rejects_unsafe_initial_pose_before_enable():
    class InitialCollision(AllowCollision):
        def check(self, _q):
            return SimpleNamespace(safe=False, reason='left forearm / torso')

    engine, _ = make_engine(hardware=False)
    engine.disable('test stop')
    engine.collision_checker = InitialCollision()
    assert engine.update_input(hands(), 10.02)
    ok, reason = engine.enable(10.02)
    assert not ok and 'initial pose rejected' in reason
    assert not engine.enabled


def test_collision_checker_failure_stops_instead_of_publishing_unchecked_step():
    class BrokenCollision(AllowCollision):
        def check_path(self, start, end):
            raise RuntimeError('native collision backend unavailable')

    engine, _ = make_engine(hardware=False)
    engine.collision_checker = BrokenCollision()
    tick(engine, hands(left_follow=True), 10.02)
    assert engine.update_state(engine.names, engine.state, 10.04)
    assert engine.update_input(hands(left_follow=True, left_pose=pose(x=.1)), 10.04)
    assert engine.step(10.04) is None
    assert not engine.enabled and 'collision model check failed' in engine.status


def test_gripper_step_also_obeys_collision_guard():
    class GripperCollision(AllowCollision):
        def check_path(self, start, end):
            safe = end[JOINTS.index('left_gripper')] <= .02
            return SimpleNamespace(safe=safe, reason='' if safe else 'gripper / body')

    engine, initial = make_engine(hardware=False)
    engine.collision_checker = GripperCollision()
    q = tick(engine, hands(left_trigger=1.), 10.02)
    assert q[JOINTS.index('left_gripper')] == initial[JOINTS.index('left_gripper')]
    assert 'left collision hold' in engine.status


def test_two_arms_follow_independently():
    engine, initial = make_engine()
    tick(engine, hands(left_follow=True, right_follow=True), 10.02)
    q = tick(engine, hands(left_follow=True, right_follow=True,
                           left_pose=pose(x=0.1), right_pose=pose(y=-0.1)), 10.04)
    assert q[engine.indices['left'][0]] > 0
    assert q[engine.indices['right'][1]] < 0
    before = q.copy()
    q = tick(engine, hands(right_follow=True, left_pose=pose(x=1),
                           right_pose=pose(y=-0.15)), 10.06)
    np.testing.assert_array_equal(q[engine.indices['left']], before[engine.indices['left']])
    assert q[engine.indices['right'][1]] < before[engine.indices['right'][1]]
    np.testing.assert_array_equal(initial[engine.indices['right']], np.zeros(7))


def test_per_tick_speed_and_absolute_joint_limits_apply():
    engine, _ = make_engine()
    engine.chains['left'].forced_q = np.full(7, 100.0)
    tick(engine, hands(left_follow=True), 10.02)
    before = engine.command.copy()
    q = tick(engine, hands(left_follow=True), 10.04)
    idx = engine.indices['left']
    assert np.all(q[idx] - before[idx] <= engine.cfg.max_joint_speed * 0.02 + 1e-12)
    assert np.all(q[idx] <= engine.chains['left'].upper)
    for number in range(90):
        q = tick(engine, hands(left_follow=True), 10.06 + number * 0.04)
    np.testing.assert_array_equal(q[idx], np.ones(7))


@pytest.mark.parametrize('source', ['input', 'state'])
def test_watchdogs_stop_commands_and_require_explicit_reenable(source):
    engine, _ = make_engine()
    tick(engine, hands(left_follow=True), 10.02)
    now = 10.02 + 0.16
    if source == 'input':
        engine.update_state(engine.names, engine.state, 10.10)
        engine.update_state(engine.names, engine.state, now)
    else:
        engine.update_input(hands(left_follow=True), 10.10)
        engine.update_input(hands(left_follow=True), now)
    assert engine.step(now) is None
    assert not engine.enabled and 'timeout' in engine.status
    engine.update_state(engine.names, engine.state, now)
    engine.update_input(hands(left_follow=True), now)
    assert engine.step(now) is None
    assert not engine.enable(now)[0]
    engine.update_input(hands(), now + 0.01)
    assert engine.enable(now + 0.01)[0]
    tick(engine, hands(left_follow=True, left_pose=pose(x=10)), now + 0.02)
    np.testing.assert_allclose(engine.anchors['left'][0][:3, 3], [10, 0, 0])


@pytest.mark.parametrize('source', ['input', 'state'])
def test_timeout_recovery_callback_before_timer_cannot_keep_engine_armed(source):
    engine, _ = make_engine()
    tick(engine, hands(left_follow=True), 10.02)
    # Both callbacks may precede the overdue output timer after a scheduling
    # stall. Receiving new data must not erase the preceding watchdog gap.
    now = 10.20
    if source == 'input':
        assert engine.update_input(hands(left_follow=True), now)
    else:
        assert engine.update_state(engine.names, engine.state, now)
    assert not engine.enabled
    assert engine.step(now) is None
    assert engine.update_state(engine.names, engine.state, now)
    assert engine.update_input(hands(left_follow=True), now)
    assert not engine.enable(now)[0]
    assert engine.update_input(hands(), now + 0.01)
    assert engine.enable(now + 0.01)[0]


@pytest.mark.parametrize('kind', [
    'missing', 'duplicate', 'nonfinite', 'outside_gripper'])
def test_invalid_feedback_disables_and_cannot_be_rearmed_without_fresh_state(kind):
    engine, _ = make_engine()
    names, q = list(engine.names), engine.state.copy()
    if kind == 'missing':
        names, q = names[:-1], q[:-1]
    elif kind == 'duplicate':
        names[1] = names[0]
    elif kind == 'nonfinite':
        q[0] = np.nan
    else:
        q[names.index('left_gripper')] = 0.049
    assert not engine.update_state(names, q, 10.02)
    assert not engine.enabled
    assert engine.step(10.02) is None
    assert not engine.enable(10.02)[0]
    assert engine.update_state(engine.names, np.zeros(len(engine.names)), 10.03)
    assert engine.enable(10.03)[0]


@pytest.mark.parametrize('hardware', [False, True])
def test_arm_feedback_limit_tolerance_is_only_a_hardware_startup_check(hardware):
    engine, q = make_engine(hardware=hardware)
    q[0] = 1.02
    assert engine.update_state(engine.names, q, 10.02) is hardware
    if hardware:
        assert engine.enabled
        assert engine.state[0] == 1.0
        assert engine.raw_state[0] == 1.02
        engine.disable('restart')
        assert engine.enable(10.02)[0]
    else:
        assert not engine.enabled
        assert not engine.enable(10.02)[0]


@pytest.mark.parametrize('side,sign', [('left', 1), ('right', -1)])
def test_first_hardware_enable_rejects_arm_feedback_more_than_ten_degrees(side, sign):
    chains = {name: FakeChain() for name in ('left', 'right')}
    engine = TeleopEngine(chains, ARM_JOINTS, hardware=True,
                          home_positions={name: np.zeros(7) for name in chains})
    q = np.zeros(len(ARM_JOINTS))
    index = engine.names.index(f'{side}_elbow_pitch')
    q[index] = sign * (1.0 + np.deg2rad(10.01))
    assert engine.update_state(engine.names, q, 10.)
    assert engine.update_input(hands(), 10.)
    ok, reason = engine.enable(10.)
    assert not ok and not engine.enabled
    assert f'{side}_elbow_pitch' in reason and '10 deg startup tolerance' in reason
    assert engine.command is None
    assert engine.raw_state[index] == q[index]


def test_shuffled_feedback_and_command_joint_order_remain_correct():
    names = list(reversed(JOINTS))
    engine, _ = make_engine(names=names)
    values = {name: 0.01 * (index - 5) for index, name in enumerate(ARM_JOINTS)}
    values.update(left_gripper=0.012, right_gripper=0.034)
    feedback_names = sorted(names)
    assert engine.update_state(feedback_names, [values[name] for name in feedback_names], 10.01)
    engine.disable('prepare rearm')
    assert engine.enable(10.01)[0]
    np.testing.assert_array_equal(engine.command, [values[name] for name in names])
    before = engine.command.copy()
    tick(engine, hands(left_follow=True), 10.02)
    q = tick(engine, hands(left_follow=True, left_pose=pose(x=0.1)), 10.04)
    assert q[names.index('left_shoulder_pitch')] > before[names.index('left_shoulder_pitch')]
    np.testing.assert_array_equal(q[engine.indices['right']], before[engine.indices['right']])


@pytest.mark.parametrize('sample', [
    hands(left_follow=True, left_pose=pose(x=0.151)),
    hands(left_follow=True, left_pose=pose(yaw=0.801)),
])
def test_tracking_spikes_stop_the_whole_engine(sample):
    engine, _ = make_engine()
    tick(engine, hands(left_follow=True, right_follow=True), 10.02)
    before = engine.command.copy()
    assert not engine.update_input(sample, 10.04)
    assert not engine.enabled and 'tracking jump' in engine.status
    assert engine.step(10.04) is None
    np.testing.assert_array_equal(engine.command, before)


@pytest.mark.parametrize('corruption', ['reflection', 'nan', 'scale', 'last_row', 'shape'])
def test_invalid_pose_matrices_cannot_reach_solver(corruption):
    engine, _ = make_engine()
    matrix = np.eye(4)
    if corruption == 'reflection':
        matrix[0, 0] = -1
    elif corruption == 'nan':
        matrix[0, 3] = np.nan
    elif corruption == 'scale':
        matrix[0, 0] = 2
    elif corruption == 'last_row':
        matrix[3, 0] = 1
    else:
        matrix = np.eye(3)
    assert not valid_transform(matrix)
    assert not engine.update_input(hands(left_follow=True, left_pose=matrix), 10.02)
    assert engine.step(10.02) is None
    assert not engine.chains['left'].targets


@pytest.mark.parametrize('field, value', [
    ('trigger', np.nan), ('trigger', -0.01), ('grip', np.inf), ('grip', 1.01)])
def test_invalid_analog_fields_disable(field, value):
    engine, _ = make_engine()
    sample = hands()
    setattr(sample['left'], field, value)
    assert not engine.update_input(sample, 10.02)
    assert not engine.enabled


def test_grippers_move_independently_of_follow_and_are_meter_bounded():
    engine, initial = make_engine(gripper_position=0.0465)
    left = engine.names.index('left_gripper')
    right = engine.names.index('right_gripper')
    q = tick(engine, hands(left_trigger=1, right_grip=1), 10.02)
    assert q[left] == pytest.approx(0.047)
    assert q[right] == pytest.approx(initial[right] - .03 * .02)
    np.testing.assert_array_equal(q[:14], initial[:14])
    q = tick(engine, hands(left_follow=True, left_trigger=1, right_grip=1), 10.04)
    assert q[left] == pytest.approx(0.047)
    assert q[right] == pytest.approx(initial[right] - .03 * .04)
    previous = q[left]
    q = tick(engine, hands(left_follow=True, left_trigger=1, left_grip=1), 10.06)
    assert q[left] == previous  # Open and close held simultaneously are neutral.
    for number in range(50):
        q = tick(engine, hands(left_follow=True, left_grip=1), 10.10 + number * 0.04)
    assert q[left] == 0.0
    assert 0 <= q[left] <= 0.047
    assert q[right] == pytest.approx(initial[right] - .03 * .04)


def test_ik_failure_holds_frame_and_retries_same_anchor_without_release():
    engine, initial = make_engine()
    engine.chains['left'].success = False
    q = tick(engine, hands(left_follow=True, right_follow=True), 10.02)
    np.testing.assert_array_equal(q, initial)
    anchor = tuple(value.copy() for value in engine.anchors['left'])
    assert not engine.need_release['left'] and engine.holding['left']
    assert engine.ik_waiting['left']
    assert engine.status.startswith('enabled; limited: left IK waiting')
    for frame in range(2, 5):
        q = tick(engine, hands(left_follow=True, right_follow=True,
                               left_pose=pose(x=0.1), right_pose=pose(y=0.1)), 10 + frame * .02)
        np.testing.assert_array_equal(q[engine.indices['left']], initial[engine.indices['left']])
        assert q[engine.indices['right'][1]] > 0
        assert 'left IK waiting' in engine.status
        assert 'right IK waiting' not in engine.status
        assert engine.holding['left'] and not engine.need_release['left']
    engine.chains['left'].success = True
    q = tick(engine, hands(left_follow=True, right_follow=True,
                           left_pose=pose(x=0.1), right_pose=pose(y=0.1)), 10.10)
    assert q[engine.indices['left'][0]] > 0
    assert not engine.ik_waiting['left']
    assert 'IK waiting' not in engine.status
    for old, new in zip(anchor, engine.anchors['left']):
        np.testing.assert_array_equal(old, new)


def test_two_arm_ik_waiting_status_is_independent_and_clears_on_release():
    engine, _ = make_engine()
    for chain in engine.chains.values():
        chain.success = False
    tick(engine, hands(left_follow=True, right_follow=True), 10.02)
    assert 'left IK waiting' in engine.status and 'right IK waiting' in engine.status
    engine.chains['right'].success = True
    tick(engine, hands(left_follow=True, right_follow=True), 10.04)
    assert 'left IK waiting' in engine.status and 'right IK waiting' not in engine.status
    tick(engine, hands(right_follow=True), 10.06)
    assert engine.status == 'enabled; hold X/A to follow'
    assert not engine.ik_waiting['left']


def test_partial_progress_reports_full_target_lag_and_measured_command():
    engine, _ = make_engine(hardware=False)
    tick(engine, hands(left_follow=True), 10.02)
    previous = engine.command.copy()
    command = tick(engine, hands(left_follow=True, left_pose=pose(x=.14)), 10.04)
    record = engine.telemetry['left']
    assert record['attempted'] and record['progress'] and record['limited']
    assert record['solve_ms'] >= 0
    assert not engine.ik_waiting['left']
    assert 'left following with pose lag' in engine.status
    assert command[0] > previous[0]
    assert record['position_error_m'] > .03
    assert record['attempt_position_error_m'] < 1e-12
    np.testing.assert_array_equal(record['command_q'], command[:7])
    np.testing.assert_allclose(record['command_pose']['position'], command[:3])
    np.testing.assert_allclose(record['desired_pose']['position'],
                               engine.filtered['left'][:3, 3])
    np.testing.assert_allclose(record['controller_pose']['position'], [.14, 0., 0.])
    np.testing.assert_allclose(record['controller_origin_pose']['position'], [0., 0., 0.])
    np.testing.assert_allclose(record['robot_origin_pose']['position'], previous[:3])
    assert 'measured_q' not in record
    assert record['joint_limit_margin_rad'] == pytest.approx(1 - command[0])


def test_diagnostics_cannot_replay_old_samples_when_released_disabled_or_zero_dt():
    engine, _ = make_engine(hardware=False)
    tick(engine, hands(left_follow=True), 10.02)
    assert set(engine.telemetry) == {'left'}
    tick(engine, hands(left_follow=True), 10.02)
    assert engine.telemetry == {}
    tick(engine, hands(left_follow=True), 10.04)
    assert set(engine.telemetry) == {'left'}
    tick(engine, hands(), 10.06)
    assert engine.telemetry == {} and not engine.tracking_lag['left']
    tick(engine, hands(left_follow=True), 10.08)
    engine.disable('operator pause')
    assert engine.step(10.10) is None and engine.telemetry == {}


def test_incremental_cartesian_target_preserves_combined_motion_direction():
    engine, _ = make_engine()
    tick(engine, hands(left_follow=True), 10.02)
    tick(engine, hands(left_follow=True, left_pose=pose(x=.1, yaw=.6)), 10.04)
    desired = engine.filtered['left']
    attempted = engine.chains['left'].targets[-1]
    desired_angle = Rotation.from_matrix(desired[:3, :3]).magnitude()
    attempted_angle = Rotation.from_matrix(attempted[:3, :3]).magnitude()
    assert attempted_angle == pytest.approx(.05)
    assert np.linalg.norm(attempted[:3, 3]) <= .01 + 1e-12
    assert attempted[0, 3] / desired[0, 3] == pytest.approx(attempted_angle / desired_angle)
    assert desired[0, 3] > .01  # The absolute intent is retained, not rebased or clipped.


def test_joint_velocity_limit_scales_whole_solution_direction():
    engine, _ = make_engine()
    tick(engine, hands(left_follow=True), 10.02)
    delta = np.array([.2, .1, -.05, .03, 0, 0, 0])
    engine.chains['left'].forced_q = delta
    before = engine.command.copy()
    result = tick(engine, hands(left_follow=True), 10.04)
    np.testing.assert_allclose(result[engine.indices['left']] - before[engine.indices['left']],
                               delta * (.8 * .02 / .2), atol=1e-12)


def test_fast_absolute_input_cannot_accumulate_an_ik_seed_window_backlog():
    engine, _ = make_engine()
    # Large absolute hand displacement must still use local IK seed steps.
    chain = engine.chains['left']
    original = chain.track

    def bounded_solver(target, seed, **options):
        result = original(target, seed, **options)
        result.accepted = np.max(np.abs(result.q - seed)) <= options['consistency_limit']
        return result

    chain.track = bounded_solver
    tick(engine, hands(left_follow=True), 10.02)
    previous = engine.command.copy()
    for frame in range(1, 81):
        q = tick(engine, hands(left_follow=True, left_pose=pose(x=.04 * frame)),
                 10.02 + frame * .02)
        assert not engine.ik_waiting['left'] and engine.holding['left']
        assert not engine.need_release['left']
        assert np.max(np.abs(q - previous)) <= .8 * .02 + 1e-12
        # Each actual attempt stays local despite a large absolute target lag.
        assert np.linalg.norm(chain.targets[-1][:3, 3] - chain.forward(previous[:7])[:3, 3]) <= (
            .01 + 1e-12)
        previous = q
    assert engine.filtered['left'][0, 3] - chain.forward(q[:7])[0, 3] > .35


def test_follow_has_priority_over_home_like_original_demo():
    engine, _ = make_engine()
    tick(engine, hands(left_follow=True), 10.02)
    tick(engine, hands(left_follow=True, left_reset=True), 10.04)
    assert not engine.need_release['left'] and engine.holding['left']
    assert not engine.return_plans and not engine.home_pending['left']
    tick(engine, hands(left_follow=True), 10.06)
    assert engine.holding['left']
    tick(engine, hands(), 10.08)
    tick(engine, hands(left_follow=True), 10.10)
    assert engine.holding['left']


@pytest.mark.parametrize('setting', [name for name in Settings.__dataclass_fields__
                                     if name not in ('return_side_abduct_deg',
                                                     'ik_posture_weight',
                                                     'elbow_swivel_left',
                                                     'elbow_swivel_right')])
def test_nonpositive_settings_are_rejected(setting):
    with pytest.raises(ValueError, match=setting):
        Settings(**{setting: 0})


@pytest.mark.parametrize('setting,value', [
    ('ik_posture_weight', -0.1), ('ik_posture_weight', 1.01),
    ('elbow_swivel_left', -60.01), ('elbow_swivel_right', 60.01),
    ('elbow_swivel_left', float('nan')), ('return_planning_budget_s', .011),
])
def test_invalid_posture_or_planning_configuration_rejected(setting, value):
    with pytest.raises(ValueError, match=setting):
        Settings(**{setting: value})


def test_zero_posture_weight_and_signed_swivel_configuration_are_supported():
    cfg = Settings(ik_posture_weight=0., elbow_swivel_left=-20., elbow_swivel_right=20.)
    assert cfg.ik_posture_weight == 0.


def test_posture_waits_for_motion_on_every_clutch_but_small_tcp_motion_is_not_lost():
    engine, initial = make_engine(hardware=False)
    engine.posture_preferences['left'] = {
        'posture_reference': np.zeros(7), 'posture_weight': .1,
        'posture_joint_weights': [0, 0, 1, 0, 0, 0, 0]}
    chain = engine.chains['left']
    original = chain.track
    calls = []

    def tracked(*args, **kwargs):
        calls.append(kwargs)
        return original(*args, **kwargs)

    chain.track = tracked
    for now in (10.02, 10.04, 10.06):
        tick(engine, hands(left_follow=True), now)
        assert 'posture_reference' not in calls[-1]
        np.testing.assert_array_equal(engine.command, initial)
    tick(engine, hands(left_follow=True, left_pose=pose(x=.0005)), 10.08)
    assert 'posture_reference' not in calls[-1]
    assert engine.command[0] > initial[0]  # Submillimeter TCP motion still works.
    tick(engine, hands(left_follow=True, left_pose=pose(x=.002)), 10.10)
    assert 'posture_reference' in calls[-1]
    tick(engine, hands(left_follow=True, left_pose=pose(x=.002)), 10.12)
    assert 'posture_reference' in calls[-1]
    tick(engine, hands(), 10.14)
    before = engine.command.copy()
    for now in (10.16, 10.18, 10.20):
        tick(engine, hands(left_follow=True, left_pose=pose(x=.1)), now)
        assert 'posture_reference' not in calls[-1]
        np.testing.assert_allclose(engine.command, before, atol=1e-12)


def test_no_grippers_arm_only_mode_is_supported():
    engine, initial = make_engine(names=ARM_JOINTS)
    q = tick(engine, hands(left_follow=True, left_trigger=1), 10.02)
    assert len(q) == 14
    np.testing.assert_array_equal(q, initial)


def test_enable_requires_feedback_live_tracking_and_released_buttons():
    chains = {'left': FakeChain(), 'right': FakeChain()}
    engine = TeleopEngine(chains, ARM_JOINTS, hardware=True)
    assert engine.step(10.0) is None
    assert not engine.enable(10.0)[0]
    assert engine.update_state(ARM_JOINTS, np.zeros(14), 10.0)
    assert not engine.enable(10.0)[0]
    assert engine.update_input(hands(left_valid=False, right_valid=False), 10.0)
    assert not engine.enable(10.0)[0]
    assert engine.update_input(hands(left_reset=True), 10.0)
    assert not engine.enable(10.0)[0]
    assert engine.update_input(hands(), 10.0)
    assert engine.enable(10.0)[0]


def test_enabling_with_one_untracked_hand_requires_its_valid_release_before_follow():
    engine, _ = make_engine()
    engine.disable('prepare partial tracking')
    assert engine.update_input(hands(left_valid=False), 10.01)
    assert engine.enable(10.01)[0]
    # Recovery arrives before the first output timer tick. A held button may
    # not be mistaken for a deliberate clutch engagement after enabling.
    assert engine.update_input(hands(left_follow=True), 10.015)
    assert engine.step(10.02) is not None
    assert not engine.holding['left']
    tick(engine, hands(), 10.04)
    tick(engine, hands(left_follow=True), 10.06)
    assert engine.holding['left']


@pytest.fixture
def canonical_chains():
    try:
        source = canonical_model_path()
    except FileNotFoundError:
        pytest.skip('Canonical lite_urdf is neither checked out nor installed')
    return {
        side: KinematicChain(source.read_text(), 'world_root', f'{side}_gripper_tip_middle_link',
                             [f'{side}_{suffix}' for suffix in ARM_SUFFIXES])
        for side in ('left', 'right')
    }


def test_measured_straight_elbow_offsets_keep_hardware_following_with_legal_commands(
        canonical_chains):
    from bar_teleop_vr.postures import DEMO_HOME

    engine = TeleopEngine(canonical_chains, ARM_JOINTS, hardware=True)
    measured = np.r_[DEMO_HOME['left'], DEMO_HOME['right']]
    elbows = [engine.names.index(f'{side}_elbow_pitch') for side in ('left', 'right')]
    measured[elbows] = [.0115, -.046]
    assert engine.update_state(ARM_JOINTS, measured, 10.)
    assert engine.update_input(hands(), 10.)
    assert engine.enable(10.)[0]
    for frame, values in enumerate(zip(np.linspace(.0115, .0506, 21),
                                       np.linspace(-.046, -.094, 21)), 1):
        measured[elbows] = values
        command = tick(engine, hands(left_follow=True, right_follow=True,
                                     left_pose=pose(x=.001 * frame),
                                     right_pose=pose(x=.001 * frame)),
                       10. + .02 * frame, feedback=measured)
        assert engine.enabled and command is not None
        np.testing.assert_array_equal(engine.raw_state, measured)
        for side, chain in canonical_chains.items():
            assert np.all(command[engine.indices[side]] >= chain.lower)
            assert np.all(command[engine.indices[side]] <= chain.upper)
        np.testing.assert_array_equal(engine.state[elbows], [0., 0.])
    # Bounded IK state must not conceal real encoder motion in the watchdog.
    np.testing.assert_allclose(engine.state_velocity[elbows], [.09775, -.12])


def test_real_canonical_lite_chains_integrate_with_both_clutches(canonical_chains):
    chains = canonical_chains
    engine = TeleopEngine(chains, ARM_JOINTS, hardware=True)
    # Exercise the actual default preview posture used for VR operation.
    initial = np.array([0.3, -1.0, 0.0, -1.7, -0.7, 0.0, 0.3,
                        0.3, 1.0, 0.0, 1.7, 0.7, 0.0, -0.3])
    assert engine.update_state(ARM_JOINTS, initial, 10.0)
    assert engine.update_input(hands(), 10.0)
    assert engine.enable(10.0)[0]
    q = tick(engine, hands(left_follow=True, right_follow=True), 10.02)
    np.testing.assert_array_equal(q, initial)
    for number in range(1, 6):
        sample = hands(left_follow=True, right_follow=True,
                       left_pose=pose(x=0.004 * number), right_pose=pose(z=0.004 * number))
        q = tick(engine, sample, 10.02 + number * 0.02)
        assert engine.holding['left'] and engine.holding['right']
    for side, axis in [('left', 0), ('right', 2)]:
        idx = engine.indices[side]
        before = chains[side].forward(initial[idx])
        after = chains[side].forward(q[idx])
        assert after[axis, 3] > before[axis, 3]
        assert np.all(q[idx] >= chains[side].lower)
        assert np.all(q[idx] <= chains[side].upper)


def _canonical_engine(chains):
    engine = TeleopEngine(chains, ARM_JOINTS, hardware=False)
    initial = np.array([.3, -1., 0., -1.7, -.7, 0., .3,
                        .3, 1., 0., 1.7, .7, 0., -.3])
    engine.update_state(ARM_JOINTS, initial, 10.)
    engine.update_input(hands(), 10.)
    assert engine.enable(10.)[0]
    tick(engine, hands(left_follow=True, right_follow=True), 10.02)
    origins = {side: chains[side].forward(initial[engine.indices[side]])
               for side in chains}
    return engine, initial, origins


def _known_fk_hands(engine, initial, origins, displacement):
    result = {}
    for side, chain in engine.chains.items():
        q = initial[engine.indices[side]].copy()
        q[0] += displacement
        target = chain.forward(q)
        controller = np.eye(4)
        controller[:3, 3] = target[:3, 3] - origins[side][:3, 3]
        controller[:3, :3] = target[:3, :3] @ origins[side][:3, :3].T
        result[side] = Hand(controller, True, True)
    return result


def test_real_lite_follow_progresses_without_self_collision(canonical_chains):
    from bar_teleop_ik.collision import FullBodyCollision
    import xacro

    model = xacro.process_file(str(canonical_model_path())).toxml()
    checker = FullBodyCollision(model, JOINTS)
    engine = TeleopEngine(canonical_chains, JOINTS, hardware=False,
                          collision_checker=checker)
    initial = np.array([.3, -1., 0., -1.7, -.7, 0., .3,
                        .3, 1., 0., 1.7, .7, 0., -.3, .02, .02])
    assert checker.check(initial).safe
    assert engine.update_state(JOINTS, initial, 10.)
    assert engine.update_input(hands(), 10.)
    assert engine.enable(10.)[0]
    tick(engine, hands(left_follow=True, right_follow=True), 10.02)
    origins = {side: chain.forward(initial[engine.indices[side]])
               for side, chain in canonical_chains.items()}
    previous = initial.copy()
    for frame in range(1, 11):
        sample = _known_fk_hands(engine, initial, origins, frame * .002)
        previous = tick(engine, sample, 10.02 + frame * .02, feedback=previous)
        assert checker.check(previous).safe
    assert np.max(np.abs(previous[:14] - initial[:14])) > .001
    assert not any(engine.collision_hold.values())


def test_real_submillimeter_input_moves_continuously_without_tolerance_deadband(canonical_chains):
    engine, initial, origins = _canonical_engine(canonical_chains)
    moving = {side: 0 for side in canonical_chains}
    previous = initial.copy()
    for frame in range(1, 61):
        sample = _known_fk_hands(engine, initial, origins, frame * .001)
        q = tick(engine, sample, 10.02 + frame * .02, feedback=previous)
        for side in canonical_chains:
            idx = engine.indices[side]
            moving[side] += int(np.linalg.norm(q[idx] - previous[idx]) > 1e-8)
            assert not engine.need_release[side]
        previous = q
    assert min(moving.values()) >= 45  # Previously only a handful of 4 mm/0.04 rad jumps.
    assert engine.status == 'enabled; hold X/A to follow'


def test_real_fast_motion_return_recovers_with_same_clutch_and_bounded_commands(canonical_chains):
    engine, initial, origins = _canonical_engine(canonical_chains)
    previous = initial.copy()
    furthest = {side: 0. for side in canonical_chains}
    profile = [-frame * .04 for frame in range(1, 31)]
    profile += [-frame * .04 for frame in range(29, -1, -1)] + [0.] * 70
    for frame, displacement in enumerate(profile, 1):
        sample = _known_fk_hands(engine, initial, origins, displacement)
        q = tick(engine, sample, 10.02 + frame * .02, feedback=previous)
        assert engine.enabled and np.isfinite(q).all()
        assert np.max(np.abs(q - previous)) <= .8 * .02 + 1e-12
        for side, chain in canonical_chains.items():
            idx = engine.indices[side]
            assert engine.holding[side] and not engine.need_release[side]
            assert np.all(q[idx] >= chain.lower) and np.all(q[idx] <= chain.upper)
            distance = np.linalg.norm(chain.forward(q[idx])[:3, 3] - origins[side][:3, 3])
            furthest[side] = max(furthest[side], distance)
        previous = q
    assert min(furthest.values()) > .01
    for side, chain in canonical_chains.items():
        returned = chain.forward(q[engine.indices[side]])
        assert np.linalg.norm(returned[:3, 3] - origins[side][:3, 3]) < .01
        assert Rotation.from_matrix(returned[:3, :3] @ origins[side][:3, :3].T).magnitude() < .05
    assert engine.status == 'enabled; hold X/A to follow'


def test_real_midpoint_sequence_stays_bounded_and_retries_any_kdl_search_failure(canonical_chains):
    chains = canonical_chains
    attempts = []

    def record(side):
        original = chains[side].track

        def solve(target, seed, **options):
            result = original(target, seed, **options)
            attempts.append((side, seed.copy(), result, options['consistency_limit']))
            return result

        chains[side].track = solve

    for side in chains:
        record(side)
    engine = TeleopEngine(chains, ARM_JOINTS, hardware=True)
    initial = np.concatenate([(chains[side].lower + chains[side].upper) / 2
                              for side in ('left', 'right')])
    assert engine.update_state(ARM_JOINTS, initial, 10.0)
    assert engine.update_input(hands(), 10.0)
    assert engine.enable(10.0)[0]
    previous = tick(engine, hands(left_follow=True, right_follow=True), 10.02)
    for number in range(1, 6):
        # This near-singular posture may make KDL reject a pose within the
        # seed window. Do not require randomized search to find a particular
        # branch; require bounded output and a held frame on any failure.
        sample = hands(left_follow=True, right_follow=True,
                       left_pose=pose(x=0.004 * number), right_pose=pose(z=0.004 * number))
        q = tick(engine, sample, 10.02 + number * 0.02)
        assert engine.enabled and np.isfinite(q).all()
        assert np.all(np.abs(q - previous) <= engine.cfg.max_joint_speed * 0.02 + 1e-12)
        for side in chains:
            idx = engine.indices[side]
            assert np.all(q[idx] >= chains[side].lower)
            assert np.all(q[idx] <= chains[side].upper)
            assert engine.holding[side] and not engine.need_release[side]
            if engine.ik_waiting[side]:
                np.testing.assert_array_equal(q[idx], previous[idx])
        previous = q.copy()
    assert attempts
    for side, seed, result, window in attempts:
        assert window == 0.35
        assert np.all(np.abs(result.q - seed) <= window)
        assert engine.holding[side] and not engine.need_release[side]


@pytest.mark.parametrize('translation,rotation,near_limit', [
    ([.25, 0, 0], [0, 0, 0], False),
    ([0, 0, -.20], [0, .8, 0], True),
])
def test_real_free_cartesian_reach_limit_hold_and_return_without_reclutch(
        canonical_chains, translation, rotation, near_limit):
    # These are free hand targets, deliberately not generated by robot FK.
    # They may be unreachable: require bounded useful motion and recovery, not
    # a false claim that a boundary pose was reached with zero residual.
    engine = TeleopEngine(canonical_chains, ARM_JOINTS, hardware=False)
    initial = np.array([.3, -1., 0., -1.7, -.7, 0., .3,
                        .3, 1., 0., 1.7, .7, 0., -.3])
    if near_limit:
        for side, chain in canonical_chains.items():
            initial[engine.indices[side][0]] = chain.upper[0] - .02
    engine.update_state(ARM_JOINTS, initial, 10.)
    engine.update_input(hands(), 10.)
    assert engine.enable(10.)[0]
    previous = tick(engine, hands(left_follow=True, right_follow=True), 10.02)
    origins = {side: chain.forward(initial[engine.indices[side]])
               for side, chain in canonical_chains.items()}
    furthest = {side: 0. for side in canonical_chains}
    limited = {side: False for side in canonical_chains}
    profile = list(np.linspace(.01, 1., 100)) + [1.] * 50
    profile += list(np.linspace(.99, 0., 100)) + [0.] * 200
    for frame, fraction in enumerate(profile, 1):
        controller = np.eye(4)
        controller[:3, 3] = fraction * np.asarray(translation)
        controller[:3, :3] = Rotation.from_rotvec(fraction * np.asarray(rotation)).as_matrix()
        q = tick(engine, hands(left_follow=True, right_follow=True,
                               left_pose=controller, right_pose=controller),
                 10.02 + frame * .02, feedback=previous)
        assert engine.enabled and np.isfinite(q).all()
        assert np.max(np.abs(q - previous)) <= .8 * .02 + 1e-12
        for side, chain in canonical_chains.items():
            idx = engine.indices[side]
            assert engine.holding[side] and not engine.need_release[side]
            assert np.all(q[idx] >= chain.lower) and np.all(q[idx] <= chain.upper)
            actual = chain.forward(q[idx])
            furthest[side] = max(furthest[side], float(np.linalg.norm(
                actual[:3, 3] - origins[side][:3, 3])))
            limited[side] |= engine.telemetry[side]['limited']
            if engine.ik_waiting[side]:
                np.testing.assert_array_equal(q[idx], previous[idx])
        previous = q
    assert min(furthest.values()) > .01
    assert any(limited.values())  # Large reach must not be presented as exact following.
    for side, chain in canonical_chains.items():
        actual = chain.forward(q[engine.indices[side]])
        assert np.linalg.norm(actual[:3, 3] - origins[side][:3, 3]) < .01
        assert Rotation.from_matrix(actual[:3, :3] @ origins[side][:3, :3].T).magnitude() < .05


def test_invalid_preview_feedback_must_be_replaced_before_reenable():
    engine, _ = make_engine(hardware=False)
    assert not engine.update_state([], [], 10.02)
    assert not engine.enable(10.02)[0]


def test_invalid_input_must_be_replaced_before_reenable():
    engine, _ = make_engine()
    assert not engine.update_input({}, 10.02)
    assert not engine.enable(10.02)[0]


def test_tracking_loss_requires_button_release_even_if_adapter_clears_follow():
    engine, _ = make_engine()
    tick(engine, hands(left_follow=True), 10.02)
    tick(engine, hands(left_valid=False, left_follow=False), 10.04)
    assert 'left tracking lost' in engine.status
    tick(engine, hands(left_follow=True), 10.06)
    assert not engine.holding['left']
    assert 'left release X before following' in engine.status
    tick(engine, hands(left_follow=True), 10.07)
    assert 'left release X before following' in engine.status
    tick(engine, hands(), 10.08)
    tick(engine, hands(left_follow=True), 10.10)
    assert engine.holding['left']
    assert engine.status == 'enabled; hold X/A to follow'


def test_tracking_loss_between_timer_ticks_still_requires_release():
    engine, _ = make_engine()
    tick(engine, hands(left_follow=True), 10.02)
    assert engine.update_input(hands(left_valid=False), 10.025)
    assert engine.update_input(hands(left_follow=True), 10.03)
    assert engine.step(10.04) is not None
    assert not engine.holding['left']


def test_home_tap_during_follow_does_not_interrupt_follow():
    engine, _ = make_engine()
    tick(engine, hands(left_follow=True), 10.02)
    assert engine.update_input(hands(left_follow=True, left_reset=True), 10.025)
    assert engine.update_input(hands(left_follow=True), 10.03)
    assert engine.step(10.04) is not None
    assert engine.holding['left'] and not engine.return_plans


def test_release_and_reclutch_between_timer_ticks_still_reanchors():
    engine, initial = make_engine()
    tick(engine, hands(left_follow=True), 10.02)
    assert engine.update_input(hands(left_pose=pose(x=0.1)), 10.025)
    assert engine.update_input(hands(left_follow=True, left_pose=pose(x=0.1)), 10.03)
    q = engine.step(10.04)
    np.testing.assert_array_equal(q, initial)
    np.testing.assert_allclose(engine.anchors['left'][0][:3, 3], [0.1, 0, 0])


@pytest.mark.parametrize('side', ['left', 'right'])
def test_gripper_keeps_working_when_arm_ik_is_stalled(side):
    engine, initial = make_engine()
    engine.chains[side].success = False
    sample = hands(**{f'{side}_follow': True, f'{side}_trigger': 1.0})
    q = tick(engine, sample, 10.02)
    assert engine.ik_waiting[side]
    np.testing.assert_array_equal(q[:14], initial[:14])
    assert q[engine.names.index(f'{side}_gripper')] > initial[14]
    before = q.copy()
    q = tick(engine, hands(**{f'{side}_valid': False, f'{side}_trigger': 1.0}), 10.04)
    np.testing.assert_array_equal(q, before)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_home_tap_is_latched_between_ticks_and_follow_cancels_it(side):
    engine, initial = make_engine(hardware=False)
    # A nonzero fake-model pose takes long enough to observe the return.
    idx = engine.indices[side]
    engine.command[idx] = .3
    assert engine.update_input(hands(**{f'{side}_reset': True}), 10.01)
    assert engine.update_input(hands(), 10.015)
    assert engine.home_pending[side]
    q = tick(engine, hands(**{f'{side}_trigger': 1.0}), 10.02)
    assert side in engine.return_plans
    assert not engine.holding[side]
    assert q[engine.names.index(f'{side}_gripper')] == initial[14]
    plan = engine.return_plans[side]
    tick(engine, hands(), 10.04)
    assert engine.return_plans[side] is plan
    # Follow cancels at source receipt, even when released before the timer.
    assert engine.update_input(hands(**{f'{side}_follow': True}), 10.05)
    assert side not in engine.return_plans
    assert engine.update_input(hands(), 10.055)
    q = engine.step(10.06)
    before = q.copy()
    q = tick(engine, hands(**{f'{side}_follow': True, f'{side}_pose': pose(x=5)}), 10.08)
    np.testing.assert_allclose(q[idx], before[idx], atol=1e-12)
    assert engine.holding[side]


def test_home_requires_a_new_tracked_release_after_tracking_loss():
    engine, _ = make_engine(hardware=False)
    tick(engine, hands(left_reset=True), 10.02)
    assert 'left' in engine.return_plans
    tick(engine, hands(left_valid=False), 10.04)
    assert not engine.return_plans
    tick(engine, hands(left_reset=True), 10.06)
    assert not engine.return_plans
    tick(engine, hands(), 10.08)
    tick(engine, hands(left_reset=True), 10.10)
    assert 'left' in engine.return_plans
    engine.disable('operator pause')
    assert not engine.return_plans and not any(engine.home_pending.values())


@pytest.mark.parametrize('hardware', [False, True])
def test_return_is_cancelled_by_source_timeout_without_auto_resume(hardware):
    engine, _ = make_engine(hardware=hardware)
    tick(engine, hands(left_reset=True, right_reset=True), 10.02)
    # The original starts every requested side in the same control cycle.
    assert set(engine.return_plans) == {'left', 'right'}
    assert not any(engine.home_pending.values())
    assert engine.step(10.20) is None
    assert not engine.return_plans and not engine.enabled
    tick(engine, hands(left_reset=True), 10.22)
    assert not engine.enabled and not engine.enable(10.22)[0]
    tick(engine, hands(), 10.24)
    assert engine.enable(10.24)[0]
    tick(engine, hands(), 10.26)
    assert not engine.return_plans


def test_home_does_not_require_a_collision_checker():
    """The ported route certifies nothing about the swept volume."""
    engine, initial = make_engine(hardware=False)
    engine.collision_checker = None
    tick(engine, hands(left_reset=True), 10.02)
    assert set(engine.return_plans) == {'left'}
    plan = engine.return_plans['left']
    assert type(plan).__name__ == 'OriginalReturnPlan'
    assert plan.waypoints[0].shape == (7,) and len(plan.waypoints) >= 2
    for frame in range(1, 60):
        assert tick(engine, hands(), 10.02 + frame * .02) is not None
    np.testing.assert_allclose(engine.command[engine.indices['left']],
                               engine.home_positions['left'], atol=1e-9)
    assert initial[engine.indices['left'][0]] == 0.


def test_both_arms_return_in_the_same_control_cycle():
    """One plan per side; neither arm waits for the other to finish."""
    engine, initial = make_engine(hardware=False)
    initial[engine.indices['left'][0]] = .3
    initial[engine.indices['right'][0]] = -.3
    engine.command = initial.copy()
    tick(engine, hands(left_reset=True, right_reset=True), 10.02, feedback=initial)
    assert set(engine.return_plans) == {'left', 'right'}
    assert not any(engine.home_pending.values())
    for side in ('left', 'right'):
        np.testing.assert_array_equal(engine.return_plans[side].waypoints[0],
                                      initial[engine.indices[side]])
    previous = engine.command.copy()
    for frame in range(1, 400):
        now = 10.02 + frame * .02
        q = tick(engine, hands(), now, feedback=previous)
        assert q is not None and engine.enabled, engine.status
        assert np.max(np.abs(q - previous)) <= engine.cfg.max_return_joint_speed * .02 + 1e-12
        previous = q
        if not engine.return_plans:
            break
    assert not engine.return_plans
    for side in ('left', 'right'):
        np.testing.assert_allclose(previous[engine.indices[side]],
                                   engine.home_positions[side], atol=1e-6)


@pytest.mark.parametrize('follow_side,other', [('left', 'right'), ('right', 'left')])
def test_a_follow_press_cancels_only_that_side_return(follow_side, other):
    engine, _ = make_engine(hardware=False)
    engine.command[engine.indices['left']] = .3
    tick(engine, hands(left_reset=True, right_reset=True), 10.02)
    assert set(engine.return_plans) == {'left', 'right'}
    assert engine.update_input(hands(**{f'{follow_side}_follow': True}), 10.025)
    assert set(engine.return_plans) == {other}
    assert not any(engine.home_pending.values())
    # Even a follow tap released before the timer drops the plan for good.
    assert engine.update_input(hands(), 10.03)
    assert set(engine.return_plans) == {other}
    assert not engine.holding[follow_side]
    assert engine.holding[other] is False


def test_both_grippers_are_frozen_while_both_arms_return():
    engine, initial = make_engine(hardware=False)
    engine.command[engine.indices['left']] = .3
    engine.command[engine.indices['right']] = -.3
    sample = hands(left_reset=True, right_reset=True,
                   left_trigger=1., right_grip=1.)
    q = tick(engine, sample, 10.02)
    grips = [engine.names.index(f'{side}_gripper') for side in ('left', 'right')]
    np.testing.assert_array_equal(q[grips], initial[grips])
    for frame in range(1, 31):
        q = tick(engine, hands(left_trigger=1., right_grip=1.), 10.02 + frame * .02)
        assert engine.return_plans or any(engine.home_pending.values())
        np.testing.assert_array_equal(q[grips], initial[grips])


@pytest.mark.parametrize('offset_deg,completes', [(2.0, True), (7.0, False)])
def test_home_settles_with_a_static_tracking_error_inside_its_band(offset_deg, completes):
    """A position-controlled arm never reaches its target exactly.

    The original gate accepts the measured error inside its stage band and
    needs a tighter band only for the last stage. A larger static error must
    stop the return and report the value instead of waiting forever.
    """
    engine, measured = make_engine()
    idx = engine.indices['left']
    measured[idx[0]] = .3
    engine.command = measured.copy()
    began = 10.02
    assert tick(engine, hands(left_reset=True), began, feedback=measured) is not None
    plan = engine.return_plans['left']
    lag = np.zeros(len(engine.names))
    lag[idx[0]] = math.radians(offset_deg)
    for frame in range(1, 2001):
        now = began + .02 * frame
        sample = engine.command - lag
        assert engine.update_state(engine.names, sample, now,
                                   velocities=np.zeros(len(engine.names)))
        assert engine.update_input(hands(), now)
        q = engine.step(now)
        assert q is not None and engine.enabled, engine.status
        if plan.done or plan.blocked:
            break
    if completes:
        assert plan.done and not plan.blocked, plan.status
    else:
        assert plan.blocked and not plan.done
        assert 'deg' in plan.reason and not engine.return_plans


def test_return_holds_the_measured_pose_when_a_stage_cannot_finish():
    """SAFE_HOLD: overwrite the command with feedback instead of pressing on."""
    engine, measured = make_engine()
    idx = engine.indices['left']
    measured[idx[0]] = .3
    engine.command = measured.copy()
    began = 10.02
    assert tick(engine, hands(left_reset=True), began, feedback=measured) is not None
    plan = engine.return_plans['left']
    for frame in range(1, 2000):
        now = began + .02 * frame
        assert engine.update_state(engine.names, measured, now)
        assert engine.update_input(hands(), now)
        q = engine.step(now)
        assert q is not None and engine.enabled, engine.status
        if plan.blocked:
            np.testing.assert_array_equal(engine.command[idx], measured[idx])
            assert not engine.return_plans
            assert 'deg' in engine.status
            assert all(engine.need_release.values())
            return
    pytest.fail('a motionless arm never stopped its return')


def test_hardware_side_return_can_start_from_measured_straight_elbow_offset(canonical_chains):
    from bar_teleop_ik.collision import FullBodyCollision
    from bar_teleop_ik.startup_recovery import START_MEASUREMENT_TOLERANCE
    from bar_teleop_vr.postures import DEMO_HOME
    import xacro

    source = canonical_model_path()
    model = xacro.process_file(str(source), mappings={'emit_ros2_control': 'false'}).toxml()
    checker = FullBodyCollision(model, ARM_JOINTS,
                                measurement_tolerance=START_MEASUREMENT_TOLERANCE)
    engine = TeleopEngine(canonical_chains, ARM_JOINTS, hardware=True,
                          collision_checker=checker)
    measured = np.r_[DEMO_HOME['left'], DEMO_HOME['right']]
    measured[7] += .1
    measured[10] = -.0763
    assert engine.update_state(ARM_JOINTS, measured, 10., velocities=np.zeros(14))
    assert engine.update_input(hands(), 10.)
    assert engine.enable(10.)[0]
    bounded = engine.state.copy()
    assert checker.check_path(measured, bounded).safe
    began = settle_return_feedback(engine, measured) + .02
    assert engine.update_state(ARM_JOINTS, measured, began, velocities=np.zeros(14))
    assert engine.update_input(hands(right_reset=True), began)
    assert engine.step(began) is not None
    assert engine.enabled and set(engine.return_plans) == {'right'}
    plan = engine.return_plans['right']
    assert not plan.blocked
    # The route starts from the bounded command pose even though the measured
    # elbow sits slightly outside the model limits, exactly as the original
    # clipped its waypoints while reading the plan start from feedback.
    np.testing.assert_array_equal(plan.waypoints[0], bounded[engine.indices['right']])
    for frame in range(1, 301):
        now = began + .02 * frame
        assert engine.update_state(ARM_JOINTS, measured, now, velocities=np.zeros(14))
        assert engine.update_input(hands(), now)
        assert engine.step(now) is not None
        assert not plan.blocked, plan.reason
        if np.max(np.abs(engine.command - bounded)) > 1e-6:
            break
    else:
        pytest.fail('side return never progressed after legal boundary clipping')


def test_both_arms_return_to_demo_home_with_real_urdf(canonical_chains):
    """The original returns both requested arms at once, each on its own plan."""
    from bar_teleop_ik.collision import FullBodyCollision
    from bar_teleop_vr.postures import DEMO_HOME
    import xacro

    source = canonical_model_path()
    model = xacro.process_file(str(source), mappings={'emit_ros2_control': 'false'}).toxml()
    checker = FullBodyCollision(model, ARM_JOINTS)
    engine = TeleopEngine(canonical_chains, ARM_JOINTS, hardware=False)
    initial = np.r_[DEMO_HOME['left'], DEMO_HOME['right']]
    initial[[0, 7]] += .1
    assert checker.check(initial).safe
    assert engine.update_state(ARM_JOINTS, initial, 10.)
    assert engine.update_input(hands(), 10.)
    assert engine.enable(10.)[0]
    previous = tick(engine, hands(left_reset=True, right_reset=True), 10.02)
    plans = dict(engine.return_plans)
    assert set(plans) == {'left', 'right'} and not any(engine.home_pending.values())
    # Even a small shoulder offset uses the complete outward route, and both
    # arms run their own plan instead of one waiting for the other.
    for frame in range(1, 4001):
        now = 10.02 + frame * .02
        q = tick(engine, hands(left_reset=True, right_reset=True), now, feedback=previous)
        assert q is not None and engine.enabled
        plans.update(engine.return_plans)
        for side, plan in engine.return_plans.items():
            assert not plan.blocked, plan.reason
            assert 'yaw outward' in plan.phase_names
        assert np.max(np.abs(q - previous)) <= engine.cfg.max_return_joint_speed * .02 + 1e-12
        for side, chain in canonical_chains.items():
            assert np.all(q[engine.indices[side]] >= chain.lower)
            assert np.all(q[engine.indices[side]] <= chain.upper)
        previous = q
        if not engine.return_plans:
            break
    assert set(plans) == {'left', 'right'}
    assert all(plan.done for plan in plans.values())
    for side in canonical_chains:
        np.testing.assert_allclose(q[engine.indices[side]], engine.home_positions[side], atol=1e-9)
        tcp = canonical_chains[side].forward(q[engine.indices[side]])
        assert tcp[2, 3] < .3  # Natural arms-down, not ROS all-zero T pose.
    # A held Y/B must not launch another return after completion.
    held = tick(engine, hands(left_reset=True, right_reset=True), now + .02, feedback=q)
    np.testing.assert_array_equal(held, q)
    assert not engine.return_plans


def test_stuck_hardware_feedback_aborts_return_and_keeps_the_last_checked_hold():
    engine, initial = make_engine()
    initial[0] = .4
    engine.state = initial.copy()
    engine.raw_state = initial.copy()
    engine.command = initial.copy()
    began = settle_return_feedback(engine, initial) + .02
    previous = tick(engine, hands(left_reset=True), began)
    assert engine.return_plans
    for frame in range(1, 401):
        now = began + frame * .02
        q = tick(engine, hands(), now, feedback=initial)
        if engine._return_hold_reason:
            # SAFE_HOLD overwrites the command with the measured pose, so no
            # stale PD error keeps pressing the target the arm never reached.
            np.testing.assert_array_equal(q[engine.indices['left']],
                                          initial[engine.indices['left']])
            break
        assert np.max(np.abs(q - previous)) <= engine.cfg.max_return_joint_speed * .02 + 1e-12
        previous = q
    assert engine.enabled and q is not None
    assert 'home blocked' in engine.status
    assert not engine.return_plans
    np.testing.assert_array_equal(tick(engine, hands(), now + .02, feedback=initial), q)
    assert 'home blocked' in engine.status


@pytest.mark.parametrize('velocity', [[1.0], [float('nan')] * 16])
def test_invalid_velocity_feedback_cannot_be_used_for_return_arrival(velocity):
    engine, initial = make_engine()
    assert not engine.update_state(engine.names, initial, 10.02, velocities=velocity)
    assert not engine.enabled and engine.state is None


def test_velocity_feedback_is_reordered_and_can_be_estimated_from_positions():
    engine, initial = make_engine()
    velocities = np.arange(16, dtype=float) / 100
    assert engine.update_state(list(reversed(engine.names)), initial[::-1], 10.02,
                               velocities=velocities[::-1])
    np.testing.assert_allclose(engine.state_velocity, velocities)
    moved = initial.copy()
    moved[0] += .01
    assert engine.update_state(engine.names, moved, 10.04)
    assert engine.state_velocity[0] == pytest.approx(.5)


def test_return_setting_ranges_preserve_original_three_phase_option():
    assert Settings(return_side_abduct_deg=0).return_side_abduct_deg == 0
    for kwargs in ({'return_side_abduct_deg': -1}, {'return_side_abduct_deg': 91},
                   {'return_duration_s': .1}, {'return_duration_s': 31}):
        with pytest.raises(ValueError):
            Settings(**kwargs)


@pytest.mark.parametrize('oldest_source_frames', [1, 3])
@pytest.mark.parametrize('high', [.006, .008])
def test_home_cannot_report_settled_by_clipping_oscillating_limit_feedback(
        high, oldest_source_frames):
    engine, initial = make_engine()
    # Zero is the elbow endpoint in the real model. Bounded IK feedback must
    # not conceal raw encoder motion when the motor velocity is absent.
    engine.chains['left'].upper[3] = 0.0
    tick(engine, hands(left_reset=True), 10.02)
    plan = engine.return_plans['left']
    for frame in range(1, 61):
        feedback = initial.copy()
        feedback[3] = .002 if frame % 2 else high
        now = 10.02 + frame * .02
        acquired_at = 10.02 + (frame // oldest_source_frames) * .02 * oldest_source_frames
        assert engine.update_state(engine.names, feedback, acquired_at)
        assert engine.update_input(hands(), now)
        q = engine.step(now)
        assert q is not None and engine.state[3] == 0.0
        np.testing.assert_array_equal(engine.raw_state, feedback)
        if frame > 1 and oldest_source_frames == 1:
            assert abs(engine.state_velocity[3]) == pytest.approx((high - .002) / .02)
        assert not plan.done and not plan.blocked
    assert engine.return_plans['left'] is plan


def test_home_cannot_hide_accumulated_sub_count_encoder_drift():
    engine, initial = make_engine()
    engine.chains['left'].upper[3] = 0.
    tick(engine, hands(left_reset=True), 10.02)
    plan = engine.return_plans['left']
    for frame in range(1, 101):
        feedback = initial.copy()
        # Each 200 Hz step is below the position-jitter deadband, but the
        # sustained 0.06 rad/s drift is real and must prevent final arrival.
        feedback[3] = .0003 * frame
        q = tick(engine, hands(), 10.02 + frame * .005, feedback=feedback)
        assert q is not None and engine.state[3] == 0.
        assert not plan.done and not plan.blocked
    assert engine.return_plans['left'] is plan


def test_hardware_follow_reports_measured_error_separately_from_target_lag():
    engine, initial = make_engine()
    tick(engine, hands(left_follow=True, left_pose=pose()), 10.02)
    command = tick(engine, hands(left_follow=True, left_pose=pose(x=.1)), 10.04)
    report = engine.telemetry['left']
    # The command moved while the unmoved measured feedback stayed put, so the
    # real tracking error must be reported and must not be the target lag the
    # operator-facing "pose lag" text is derived from.
    assert report['measured_joint_error_rad'] > 0
    assert report['measured_worst_joint'] in engine.names
    assert report['measured_position_error_m'] > 0
    assert report['measured_position_error_m'] != pytest.approx(report['position_error_m'])
    np.testing.assert_allclose(engine.state, initial)
    np.testing.assert_allclose(report['measured_q'], initial[engine.indices['left']])
    assert np.any(command != initial)


def test_simulation_follow_omits_measured_error_it_cannot_observe():
    engine, _ = make_engine(hardware=False)
    tick(engine, hands(left_follow=True, left_pose=pose()), 10.02)
    tick(engine, hands(left_follow=True, left_pose=pose(x=.1)), 10.04)
    assert 'measured_joint_error_rad' not in engine.telemetry['left']
    assert engine.telemetry['left']['position_error_m'] >= 0


def test_return_telemetry_reports_the_bounds_that_decide_a_home_phase():
    engine, initial = make_engine()
    tick(engine, hands(left_reset=True), 10.02)
    assert set(engine.return_plans) == {'left'}
    report = engine.telemetry.get('left')
    assert report is not None, 'a running home phase reported no evidence'
    assert report['attempted'] is True
    assert report['return_phase'] >= 1 and report['return_phases'] >= 1
    assert report['return_tolerance_rad'] in (
        engine.cfg.return_arrival_tolerance_rad, engine.cfg.return_final_tolerance_rad)
    assert report['measured_joint_error_rad'] >= 0
    assert report['return_elapsed_s'] >= 0


def test_return_tolerances_are_configurable_and_reach_the_plan():
    chains = {'left': FakeChain(), 'right': FakeChain()}
    engine = TeleopEngine(
        chains, JOINTS, hardware=True,
        home_positions={side: np.zeros(7) for side in chains},
        settings=Settings(return_arrival_tolerance_rad=.2,
                          return_stall_timeout_s=7., return_final_timeout_s=11.))
    q = np.zeros(len(JOINTS))
    for now in np.linspace(9.76, 10., 13):
        assert engine.update_state(JOINTS, q, now)
    assert engine.update_input(hands(), 10.0)
    assert engine.enable(10.0)[0]
    tick(engine, hands(left_reset=True), 10.02)
    plan = engine.return_plans['left']
    assert plan.arrive_tolerance == pytest.approx(.2)
    assert plan.stall_timeout == pytest.approx(7.)
    assert plan.final_timeout == pytest.approx(11.)
    assert plan.arrive_need == 3 and plan.final_need == 12


def test_hardware_only_measurements_never_count_as_invalid_diagnostics():
    engine, _ = make_engine()
    tick(engine, hands(left_follow=True, left_pose=pose()), 10.02)
    tick(engine, hands(left_follow=True, left_pose=pose(x=.1)), 10.04)
    report = engine.telemetry['left']
    # Diagnostics counts a missing required field as invalid; the measured
    # tracking error is optional evidence and must be complete when present.
    for name in ('measured_joint_error_rad', 'measured_position_error_m',
                 'measured_orientation_error_rad'):
        assert isinstance(report[name], float) and np.isfinite(report[name])


def test_return_telemetry_marks_progress_only_when_the_command_advanced():
    engine, initial = make_engine()
    tick(engine, hands(left_follow=True, left_pose=pose()), 10.02)
    for frame in range(1, 8):
        tick(engine, hands(left_follow=True, left_pose=pose(x=.1)), 10.02 + frame * .02)
    assert np.any(engine.command != initial)
    tick(engine, hands(left_reset=True), 10.2)
    assert set(engine.return_plans) == {'left'}
    reports = []
    for frame in range(1, 30):
        tick(engine, hands(), 10.2 + frame * .02)
        report = engine.telemetry.get('left')
        if report is not None:
            reports.append(report)
    assert reports
    # A home phase that emits a new command counts as progress, and the phase
    # bookkeeping stays consistent across every sample.
    assert any(report['progress'] for report in reports)
    for report in reports:
        assert 1 <= report['return_phase'] <= report['return_phases']
