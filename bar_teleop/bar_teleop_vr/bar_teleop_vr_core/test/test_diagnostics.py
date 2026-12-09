"""Diagnostic evidence stays bounded and cannot interfere with control/status."""

import json
from types import SimpleNamespace

from bar_teleop_vr.diagnostics import IKDiagnostics, StatusLogLimiter
from bar_teleop_vr.safety import ARM_JOINTS
import numpy as np
import pytest


NORMAL = 'enabled; hold X/A to follow'
LIMITED = 'enabled; limited: left IK waiting (move hand back or release and reclutch)'


def sample(**changes):
    pose = {'position': [.1, .2, .3], 'orientation_xyzw': [0., 0., 0., 1.]}
    return {
        'attempted': True, 'accepted': True, 'progress': True, 'limited': False,
        'solve_ms': .5, 'position_error_m': .003, 'orientation_error_rad': .02,
        'joint_limit_margin_rad': .1, 'reason': '', 'command_q': [0.] * 7,
        'command_pose': pose, 'desired_pose': pose, 'attempted_pose': pose, **changes}


def decode(summary):
    assert summary.startswith('VR_DIAGNOSTICS ')
    return json.loads(summary.removeprefix('VR_DIAGNOSTICS '))


def test_both_sides_share_one_summary_and_there_is_no_50hz_output():
    collector = IKDiagnostics(10.)
    for frame in range(50):
        collector.record({'left': sample(), 'right': sample(progress=False, limited=True)},
                         tick_ms=1.2)
        assert collector.summary(10. + frame * .02, mode='simulation', status=LIMITED) is None
    result = decode(collector.summary(11., mode='simulation', status=LIMITED))
    assert result['sides']['left']['attempts'] == 50
    assert result['sides']['left']['accepted'] == 50
    assert result['sides']['left']['progress'] == 50
    assert result['sides']['right']['progress'] == 0
    assert result['sides']['right']['limited'] == 50
    assert result['tick_ms'] == {'p95': 1.2, 'max': 1.2}
    assert collector.summary(11.5, mode='simulation', status=NORMAL) is None
    assert collector.summary(12., mode='simulation', status=NORMAL) is None


def test_snapshot_retains_limited_frame_after_recovery_and_is_a_copy():
    collector = IKDiagnostics(0.)
    limited = sample(limited=True, reason='orientation residual', position_error_m=.1)
    collector.record({'left': limited})
    limited['command_q'][0] = 100.
    limited['desired_pose']['position'][0] = 100.
    collector.record({'left': sample(position_error_m=.002, command_q=[.2] * 7)})
    side = decode(collector.summary(1., mode='hardware', status=NORMAL))['sides']['left']
    assert side['last_limited']['command_q'][0] == 0.
    assert side['last_limited']['desired_pose']['position'][0] == .1
    assert side['last_limited']['position_error_m'] == .1
    assert side['last_limited']['limited'] is True
    assert side['latest_sample']['command_q'] == [.2] * 7
    assert side['latest_sample']['position_error_m'] == .002
    assert side['latest_sample']['limited'] is False
    assert side['latest']['position_error_m'] == .002
    assert side['extremes']['position_error_m'] == .1


def test_accepted_motion_without_limits_retains_copied_replay_evidence():
    collector = IKDiagnostics(0.)
    controller = {'position': [.4, .5, .6], 'orientation_xyzw': [0., 0., 0., 1.]}
    hardware = sample(
        command_q=[.2] * 7, measured_q=[.1] * 7, controller_pose=controller,
        controller_origin_pose=controller, robot_origin_pose=controller,
        measured_joint_error_rad=.1, measured_position_error_m=.02,
        measured_orientation_error_rad=.03, measured_worst_joint='right_elbow_pitch',
        attempt_position_error_m=.004, attempt_orientation_error_rad=.025,
        reason='accepted')
    collector.record({'right': hardware})
    hardware['command_q'][0] = 100.
    hardware['measured_q'][0] = 100.
    hardware['desired_pose']['position'][0] = 100.
    controller['position'][0] = 100.
    side = decode(collector.summary(1., mode='hardware', status=NORMAL))['sides']['right']
    snapshot = side['latest_sample']
    assert side['limited'] == 0 and side['last_limited'] is None
    assert snapshot['accepted'] is True and snapshot['limited'] is False
    assert snapshot['reason'] == 'accepted'
    assert snapshot['command_q'] == [.2] * 7
    assert snapshot['measured_q'] == [.1] * 7
    for name in ('command_pose', 'desired_pose', 'attempted_pose'):
        assert snapshot[name]['position'] == [.1, .2, .3]
    for name in ('controller_pose', 'controller_origin_pose', 'robot_origin_pose'):
        assert snapshot[name]['position'] == [.4, .5, .6]
    assert snapshot['measured_worst_joint'] == 'right_elbow_pitch'
    assert snapshot['measured_joint_error_rad'] == .1
    assert snapshot['measured_position_error_m'] == .02
    assert snapshot['measured_orientation_error_rad'] == .03
    assert snapshot['attempt_position_error_m'] == .004
    assert snapshot['attempt_orientation_error_rad'] == .025
    assert snapshot['solve_ms'] == .5


def test_latest_attempt_is_replaced_and_limited_snapshot_resets_between_windows():
    collector = IKDiagnostics(0.)
    collector.record({'left': sample(limited=True, command_q=[.1] * 7)})
    collector.record({'left': sample(command_q=[.2] * 7)})
    first = decode(collector.summary(1., mode='hardware', status=NORMAL))['sides']['left']
    assert first['last_limited']['command_q'] == [.1] * 7
    assert first['latest_sample']['command_q'] == [.2] * 7
    collector.record({'left': sample(accepted=False, command_q=[.3] * 7, reason='waiting')})
    second = decode(collector.summary(2., mode='hardware', status=NORMAL))['sides']['left']
    assert second['last_limited'] is None
    assert second['latest_sample']['command_q'] == [.3] * 7
    assert second['latest_sample']['accepted'] is False
    assert second['latest_sample']['reason'] == 'waiting'


def test_timing_memory_is_bounded_and_percentile_is_deterministic():
    collector = IKDiagnostics(0.)
    for elapsed in range(1000):
        collector.record({'left': sample(solve_ms=elapsed, command_q=[elapsed] * 7)},
                         tick_ms=elapsed)
    assert len(collector.sides['left']['timings']) == len(collector.tick_ms) == 256
    side = decode(collector.summary(1., mode='simulation', status=NORMAL))['sides']['left']
    assert side['attempts'] == 1000
    assert side['solve_ms'] == {'p95': 987., 'max': 999.}
    assert side['latest_sample']['command_q'] == [999.] * 7


def test_early_extremes_survive_deque_rollover_in_a_delayed_summary_window():
    collector = IKDiagnostics(0.)
    collector.record({'left': sample(solve_ms=1000., position_error_m=.5,
                                     joint_limit_margin_rad=.001)}, tick_ms=500.)
    for _ in range(1000):
        collector.record({'left': sample(solve_ms=.1)}, tick_ms=.2)
    result = decode(collector.summary(5., mode='simulation', status=NORMAL))
    side = result['sides']['left']
    assert side['solve_ms'] == {'p95': .1, 'max': 1000.}
    assert result['tick_ms'] == {'p95': .2, 'max': 500.}
    assert side['extremes']['position_error_m'] == .5
    assert side['extremes']['joint_limit_margin_rad'] == .001


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), 'unknown', None, True, 10**400])
def test_invalid_metrics_never_emit_nonfinite_json_or_stale_snapshot(bad):
    collector = IKDiagnostics(0.)
    collector.record({'left': sample()})
    collector.record({'left': sample(limited=True, solve_ms=bad, position_error_m=bad,
                                     command_q=[bad] * 7)})
    result = collector.summary(1., mode='simulation', status=LIMITED)
    side = decode(result)['sides']['left']
    assert side['invalid_fields'] == 2
    assert 'position_error_m' not in side['last_limited']
    assert 'command_q' not in side['last_limited']
    assert 'position_error_m' not in side['latest_sample']
    assert 'command_q' not in side['latest_sample']
    assert 'NaN' not in result and 'Infinity' not in result


def test_optional_replay_fields_are_validated_without_reusing_previous_values():
    collector = IKDiagnostics(0.)
    pose = {'position': [.1, .2, .3], 'orientation_xyzw': [0., 0., 0., 1.]}
    collector.record({'left': sample(measured_q=[.1] * 7, controller_pose=pose,
                                     measured_worst_joint='left_elbow_pitch')})
    collector.record({'left': sample(
        measured_q=[float('nan')] * 7,
        controller_pose={'position': [1., 2.], 'orientation_xyzw': [0., 0., 0., 1.]},
        controller_origin_pose={'position': [1., 2., 3.],
                                'orientation_xyzw': [0., 0., 0., float('inf')]},
        robot_origin_pose={'position': [1., 2., 3.], 'orientation_xyzw': [0., 0., True, 1.]},
        measured_worst_joint='left_elbow_pitch\ninvalid')})
    side = decode(collector.summary(1., mode='hardware', status=NORMAL))['sides']['left']
    for name in ('measured_q', 'controller_pose', 'controller_origin_pose',
                 'robot_origin_pose', 'measured_worst_joint'):
        assert name not in side['latest_sample']
    assert side['invalid_fields'] == 0  # Optional snapshots do not alter metric counters.


@pytest.mark.parametrize('joint', ['', 'x' * 81, 123, None, ['left_elbow_pitch']])
def test_snapshot_text_and_unknown_payloads_are_bounded(joint):
    collector = IKDiagnostics(0.)
    collector.record({'left': sample(reason='x' * 10000, measured_worst_joint=joint,
                                     unknown_payload=list(range(10000)))})
    result = collector.summary(1., mode='hardware', status=NORMAL)
    snapshot = decode(result)['sides']['left']['latest_sample']
    assert len(snapshot['reason']) == 160
    assert 'measured_worst_joint' not in snapshot
    assert 'unknown_payload' not in snapshot
    assert len(result) < 4096


def test_absent_or_not_attempted_side_never_repeats_previous_tick_counts():
    collector = IKDiagnostics(0.)
    collector.record({'left': sample()})
    collector.record({})
    collector.record({'left': sample(attempted=False), 'external': sample()})
    result = decode(collector.summary(1., mode='simulation', status=NORMAL))
    assert result['sides']['left']['attempts'] == 1
    assert 'right' not in result['sides']


def test_enabled_chatter_is_throttled_but_each_distinct_fault_is_immediate():
    limiter = StatusLogLimiter()
    assert limiter.should_log(NORMAL, 0.)
    for frame in range(1, 50):
        assert not limiter.should_log(LIMITED if frame % 2 else NORMAL, frame * .02)
    assert limiter.should_log(LIMITED, 1.)
    assert limiter.should_log('VR source timeout; release and reenable', 1.01)
    assert limiter.should_log('VR input reference frame changed; release and reenable', 1.02)
    assert not limiter.should_log(NORMAL, 1.03)
    assert limiter.should_log(NORMAL, 2.)


def limit_fault(side='right', joint='right_elbow_pitch', value='-4.4', upper='135.0'):
    return (f'{side} feedback outside URDF limits; check calibration: '
            f'{joint}={value} deg [0.0, {upper}]')


def test_same_limit_fault_reading_changes_do_not_spam_but_distinct_faults_log_immediately():
    limiter = StatusLogLimiter()
    assert limiter.should_log(limit_fault(), 0.)
    for number, value in enumerate(('-4.3', '-4.4', '-4.0', '-3.9', '-0.0', '+0.0')):
        assert not limiter.should_log(limit_fault(value=value), (number + 1) * .02)
    assert limiter.should_log(limit_fault(joint='right_wrist_pitch'), .14)
    assert limiter.should_log(limit_fault(side='left', joint='left_elbow_pitch'), .16)
    assert limiter.should_log('joint feedback timeout; release and reenable', .18)
    assert limiter.should_log(limit_fault(), .2)
    assert limiter.should_log(limit_fault(upper='90.0'), .22)


def test_limit_fault_keeps_all_joint_names_and_does_not_normalize_unrelated_errors():
    limiter = StatusLogLimiter()
    two_joints = limit_fault() + ', right_wrist_pitch=90.1 deg [-45.0, 45.0]'
    assert limiter.should_log(two_joints, 0.)
    assert not limiter.should_log(two_joints.replace('90.1 deg', '90.3 deg'), .02)
    assert limiter.should_log(limit_fault(), .04)
    assert limiter.should_log('other error code=1.0', .06)
    assert limiter.should_log('other error code=2.0', .08)


def fake_node(monkeypatch):
    import bar_teleop_vr.vr_teleop as runtime
    from builtin_interfaces.msg import Time

    clock, logs, statuses, previews = [100.], [], [], []
    monkeypatch.setattr(runtime, 'time', SimpleNamespace(monotonic=lambda: clock[0]))
    engine = SimpleNamespace(
        enabled=True, status=NORMAL, names=list(ARM_JOINTS), state=np.zeros(14),
        input_time=100., state_time=100., telemetry={'left': sample()},
        cfg=SimpleNamespace(input_timeout_s=.15, state_timeout_s=.15))
    engine.step = lambda now: engine.state.copy() if engine.enabled else None
    node = SimpleNamespace(
        direct_hardware=False, policy_target_pub=None,
        engine=engine, hardware=False, simulation=True, command_pub=None,
        status_pub=SimpleNamespace(publish=lambda message: statuses.append(message.data)),
        preview_pub=SimpleNamespace(publish=previews.append),
        _follow_base_link='world_root',
        follow_tf_pub=SimpleNamespace(publish=lambda message: None),
        last_status=None, last_status_time=-float('inf'),
        status_log_limiter=StatusLogLimiter(), diagnostics=IKDiagnostics(99.),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)),
        get_logger=lambda: SimpleNamespace(info=logs.append))
    return runtime, node, clock, logs, statuses, previews


def test_node_status_is_immediate_even_when_enabled_info_is_suppressed(monkeypatch):
    runtime, node, clock, logs, statuses, _ = fake_node(monkeypatch)
    runtime.VRTeleop.tick(node)
    clock[0] += .02
    node.engine.status = LIMITED
    runtime.VRTeleop.tick(node)
    assert statuses == [NORMAL, LIMITED]
    assert LIMITED not in logs
    node.engine.enabled = False
    node.engine.status = 'VR source timeout; release and reenable'
    runtime.VRTeleop.tick(node)
    assert statuses[-1] == logs[-1] == node.engine.status


def test_limit_angle_updates_are_all_published_even_when_repeated_log_is_suppressed(monkeypatch):
    runtime, node, clock, logs, statuses, _ = fake_node(monkeypatch)
    node.engine.enabled = False
    node.engine.telemetry = {}
    expected = []
    for frame in range(50):
        clock[0] = 100. + frame * .02
        node.engine.status = limit_fault(value=f'{-4.4 + frame * .01:.2f}')
        expected.append(node.engine.status)
        runtime.VRTeleop.tick(node)
    assert statuses == expected
    assert logs == expected[:1]
    node.engine.status = 'joint feedback timeout; release and reenable'
    runtime.VRTeleop.tick(node)
    assert statuses[-1] == logs[-1] == node.engine.status


@pytest.mark.parametrize('failure', ['record', 'summary', 'logger'])
def test_diagnostic_exception_cannot_prevent_preview_or_fault_status(monkeypatch, failure):
    runtime, node, _, logs, statuses, previews = fake_node(monkeypatch)

    def fail(*args, **kwargs):
        raise OSError('diagnostic-only injected failure')

    if failure == 'logger':
        def log(text):
            if text.startswith('VR_DIAGNOSTICS '):
                fail()
            logs.append(text)
        node.get_logger = lambda: SimpleNamespace(info=log)
    else:
        setattr(node.diagnostics, failure, fail)
    runtime.VRTeleop.tick(node)
    assert previews and statuses[-1] == NORMAL
    node.engine.enabled = False
    node.engine.status = 'joint feedback timeout; release and reenable'
    runtime.VRTeleop.tick(node)
    assert statuses[-1] == logs[-1] == node.engine.status


def test_measured_tracking_error_is_aggregated_only_when_reported():
    collector = IKDiagnostics(10.)
    hardware = sample(measured_joint_error_rad=.04, measured_position_error_m=.012,
                      measured_orientation_error_rad=.05, return_tolerance_rad=.1)
    collector.record({'left': hardware, 'right': sample()}, tick_ms=1.)
    result = decode(collector.summary(11., mode='hardware', status=NORMAL))
    left, right = result['sides']['left'], result['sides']['right']
    assert left['invalid_fields'] == 0
    assert left['latest']['measured_joint_error_rad'] == pytest.approx(.04)
    assert left['latest']['measured_position_error_m'] == pytest.approx(.012)
    assert left['extremes']['measured_joint_error_rad'] == pytest.approx(.04)
    assert left['latest']['return_tolerance_rad'] == pytest.approx(.1)
    # Simulation has no measured hardware state: absent keys are not faults and
    # must not appear in its evidence.
    assert right['invalid_fields'] == 0
    assert 'measured_joint_error_rad' not in right['latest']


def test_measured_worst_case_tracking_error_is_kept_in_the_limited_snapshot():
    collector = IKDiagnostics(10.)
    collector.record({'left': sample(limited=True, reason='progress',
                                     measured_joint_error_rad=.09)}, tick_ms=1.)
    result = decode(collector.summary(11., mode='hardware', status=LIMITED))
    snapshot = result['sides']['left']['last_limited']
    assert snapshot['measured_joint_error_rad'] == pytest.approx(.09)
    assert snapshot['reason'] == 'progress'
