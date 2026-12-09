"""Simulation release timing and explicit fault latches need no ROS or device."""

from bar_teleop_vr.recovery import RECOVERABLE_STOPS, SimulationRecovery, StopKind
from bar_teleop_vr.safety import ARM_JOINTS, TeleopEngine
import pytest


def observe(gate, now, **changes):
    values = {'now': now, 'source_time': now, 'stop_kind': StopKind.SOURCE_TIMEOUT,
              'stop_generation': 1, 'tracked': True, 'released': True}
    return gate.observe(**(values | changes))


def test_release_needs_continuous_fresh_observations_for_point_three_seconds():
    gate = SimulationRecovery(.15)
    for frame in range(6):
        assert not observe(gate, 10. + .05 * frame)
    assert observe(gate, 10.3)


@pytest.mark.parametrize('interruption', [
    {'tracked': False}, {'released': False}, {'source_time': 9.},
    {'source_time': 10.1}, {'stop_generation': 2}, {'stop_kind': StopKind.FAULT},
])
def test_interrupted_or_replayed_observations_cannot_accumulate_release_time(interruption):
    gate = SimulationRecovery(.15)
    for now in (10., 10.1, 10.2):
        assert not observe(gate, now)
    assert not observe(gate, 10.25, **interruption)
    for now in (10.3, 10.4, 10.5):
        assert not observe(gate, now)
    assert observe(gate, 10.6)


def test_three_second_source_gap_and_same_time_callbacks_restart_the_interval():
    gate = SimulationRecovery(.15)
    assert not observe(gate, 10.)
    assert not observe(gate, 10.1)
    assert not observe(gate, 13.1)
    assert not observe(gate, 13.1)
    assert not observe(gate, 13.2)
    assert not observe(gate, 13.3)
    assert observe(gate, 13.4)


@pytest.mark.parametrize('kind', [StopKind.MANUAL, StopKind.STARTUP, StopKind.FAULT, None])
def test_recovery_gate_never_accepts_unclassified_or_manual_stops(kind):
    gate = SimulationRecovery(.15)
    for frame in range(20):
        assert not observe(gate, 10. + .05 * frame, stop_kind=kind)


@pytest.mark.parametrize('locked', [StopKind.MANUAL, StopKind.FAULT])
@pytest.mark.parametrize('later', RECOVERABLE_STOPS)
def test_device_reconnect_cannot_clear_a_manual_or_fault_latch(locked, later):
    chains = {side: object() for side in ('left', 'right')}
    engine = TeleopEngine(chains, ARM_JOINTS)
    engine.disable('keep this reason', stop_kind=locked)
    generation = engine.stop_generation
    engine.disable('ordinary reconnect', stop_kind=later)
    assert engine.stop_kind == locked
    assert engine.status == 'keep this reason'
    assert engine.stop_generation == generation


def test_successive_recoverable_faults_start_distinct_release_intervals():
    chains = {side: object() for side in ('left', 'right')}
    engine = TeleopEngine(chains, ARM_JOINTS)
    engine.disable('timeout', stop_kind=StopKind.SOURCE_TIMEOUT)
    previous = engine.stop_generation
    engine.disable('new epoch', stop_kind=StopKind.REFERENCE_CHANGED)
    assert engine.stop_generation == previous + 1
    assert engine.stop_kind == StopKind.REFERENCE_CHANGED
