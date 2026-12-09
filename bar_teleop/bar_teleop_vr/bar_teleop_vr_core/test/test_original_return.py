"""The staged return is the original routine: time-based stages, measured gates.

Reference: Lite-teleop ``pico4ultra-v3``, ``src/teleop.py``
(``_build_return_waypoints``, ``_return_targets_for_side``, ``_return_traj_at``).
Nothing here certifies the swept volume; the route itself is what keeps the arm
to the side of the robot.
"""

import math

from bar_teleop_vr.original_return import OriginalReturnPlan
import numpy as np
import pytest


LOWER = np.full(7, -2.5)
UPPER = np.full(7, 2.5)
HOME = np.zeros(7)
START = np.array([.4, 0., .2, -.6, 0., 0., 0.])
STILL = np.zeros(7)


def plan(start=None, **changes):
    return OriginalReturnPlan(
        'left', START if start is None else start, HOME, LOWER, UPPER, 0.,
        **changes)


def run(plan_, measured, ticks, *, dt=.02, speed=math.pi, start=0.0):
    command = START.copy()
    now = start
    for index in range(ticks):
        now = start + (index + 1) * dt
        command = plan_.step(command, measured, np.zeros(7), now, dt, speed)
        if plan_.done or plan_.blocked:
            break
    return command, now


def test_route_is_the_original_four_stage_outward_route():
    motion = plan()
    assert motion.waypoints[0].tolist() == START.tolist()
    assert motion.phase_names == (
        'tuck and home shoulder', 'yaw outward', 'lower elbow', 'home yaw')
    assert motion.fractions == pytest.approx((0.22, 0.22, 0.34, 0.22))
    assert [round(seconds, 6) for seconds in motion.durations] == pytest.approx(
        [1.1, 1.1, 1.7, 1.1])
    # The yaw stage moves the shoulder yaw outward for this side only.
    _, tucked, outside, lowered, home = motion.waypoints
    assert outside[2] > START[2]
    assert tucked[2] == pytest.approx(START[2])
    assert lowered[3] == pytest.approx(home[3])


def test_each_stage_is_one_smoothstep_over_its_own_share_of_the_duration():
    motion = plan()
    # Halfway through stage 0 the smoothstep is exactly half way, and the
    # command only follows the trajectory once the gate has been satisfied.
    middle = motion._command_at(0, motion.durations[0] / 2)
    expected = motion.waypoints[0] + 0.5 * (motion.waypoints[1] - motion.waypoints[0])
    np.testing.assert_allclose(middle, expected)
    np.testing.assert_allclose(motion._command_at(0, motion.durations[0]),
                               motion.waypoints[1])
    np.testing.assert_allclose(motion._command_at(0, 1e9), motion.waypoints[1])
    # Past the last stage the command holds the final waypoint.
    np.testing.assert_allclose(motion._command_at(len(motion.phase_names), 0.),
                               motion.waypoints[-1])


def test_an_already_still_arm_advances_a_stage_after_three_measured_frames():
    motion = plan()
    for frame in range(2):
        run(motion, motion.waypoints[1], 1, start=frame * .02)
        assert motion.phase == 0
    run(motion, motion.waypoints[1], 1, start=.04)
    assert motion.phase == 1


def test_a_stage_does_not_advance_on_position_alone_without_velocity_evidence():
    motion = plan()
    for frame in range(10):
        now = frame * .02
        command = motion.step(START, motion.waypoints[1], None, now, .02, math.pi)
        assert command is not None
    assert motion.phase == 0 and not motion.done


def test_a_stage_slower_than_its_velocity_band_never_advances():
    motion = plan()
    fast = np.full(7, math.radians(30.0))  # far above the 5 deg/s stage band
    for frame in range(400):
        now = frame * .02
        motion.step(START, motion.waypoints[1], fast, now, .02, math.pi)
        if motion.blocked:
            break
    assert motion.blocked and not motion.done
    assert 'no progress' in motion.reason or 'timeout' in motion.reason
    assert 'deg' in motion.reason


def test_the_last_stage_needs_a_longer_settle_than_a_middle_stage():
    motion = plan()
    now = 0.0
    for frame in range(600):
        now = frame * .02
        target = motion.waypoints[min(motion.phase + 1, len(motion.waypoints) - 1)]
        motion.step(START, target, STILL, now, .02, math.pi)
        if motion.phase >= len(motion.phase_names):
            break
    assert motion.phase == len(motion.phase_names) and not motion.done
    for frame in range(11):
        motion.step(HOME, HOME, STILL, now + (frame + 1) * .02, .02, math.pi)
        assert not motion.done
    motion.step(HOME, HOME, STILL, now + .24, .02, math.pi)
    assert motion.done and motion.status == 'home complete'


def test_a_stage_error_outside_the_band_times_out_with_the_measured_value():
    motion = plan(phase_timeout=1.0)
    far = motion.waypoints[1] + math.radians(40.0)
    for frame in range(200):
        now = frame * .02
        motion.step(START, far, STILL, now, .02, math.pi)
        if motion.blocked:
            break
    assert motion.blocked and not motion.done
    assert motion.phase == 0
    # The operator can size the remaining error from the log line.
    assert '40.0 deg' in motion.reason
    assert '8.0 deg' in motion.reason


def test_the_command_speed_bound_is_applied_to_the_trajectory():
    motion = plan()
    command = START.copy()
    for frame in range(60):
        now = frame * .02
        command = motion.step(command, motion.waypoints[1], STILL, now, .02, .2)
        assert np.max(np.abs(command - START)) <= .2 * .02 * (frame + 1) + 1e-12


def test_missing_feedback_stops_the_return_instead_of_trusting_the_command():
    motion = plan()
    for frame in range(200):
        motion.step(START, None, None, frame * .02, .02, math.pi)
        if motion.blocked:
            break
    assert motion.blocked and motion.reason == 'missing measured feedback'


def test_an_out_of_bounds_measurement_is_evidence_not_an_error():
    motion = plan()
    measured = motion.waypoints[1].copy()
    measured[3] = UPPER[3] + .02
    motion.step(START, measured, STILL, .02, .02, math.pi)
    assert not motion.blocked
    assert motion._measured[3] == pytest.approx(UPPER[3] + .02)


def test_rejected_arguments_are_reported_instead_of_starting_a_bad_route():
    with pytest.raises(ValueError):
        plan('left')
    with pytest.raises(ValueError):
        OriginalReturnPlan('middle', START, HOME, LOWER, UPPER, 0.)
    with pytest.raises(ValueError):
        plan(arrive_need=0)
    with pytest.raises(ValueError):
        plan(final_tolerance=-1.)


def test_the_original_defaults_are_the_ones_the_program_shipped_with():
    motion = plan()
    assert motion.arrive_tolerance == pytest.approx(math.radians(8.0))
    assert motion.arrive_velocity_tolerance == pytest.approx(math.radians(5.0))
    assert motion.final_tolerance == pytest.approx(math.radians(3.0))
    assert motion.final_velocity_tolerance == pytest.approx(math.radians(1.5))
    assert motion.arrive_need == 3 and motion.final_need == 12
    assert motion.phase_timeout == pytest.approx(3.0)
    assert motion.final_timeout == pytest.approx(5.0)
    assert motion.stall_grace == pytest.approx(0.8)
    assert motion.stall_timeout == pytest.approx(1.0)
    assert motion.progress_epsilon == pytest.approx(math.radians(1.0))
