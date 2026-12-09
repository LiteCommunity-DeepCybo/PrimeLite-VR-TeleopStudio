"""Staged return must use feedback, respect limits, and stop on lost progress."""

import math

from bar_teleop_vr.return_motion import ReturnPlan
import numpy as np
import pytest


LOWER = np.array([-3.14, -1.57, -1.57, -2.35, -1.57, -.69, -.78])
UPPER = np.array([.78, 1.91, 1.57, 0., 1.57, .69, .78])
HOME = np.array([0., -1.5, 0., 0., 0., 0., 0.])
START = np.array([.3, -.5, .2, -.8, .3, .1, -.2])


def plan(**changes):
    return ReturnPlan('left', START, HOME, LOWER, UPPER, 0., **changes)


def test_four_phases_keep_yaw_fixed_until_tucked_and_lower_only_at_side():
    motion = plan()
    _, tuck, out, down, home = motion.waypoints
    assert tuck[2] == START[2] and tuck[3] == pytest.approx(math.radians(-120))
    assert tuck[[0, 1, 4, 5, 6]] == pytest.approx(HOME[[0, 1, 4, 5, 6]])
    assert out[2] == pytest.approx(math.radians(80))
    assert out[3] == tuck[3]
    assert down[2] == out[2] and down[3] == HOME[3]
    assert home == pytest.approx(HOME)
    for waypoint in motion.waypoints:
        assert np.all(waypoint >= LOWER) and np.all(waypoint <= UPPER)


def test_no_side_abduction_uses_original_three_phase_path():
    motion = plan(side_abduct_deg=0)
    assert len(motion.phase_names) == 3
    _, tuck, upright, home = motion.waypoints
    assert tuck[:3] == pytest.approx(START[:3])
    assert tuck[4:] == pytest.approx(HOME[4:])
    assert upright[:3] == pytest.approx(HOME[:3])
    assert upright[3] == tuck[3]
    assert home == pytest.approx(HOME)


def test_ros_mirrored_elbow_uses_original_right_outward_yaw_direction():
    lower, upper = LOWER.copy(), UPPER.copy()
    lower[3], upper[3] = 0., 2.35
    start = START.copy()
    start[3] *= -1
    motion = ReturnPlan('right', start, HOME, lower, upper, 0.)
    assert motion.waypoints[1][3] == pytest.approx(math.radians(120))
    assert motion.waypoints[2][2] == pytest.approx(math.radians(-80))


@pytest.mark.parametrize('joint', [0, 1, 3, 4, 5, 6])
def test_small_non_yaw_correction_still_uses_the_outward_four_stage_route(joint):
    start = HOME.copy()
    start[joint] += -.01 if joint == 3 else .01
    motion = ReturnPlan('left', start, HOME, LOWER, UPPER, 0.)
    assert len(motion.phase_names) == 4
    assert motion.waypoints[1][2] == start[2]
    assert motion.waypoints[2][2] == pytest.approx(math.radians(80))
    assert motion.waypoints[3][3] == HOME[3]


def test_only_yaw_remaining_can_use_the_already_hanging_final_stage():
    start = HOME.copy()
    start[2] = .1
    motion = ReturnPlan('left', start, HOME, LOWER, UPPER, 0.)
    assert motion.phase_names == ('home yaw',)
    np.testing.assert_array_equal(motion.waypoints, [start, HOME])


def test_already_deeply_tucked_arm_does_not_extend_during_first_phase():
    start = START.copy()
    start[3] = -2.3
    motion = ReturnPlan('left', start, HOME, LOWER, UPPER, 0.)
    assert motion.waypoints[1][3] == -2.3


@pytest.mark.parametrize('side_abduct_deg', [0., 80.])
def test_simulation_finishes_with_speed_bounds_and_stable_final_samples(side_abduct_deg):
    motion = plan(side_abduct_deg=side_abduct_deg)
    q = START.copy()
    final_arrival = None
    for tick in range(1, 2001):
        before = q.copy()
        q = motion.step(q, None, None, tick * .02, .02, .8)
        assert np.max(np.abs(q - before)) <= .016 + 1e-12
        assert np.all(q >= LOWER) and np.all(q <= UPPER)
        assert not motion.blocked
        if motion.phase == len(motion.phase_names) - 1 and np.max(np.abs(q - HOME)) < .001:
            if final_arrival is None:
                final_arrival = tick
        if motion.done:
            break
    assert motion.done and final_arrival is not None
    assert tick - final_arrival >= 11
    assert q == pytest.approx(HOME, abs=1e-12)


def test_elapsed_time_cannot_advance_without_measured_arrival():
    motion = plan(stall_timeout=100.)
    q = START.copy()
    for tick in range(1, 151):
        q = motion.step(q, START, np.zeros(7), tick * .02, .02, .8)
    assert motion.phase == 0
    assert not motion.done


def test_stalled_feedback_blocks_and_retreats_toward_measurement_without_jump():
    motion = plan()
    q = START.copy()
    for tick in range(1, 151):
        before = q.copy()
        q = motion.step(q, START, np.zeros(7), tick * .02, .02, .8)
        assert np.max(np.abs(q - before)) <= .016 + 1e-12
        if motion.blocked:
            break
    assert motion.reason == 'stalled feedback'
    assert 1.8 <= tick * .02 <= 1.84
    before_error = np.max(np.abs(before - START))
    assert np.max(np.abs(q - START)) < before_error
    assert not motion.done


def test_phase_timeout_is_stretched_by_speed_and_then_blocks():
    motion = plan(stall_timeout=100.)
    q = motion.step(START, START, np.zeros(7), .02, .02, .1)
    minimum = 1.5 * np.max(np.abs(motion.waypoints[1] - START)) / .1
    assert motion._phase_duration == pytest.approx(minimum)
    q = motion.step(q, START, np.zeros(7), minimum + 2.9, .02, .1)
    assert not motion.blocked
    before = q.copy()
    q = motion.step(q, START, np.zeros(7), minimum + 3.1, .02, .1)
    assert motion.blocked and motion.reason == 'phase timeout'
    assert np.max(np.abs(q - before)) <= .002 + 1e-12


def test_final_arrival_requires_twelve_consecutive_slow_samples():
    home = HOME.copy()
    motion = ReturnPlan('left', home, home, LOWER, UPPER, 0.)
    for tick in range(1, 12):
        motion.step(home, home, np.zeros(7), tick * .02, .02, .8)
        assert not motion.done
    motion.step(home, home, np.ones(7), .24, .02, .8)
    assert not motion.done
    for tick in range(13, 24):
        motion.step(home, home, np.zeros(7), tick * .02, .02, .8)
        assert not motion.done
    motion.step(home, home, np.zeros(7), .48, .02, .8)
    assert motion.done


def test_duplicate_ticks_do_not_count_as_final_arrival_samples():
    motion = ReturnPlan('left', HOME, HOME, LOWER, UPPER, 0.)
    for _ in range(30):
        motion.step(HOME, HOME, np.zeros(7), .02, .02, .8)
    assert not motion.done
    assert motion._final_count == 1


def test_final_timeout_can_block_motion_even_when_position_is_close_but_velocity_high():
    motion = ReturnPlan('left', HOME, HOME, LOWER, UPPER, 0., side_abduct_deg=0)
    motion.step(HOME, HOME, np.zeros(7), .02, .02, .8)
    assert motion.phase == 0 and len(motion.phase_names) == 1
    now = .02 + motion._phase_duration + 5.1
    q = motion.step(HOME, HOME, np.ones(7), now, .02, .8)
    assert motion.blocked and motion.reason == 'final timeout'
    assert q == pytest.approx(HOME)


def test_huge_dt_is_clamped_and_invalid_configuration_or_clock_is_rejected():
    motion = plan()
    q = motion.step(START, START, np.zeros(7), .5, 1., .8)
    assert np.max(np.abs(q - START)) <= .032 + 1e-12
    with pytest.raises(ValueError, match='backward'):
        motion.step(q, q, None, .4, .02, .8)
    with pytest.raises(ValueError, match='seven finite'):
        ReturnPlan('left', [0.] * 6, HOME, LOWER, UPPER, 0.)
    with pytest.raises(ValueError, match='bounds'):
        ReturnPlan('left', START, HOME + 10, LOWER, UPPER, 0.)
    with pytest.raises(ValueError, match='positive'):
        plan(duration=0)


def test_cached_feedback_cannot_count_as_twelve_distinct_stable_samples():
    motion = ReturnPlan('left', HOME, HOME, LOWER, UPPER, 0.)
    for tick in range(1, 31):
        motion.step(HOME, HOME, np.zeros(7), tick * .02, .02, .8, feedback_time=.01)
    assert not motion.done and motion._final_count == 1
    for tick in range(31, 42):
        motion.step(HOME, HOME, np.zeros(7), tick * .02, .02, .8,
                    feedback_time=tick * .02 - .001)
    assert motion.done


def test_missing_velocity_needs_two_fresh_feedback_samples_and_uses_sample_interval():
    motion = ReturnPlan('left', HOME, HOME, LOWER, UPPER, 0.)
    motion.step(HOME, HOME, None, .02, .02, .8, feedback_time=.01)
    assert motion._final_count == 0
    motion.step(HOME, HOME, None, .04, .02, .8, feedback_time=.01)
    assert motion._final_count == 0
    motion.step(HOME, HOME, None, .06, .02, .8, feedback_time=.05)
    assert motion._final_count == 1
    assert motion._feedback_velocity == pytest.approx(np.zeros(7))


def test_measured_arrival_cannot_finish_before_terminal_command_reaches_home():
    start = HOME.copy()
    start[2] += math.radians(.5)
    motion = ReturnPlan('left', start, HOME, LOWER, UPPER, 0.)
    q = start.copy()
    for tick in range(1, 31):
        q = motion.step(q, HOME, np.zeros(7), tick * .02, .02, .05)
        assert not motion.done
    for tick in range(31, 251):
        previous = q.copy()
        q = motion.step(q, HOME, np.zeros(7), tick * .02, .02, .05)
        assert np.max(np.abs(q - previous)) <= .001 + 1e-12
        if motion.done:
            break
    assert motion.done and q == pytest.approx(HOME, abs=1e-9)


def test_each_nonfinal_phase_requires_three_distinct_feedback_samples():
    motion = plan()
    target = motion.waypoints[1].copy()
    for tick in (1, 2):
        motion.step(target, target, np.zeros(7), tick * .02, .02, .8,
                    feedback_time=tick * .02 - .001)
        assert motion.phase == 0
    for tick in (3, 4, 5):
        motion.step(target, target, np.zeros(7), tick * .02, .02, .8, feedback_time=.039)
        assert motion.phase == 0
    motion.step(target, target, np.zeros(7), .12, .02, .8, feedback_time=.119)
    assert motion.phase == 1


def test_nonfinal_arrival_requires_shoulder_within_three_degrees():
    motion = plan(stall_timeout=100.)
    target = motion.waypoints[1].copy()
    measured = target.copy()
    measured[0] += .11
    for tick in range(1, 5):
        motion.step(target, measured, np.zeros(7), tick * .02, .02, .8,
                    feedback_time=tick * .02)
    assert motion.phase == 0 and not motion.done
    measured[0] = target[0] + math.radians(2.9)
    for tick in range(5, 8):
        motion.step(target, measured, np.zeros(7), tick * .02, .02, .8,
                    feedback_time=tick * .02)
    assert motion.phase == 1
