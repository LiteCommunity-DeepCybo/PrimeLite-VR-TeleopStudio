"""Simulation response and boundary recovery with real MoveIt Cartesian tracking.

Goals are free Cartesian translations/rotations of a preview anchor, rather
than poses generated from a known joint trajectory. These are kinematic checks;
they do not assert that motor hardware supports the faster simulation speeds.
"""

from bar_teleop_ik.kinematics import KinematicChain
from bar_teleop_ik.model import ARM_JOINTS, ARM_SUFFIXES
from bar_teleop_vr.safety import Hand, Settings, TeleopEngine
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from test_device_reference import canonical_urdf


DT = .02
PREVIEW = np.array([.3, -1., 0., -1.7, -.7, 0., .3,
                    .3, 1., 0., 1.7, .7, 0., -.3])


@pytest.fixture(scope='module')
def real_chains():
    xml = canonical_urdf().read_text()
    return {
        side: KinematicChain(xml, 'world_root', f'{side}_gripper_tip_middle_link',
                             [f'{side}_{suffix}' for suffix in ARM_SUFFIXES])
        for side in ('left', 'right')
    }


def error(target, actual):
    return (np.linalg.norm(target[:3, 3] - actual[:3, 3]),
            Rotation.from_matrix(target[:3, :3] @ actual[:3, :3].T).magnitude())


def run_trajectory(chains, translation, rotvec, *, responsive, return_to_anchor, device=None):
    settings = Settings(max_joint_speed=3. if responsive else .8,
                        filter_tau_s=.01 if responsive else .04,
                        max_translation_speed=1. if responsive else .5,
                        max_rotation_speed=5. if responsive else 2.5)
    engine = TeleopEngine(chains, ARM_JOINTS, hardware=False, settings=settings,
                          posture_device=device)
    released = {side: Hand(np.eye(4), True) for side in chains}
    assert engine.update_state(ARM_JOINTS, PREVIEW, 10.)
    assert engine.update_input(released, 10.)
    assert engine.enable(10.)[0]
    following = {side: Hand(np.eye(4), True, True) for side in chains}
    assert engine.update_input(following, 10.02)
    previous = engine.step(10.02)
    anchors = dict(engine.anchors)
    origins = {side: chains[side].forward(PREVIEW[engine.indices[side]]) for side in chains}
    first_arrival = {side: None for side in chains}
    arrived_frames = {side: 0 for side in chains}
    peak_errors = {side: 0. for side in chains}
    settled_elbows = []
    # The 7.6 s stationary return explicitly distinguishes slow recovery from
    # a joint-limit local trap observed with 2.4 rad/s and a 0.01 s filter.
    total = 10.2 if return_to_anchor else 2.3
    for frame in range(round(total / DT)):
        t = (frame + 1) * DT
        if t <= .3:
            fraction = t / .3
        elif not return_to_anchor or t <= 2.3:
            fraction = 1.
        elif t <= 2.6:
            fraction = (2.6 - t) / .3
        else:
            fraction = 0.
        controller = np.eye(4)
        controller[:3, 3] = np.asarray(translation) * fraction
        controller[:3, :3] = Rotation.from_rotvec(np.asarray(rotvec) * fraction).as_matrix()
        now = 10.04 + frame * DT
        assert engine.update_state(ARM_JOINTS, previous, now)
        assert engine.update_input({side: Hand(controller.copy(), True, True)
                                    for side in chains}, now)
        command = engine.step(now)
        assert command is not None and engine.enabled
        assert np.isfinite(command).all()
        assert np.max(np.abs(command - previous)) <= settings.max_joint_speed * DT + 1e-12
        for side, chain in chains.items():
            idx = engine.indices[side]
            assert engine.holding[side] and not engine.need_release[side]
            assert engine.anchors[side] is anchors[side]
            assert np.all(command[idx] >= chain.lower)
            assert np.all(command[idx] <= chain.upper)
            target = origins[side].copy()
            target[:3, 3] += controller[:3, 3]
            target[:3, :3] = controller[:3, :3] @ target[:3, :3]
            pe, oe = error(target, chain.forward(command[idx]))
            peak_errors[side] = max(peak_errors[side], pe)
            if .3 < t <= 2.3:
                arrived_frames[side] = arrived_frames[side] + 1 if pe <= .005 and oe <= .05 else 0
                if arrived_frames[side] == 5 and first_arrival[side] is None:
                    first_arrival[side] = t - 4 * DT
        previous = command
        if not return_to_anchor and t > 1.8:
            settled_elbows.append(command[[3, 10]])
    if responsive and not return_to_anchor:
        assert np.max(np.ptp(settled_elbows, axis=0)) < .002  # No sustained elbow chatter.
    return engine, origins, first_arrival, peak_errors


@pytest.mark.parametrize('translation, rotvec', [
    ([0, -.35, .15], [.8, 0, .5]),
    ([0, -.30, 0], [0, 0, 0]),
    ([0, 0, .30], [0, .8, 0]),
], ids=['large_forward_up_and_wrist', 'large_forward', 'large_up_and_wrist'])
@pytest.mark.parametrize('device', ['pico', 'quest'])
def test_simulation_boundary_hold_and_return_without_reclutch(
        real_chains, translation, rotvec, device):
    engine, origins, _, peak_errors = run_trajectory(
        real_chains, translation, rotvec, responsive=True, return_to_anchor=True, device=device)
    assert max(peak_errors.values()) > .03  # Exercise lag, rather than a trivial small move.
    for side, chain in real_chains.items():
        actual = chain.forward(engine.command[engine.indices[side]])
        pe, oe = error(origins[side], actual)
        assert pe < .01 and oe < .05, (side, pe, oe, engine.status)


@pytest.mark.parametrize('translation, rotvec', [
    ([0, -.15, 0], [0, 0, 0]),
    ([0, 0, .15], [0, 0, 0]),
    ([0, -.10, .08], [.4, 0, .3]),
], ids=['forward_15cm', 'up_15cm', 'forward_up_and_wrist'])
@pytest.mark.parametrize('device', ['pico', 'quest'])
def test_responsive_simulation_reaches_free_goal_at_least_40_percent_sooner(
        real_chains, translation, rotvec, device):
    _, _, baseline, _ = run_trajectory(
        real_chains, translation, rotvec, responsive=False, return_to_anchor=False)
    _, _, responsive, _ = run_trajectory(
        real_chains, translation, rotvec, responsive=True, return_to_anchor=False, device=device)
    for side in real_chains:
        assert baseline[side] is not None and responsive[side] is not None
        assert responsive[side] <= .6 * baseline[side], (side, baseline, responsive)
