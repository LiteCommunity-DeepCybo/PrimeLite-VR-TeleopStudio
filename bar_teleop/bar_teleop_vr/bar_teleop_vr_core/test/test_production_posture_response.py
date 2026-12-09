"""Actual device posture presets with the faster simulation response settings."""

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
def chains():
    xml = canonical_urdf().read_text()
    return {
        side: KinematicChain(xml, 'world_root', f'{side}_gripper_tip_middle_link',
                             [f'{side}_{suffix}' for suffix in ARM_SUFFIXES])
        for side in ('left', 'right')
    }


def run(chains, device, translation, rotation, *, periodic=False, faster=True):
    speed, linear, angular = (3., 1., 5.) if faster else (2., .5, 2.5)
    engine = TeleopEngine(
        chains, ARM_JOINTS, hardware=False, posture_device=device,
        settings=Settings(max_joint_speed=speed, max_translation_speed=linear,
                          max_rotation_speed=angular, filter_tau_s=.01))
    assert engine.update_state(ARM_JOINTS, PREVIEW, 10.)
    assert engine.update_input({side: Hand(np.eye(4), True) for side in chains}, 10.)
    assert engine.enable(10.)[0]
    assert engine.update_input({side: Hand(np.eye(4), True, True) for side in chains}, 10.02)
    previous = engine.step(10.02)
    origins = {side: chain.forward(PREVIEW[engine.indices[side]])
               for side, chain in chains.items()}
    records = {side: [] for side in chains}
    for frame in range(300 if periodic else 510):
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
        controller = np.eye(4)
        controller[:3, 3] = np.asarray(translation) * fraction
        controller[:3, :3] = Rotation.from_rotvec(np.asarray(rotation) * fraction).as_matrix()
        now = 10.04 + frame * DT
        assert engine.update_state(ARM_JOINTS, previous, now)
        assert engine.update_input({side: Hand(controller.copy(), True, True)
                                    for side in chains}, now)
        command = engine.step(now)
        assert command is not None and engine.enabled
        assert np.max(np.abs(command - previous)) <= speed * DT + 1e-12
        for side, chain in chains.items():
            idx = engine.indices[side]
            assert engine.holding[side] and not engine.need_release[side]
            assert np.all(command[idx] >= chain.lower) and np.all(command[idx] <= chain.upper)
            actual = chain.forward(command[idx])
            target = origins[side].copy()
            target[:3, 3] += controller[:3, 3]
            target[:3, :3] = controller[:3, :3] @ target[:3, :3]
            records[side].append({
                'time': t, 'phase': phase, 'q': command[idx].copy(),
                'elbow_step': command[idx[3]] - previous[idx[3]],
                'pe': np.linalg.norm(target[:3, 3] - actual[:3, 3]),
                'oe': Rotation.from_matrix(target[:3, :3] @ actual[:3, :3].T).magnitude(),
            })
        previous = command
    return origins, records


@pytest.mark.parametrize('device', ['pico', 'quest'])
@pytest.mark.parametrize('translation, rotation', [
    ([0, -.30, 0], [0, 0, 0]),
    ([0, -.35, .15], [.8, 0, .5]),
    ([0, 0, .30], [0, .8, 0]),
], ids=['forward30cm', 'forward_up_wrist', 'up30cm_wrist'])
def test_production_posture_boundary_return_remains_bounded_and_stable(
        chains, device, translation, rotation):
    origins, records = run(chains, device, translation, rotation)
    for side, chain in chains.items():
        # Separate the initial physical settling transient from persistent
        # alternating elbow motion. Ignore sub-0.002rad numerical corrections.
        hold_steps = np.array([row['elbow_step'] for row in records[side]
                               if row['phase'] == 'hold' and row['time'] >= 1.3])
        assert np.count_nonzero(hold_steps[1:] * hold_steps[:-1] < -.002 ** 2) <= 1
        actual = chain.forward(records[side][-1]['q'])
        assert np.linalg.norm(actual[:3, 3] - origins[side][:3, 3]) < .005
        assert Rotation.from_matrix(actual[:3, :3] @ origins[side][:3, :3].T).magnitude() < .02


@pytest.mark.parametrize('device', ['pico', 'quest'])
def test_production_posture_fast_response_improves_without_raising_hardware_limits(chains, device):
    _, baseline = run(chains, None, [0, -.06, .04], [.2, 0, .25],
                      periodic=True, faster=False)
    _, responsive = run(chains, device, [0, -.06, .04], [.2, 0, .25], periodic=True)
    for side in chains:
        errors = []
        for records in (baseline, responsive):
            steady = [row for row in records[side] if row['time'] >= 2.]
            errors.append(np.sqrt(np.mean([row['pe'] ** 2 for row in steady])))
        assert errors[1] < .5 * errors[0], (side, errors)
        assert errors[1] < .003
