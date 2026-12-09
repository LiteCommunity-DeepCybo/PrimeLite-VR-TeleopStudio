"""The Demo's zero joints are hanging, not the ROS model's all-zero T pose."""

import math

from bar_teleop_ik.kinematics import KinematicChain
from bar_teleop_ik.model import ARM_SUFFIXES
from bar_teleop_vr.postures import DEMO_HOME, demo_to_ros, demo_tracking_posture
import numpy as np
import pytest

from test_device_reference import canonical_urdf


@pytest.mark.parametrize('side, roll', [('left', -80), ('right', 80)])
def test_demo_zero_maps_to_ros_hanging_posture(side, roll):
    source = canonical_urdf().read_text()
    names = [f'{side}_{suffix}' for suffix in ARM_SUFFIXES]
    chain = KinematicChain(source, 'world_root', f'{side}_gripper_tip_middle_link', names)
    home = demo_to_ros(side, np.zeros(7))
    np.testing.assert_array_equal(home, DEMO_HOME[side])
    assert home[1] == math.radians(roll)
    assert np.all(home >= chain.lower)
    assert np.all(home <= chain.upper)
    zero_tip = chain.forward(np.zeros(7))[:3, 3]
    home_tip = chain.forward(home)[:3, 3]
    assert abs(zero_tip[0]) > 0.65 and zero_tip[2] > 0.79
    assert 0.18 < abs(home_tip[0]) < 0.20
    assert 0.23 < home_tip[2] < 0.25
    # Signed axes independently measured from the Demo MJCF at q=0, rotated
    # by Rz(-90deg) into ROS world_root. Only the right elbow is reversed.
    sign = 1 if side == 'left' else -1
    c, s = math.cos(math.radians(10)), math.sin(math.radians(10))
    demo_axes = np.array([
        [c, 0, sign * s], [0, -1, 0], [-sign * s, 0, c], [c, 0, sign * s],
        [-sign * s, 0, c], [c, 0, sign * s], [0, -1, 0],
    ]).T
    if side == 'right':
        demo_axes[:, 3] *= -1
    np.testing.assert_allclose(chain.jacobian(home)[3:], demo_axes, atol=4e-5)


@pytest.mark.parametrize('side, elbow_sign, yaw_sign', [
    ('left', -1, 1), ('right', 1, -1),
])
def test_return_tuck_and_outward_yaw_preserve_demo_physical_signs(
        side, elbow_sign, yaw_sign):
    demo = np.zeros(7)
    demo[2] = yaw_sign * math.radians(80)
    demo[3] = math.radians(-120)
    original = demo.copy()
    ros = demo_to_ros(side, demo)
    assert ros[2] == yaw_sign * math.radians(80)
    assert ros[3] == elbow_sign * math.radians(120)
    np.testing.assert_array_equal(demo, original)
    # Shoulder-roll limit intervals independently show the same 80deg offset.
    old_roll_limits = [-10, 190] if side == 'left' else [-190, 10]
    mapped = np.radians(old_roll_limits) + DEMO_HOME[side][1]
    expected = [-90, 110] if side == 'left' else [-110, 90]
    np.testing.assert_allclose(mapped, np.radians(expected), atol=1e-12)


@pytest.mark.parametrize('side, values', [
    ('unknown', np.zeros(7)), ('left', [0] * 6), ('right', [0] * 8),
    ('left', [0, 0, 0, float('nan'), 0, 0, 0]),
    ('right', [0, 0, 0, 0, 0, 0, float('inf')]),
])
def test_invalid_demo_joint_mapping_rejected(side, values):
    with pytest.raises(ValueError):
        demo_to_ros(side, values)


@pytest.mark.parametrize('device,weights,pitch', [
    ('pico', [0, 0, 1, 0, 0, 0, 0], 0.), ('quest', [1, 1, 1, 0, 0, 0, 0], -.1),
])
@pytest.mark.parametrize('side,roll_sign,elbow_sign', [('left', -1, -1), ('right', 1, 1)])
def test_original_posture_preference_uses_ros_offsets_and_leaves_elbow_free(
        device, weights, pitch, side, roll_sign, elbow_sign):
    reference, actual_weights = demo_tracking_posture(side, device, 15.)
    expected = [pitch, .02 + roll_sign * math.radians(80), math.radians(15),
                elbow_sign * 1.68, 0, 0, 0]
    np.testing.assert_allclose(reference, expected)
    np.testing.assert_array_equal(actual_weights, weights)


@pytest.mark.parametrize('values', [
    ('other', 'pico', 0.), ('left', 'other', 0.), ('right', 'quest', float('nan')),
    ('left', 'pico', 61.),
])
def test_invalid_posture_preferences_are_rejected(values):
    with pytest.raises(ValueError):
        demo_tracking_posture(*values)
