"""Effective ROS modes and Cartesian rates are independent of saved hardware limits."""

import uuid

from bar_teleop_ik.model import canonical_model_path
from bar_teleop_vr.safety import TeleopEngine
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

rclpy = pytest.importorskip('rclpy')
Context = pytest.importorskip('rclpy.context').Context
Parameter = pytest.importorskip('rclpy.parameter').Parameter
VRTeleop = pytest.importorskip('bar_teleop_vr.vr_teleop').VRTeleop
xacro = pytest.importorskip('xacro')


@pytest.fixture
def create_node(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    context = Context()
    rclpy.init(context=context)
    model = canonical_model_path()
    xml = xacro.process_file(str(model), mappings={'emit_ros2_control': 'false'}).toxml()
    nodes = []

    def create(mode, **overrides):
        values = {'mode': mode, 'robot_description': xml, **overrides}
        node = VRTeleop(
            context=context, namespace='/response_' + uuid.uuid4().hex[:8],
            parameter_overrides=[Parameter(key, value=value) for key, value in values.items()])
        nodes.append(node)
        return node

    try:
        yield create
    finally:
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown(context=context)


@pytest.mark.parametrize('mode', ['simulation', 'preview', 'hardware'])
def test_simulation_has_independent_response_and_preserves_return_speed(create_node, mode):
    node = create_node(mode, max_joint_speed=.6, filter_tau_s=.08)
    cfg = node.engine.cfg
    assert cfg.max_joint_speed == (3.1 if mode == 'simulation' else .6)
    assert cfg.filter_tau_s == (.01 if mode == 'simulation' else .08)
    assert cfg.max_return_joint_speed == (3.0 if mode == 'simulation' else 3.0)
    assert cfg.return_acceleration == (4. if mode == 'simulation' else 1.6)
    assert cfg.return_duration_s == (3. if mode == 'simulation' else 5.)
    assert cfg.max_translation_speed == (1.5 if mode == 'simulation' else .5)
    assert cfg.max_rotation_speed == (7. if mode == 'simulation' else 2.5)
    assert (node.command_pub is not None) == (mode == 'hardware')


@pytest.mark.parametrize('mode', ['simulation', 'hardware'])
def test_explicit_simulation_tuning_cannot_raise_hardware_limits(create_node, mode):
    node = create_node(mode, simulation_max_joint_speed=1.7, simulation_filter_tau_s=.025,
                       simulation_max_translation_speed=1.2, simulation_max_rotation_speed=6.,
                       simulation_max_return_joint_speed=1.2, simulation_return_acceleration=3.,
                       simulation_return_duration_s=2.)
    assert node.engine.cfg.max_joint_speed == (1.7 if mode == 'simulation' else .8)
    assert node.engine.cfg.filter_tau_s == (.025 if mode == 'simulation' else .04)
    assert node.engine.cfg.max_translation_speed == (1.2 if mode == 'simulation' else .5)
    assert node.engine.cfg.max_rotation_speed == (6. if mode == 'simulation' else 2.5)
    assert node.engine.cfg.max_return_joint_speed == (1.2 if mode == 'simulation' else 3.0)
    assert node.engine.cfg.return_acceleration == (3. if mode == 'simulation' else 1.6)
    assert node.engine.cfg.return_duration_s == (2. if mode == 'simulation' else 5.)


@pytest.mark.parametrize('device,weights', [
    ('pico', [0, 0, 1, 0, 0, 0, 0]), ('quest', [1, 1, 1, 0, 0, 0, 0]),
])
def test_device_specific_posture_and_swivel_reach_the_engine(create_node, device, weights):
    node = create_node('simulation', device=device, elbow_swivel_left=-15.,
                       elbow_swivel_right=20., ik_posture_weight=.2)
    for side, degrees in (('left', -15.), ('right', 20.)):
        preference = node.engine.posture_preferences[side]
        assert preference['posture_reference'][2] == pytest.approx(np.deg2rad(degrees))
        np.testing.assert_array_equal(preference['posture_joint_weights'], weights)
        assert preference['posture_weight'] == .2
    from std_srvs.srv import Trigger
    assert node.on_reset_simulation(Trigger.Request(), Trigger.Response()).success
    assert node.engine.posture_device == device
    np.testing.assert_array_equal(
        node.engine.posture_preferences['left']['posture_joint_weights'], weights)


@pytest.mark.parametrize('frequency', [30., 50., 100., 200.])
def test_simulation_planning_budget_respects_the_configured_cadence(create_node, frequency):
    node = create_node('simulation', publish_rate_hz=frequency)
    assert node.engine.cfg.return_planning_budget_s == min(.01, .5 / frequency)


@pytest.mark.parametrize('frequency', [30., 50., 100., 200.])
def test_cartesian_step_cap_has_same_physical_rate_across_timer_frequencies(frequency):
    pose = np.eye(4)
    desired = np.eye(4)
    desired[0, 3] = 2.
    desired[:3, :3] = Rotation.from_rotvec([0, 0, 2.]).as_matrix()
    dt = 1. / frequency
    for _ in range(int(frequency)):
        before = pose.copy()
        pose = TeleopEngine._incremental_target(pose, desired, dt)
        assert np.linalg.norm(pose[:3, 3] - before[:3, 3]) <= .5 * dt + 1e-12
        delta = Rotation.from_matrix(pose[:3, :3] @ before[:3, :3].T).magnitude()
        assert delta <= 2.5 * dt + 1e-12
    np.testing.assert_allclose(pose[:3, 3], [.5, 0, 0], atol=1e-12)
    assert Rotation.from_matrix(pose[:3, :3]).magnitude() == pytest.approx(.5)
