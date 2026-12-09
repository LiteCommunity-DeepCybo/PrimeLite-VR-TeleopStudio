"""Exercise the MoveIt solver through real ROS requests, without hardware."""

import importlib.util
from pathlib import Path
import time
import uuid

from bar_teleop_ik.ik_solver import IKSolver
from bar_teleop_ik.model import ARM_SUFFIXES, canonical_model_path
from launch import LaunchContext
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetPositionFK, GetPositionIK
import numpy as np
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from scipy.spatial.transform import Rotation
import xacro


def _model_path():
    return canonical_model_path()


@pytest.fixture
def ros_solver(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    context = Context()
    rclpy.init(context=context)
    namespace = '/ik_test_' + uuid.uuid4().hex[:8]
    xml = xacro.process_file(
        str(_model_path()), mappings={'emit_ros2_control': 'false'}).toxml()
    solver = IKSolver(context=context, namespace=namespace, parameter_overrides=[
        Parameter('robot_description', value=xml),
    ])
    source = Node('ik_client', context=context, namespace=namespace)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(solver)
    executor.add_node(source)
    client = source.create_client(GetPositionIK, 'ik_solver/compute_ik')
    fk_client = source.create_client(GetPositionFK, 'ik_solver/compute_fk')
    assert client.wait_for_service(timeout_sec=2.0), 'IK service was not discovered'

    def call(request):
        selected = fk_client if isinstance(request, GetPositionFK.Request) else client
        future = selected.call_async(request)
        deadline = time.monotonic() + 2.0
        while not future.done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
        assert future.done(), 'IK service did not respond'
        return future.result()

    try:
        yield solver, source, call
    finally:
        source.destroy_client(client)
        source.destroy_client(fk_client)
        executor.remove_node(source)
        executor.remove_node(solver)
        source.destroy_node()
        solver.destroy_node()
        executor.shutdown()
        rclpy.shutdown(context=context)


def _request(solver, source, side='left', *, reverse=False):
    chain = solver.chains[side]
    seed = 0.5 * (chain.lower + chain.upper)
    desired = seed + np.linspace(-0.06, 0.06, len(seed))
    target = chain.forward(desired)
    request = GetPositionIK.Request()
    request.ik_request.group_name = side + '_arm'
    request.ik_request.pose_stamped.header.frame_id = solver.base_link
    request.ik_request.pose_stamped.header.stamp = source.get_clock().now().to_msg()
    request.ik_request.pose_stamped.pose.position.x = float(target[0, 3])
    request.ik_request.pose_stamped.pose.position.y = float(target[1, 3])
    request.ik_request.pose_stamped.pose.position.z = float(target[2, 3])
    quat = Rotation.from_matrix(target[:3, :3]).as_quat()
    request.ik_request.pose_stamped.pose.orientation.x = float(quat[0])
    request.ik_request.pose_stamped.pose.orientation.y = float(quat[1])
    request.ik_request.pose_stamped.pose.orientation.z = float(quat[2])
    request.ik_request.pose_stamped.pose.orientation.w = float(quat[3])
    joint_state = request.ik_request.robot_state.joint_state
    joint_state.name = list(chain.joint_names)
    joint_state.position = seed.tolist()
    if reverse:
        joint_state.name = joint_state.name[::-1]
        joint_state.position = joint_state.position[::-1]
    return request, target


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('reverse', [False, True])
def test_service_solves_both_arms_and_reorders_seed(ros_solver, side, reverse):
    solver, source, call = ros_solver
    request, target = _request(solver, source, side, reverse=reverse)
    result = call(request)
    assert result.error_code.val == MoveItErrorCodes.SUCCESS, result.error_code.message
    assert result.solution.joint_state.name == [f'{side}_{suffix}' for suffix in ARM_SUFFIXES]
    assert result.solution.joint_state.header.frame_id == solver.base_link
    assert result.solution.joint_state.header.stamp == request.ik_request.pose_stamped.header.stamp
    q = np.array(result.solution.joint_state.position)
    chain = solver.chains[side]
    assert np.all(q >= chain.lower) and np.all(q <= chain.upper)
    actual = chain.forward(q)
    assert np.linalg.norm(actual[:3, 3] - target[:3, 3]) < 0.002
    assert Rotation.from_matrix(target[:3, :3] @ actual[:3, :3].T).magnitude() < 0.02


@pytest.mark.parametrize('defect', [
    'arm', 'frame', 'quaternion', 'zero_quaternion', 'missing', 'duplicate',
    'extra', 'length', 'nan_seed', 'lower_limit', 'upper_limit', 'nan_target',
])
def test_service_rejects_invalid_request_with_empty_solution(ros_solver, defect):
    solver, source, call = ros_solver
    request, _ = _request(solver, source)
    joint_state = request.ik_request.robot_state.joint_state
    if defect == 'arm':
        request.ik_request.group_name = 'both'
    elif defect == 'frame':
        request.ik_request.pose_stamped.header.frame_id = 'unconfigured_frame'
    elif defect in ('quaternion', 'zero_quaternion'):
        request.ik_request.pose_stamped.pose.orientation.x = 0.0
        request.ik_request.pose_stamped.pose.orientation.y = 0.0
        request.ik_request.pose_stamped.pose.orientation.z = 0.0
        request.ik_request.pose_stamped.pose.orientation.w = 2.0 if defect == 'quaternion' else 0.0
    elif defect == 'missing':
        joint_state.name.pop()
        joint_state.position.pop()
    elif defect == 'duplicate':
        joint_state.name[-1] = joint_state.name[0]
    elif defect == 'extra':
        joint_state.name.append('unknown_joint')
        joint_state.position.append(0.02)
    elif defect == 'length':
        joint_state.position.pop()
    elif defect == 'nan_seed':
        joint_state.position[0] = float('nan')
    elif defect == 'lower_limit':
        joint_state.position[0] = float(solver.chains['left'].lower[0] - 0.001)
    elif defect == 'upper_limit':
        joint_state.position[0] = float(solver.chains['left'].upper[0] + 0.001)
    elif defect == 'nan_target':
        request.ik_request.pose_stamped.pose.position.x = float('nan')
    result = call(request)
    assert result.error_code.val != MoveItErrorCodes.SUCCESS
    assert not result.solution.joint_state.name
    assert not result.solution.joint_state.position


@pytest.mark.parametrize('side', ['left', 'right'])
def test_unreachable_target_has_no_usable_solution(ros_solver, side):
    solver, source, call = ros_solver
    request, _ = _request(solver, source, side)
    request.ik_request.pose_stamped.pose.position.x = 100.0
    result = call(request)
    assert result.error_code.val != MoveItErrorCodes.SUCCESS
    assert not result.solution.joint_state.name
    assert not result.solution.joint_state.position
    assert result.error_code.val == MoveItErrorCodes.NO_IK_SOLUTION


def test_service_has_no_hardware_publishers_or_feedback_subscriptions(ros_solver):
    solver, _, _ = ros_solver
    publishers = solver.get_publisher_names_and_types_by_node(
        solver.get_name(), solver.get_namespace())
    subscriptions = solver.get_subscriber_names_and_types_by_node(
        solver.get_name(), solver.get_namespace())
    hardware_types = {
        'bar_msgs/msg/MITCommand', 'sensor_msgs/msg/JointState', 'bar_msgs/msg/VRState'}
    assert not any(hardware_types.intersection(types) for _, types in publishers)
    assert not any(hardware_types.intersection(types) for _, types in subscriptions)
    assert solver.resolve_service_name('~/compute_ik').endswith('/ik_solver/compute_ik')
    assert solver.resolve_service_name('~/compute_fk').endswith('/ik_solver/compute_fk')


@pytest.mark.parametrize('defect,code', [
    ('collision', MoveItErrorCodes.COLLISION_CHECKING_UNAVAILABLE),
    ('constraint', MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS),
    ('multi_tip', MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS),
    ('tip', MoveItErrorCodes.INVALID_LINK_NAME),
    ('timeout', MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS),
    ('diff', MoveItErrorCodes.INVALID_ROBOT_STATE),
    ('multi_dof', MoveItErrorCodes.INVALID_ROBOT_STATE),
])
def test_unsupported_moveit_semantics_are_explicitly_rejected(ros_solver, defect, code):
    solver, source, call = ros_solver
    request, _ = _request(solver, source)
    ik = request.ik_request
    if defect == 'collision':
        ik.avoid_collisions = True
    elif defect == 'constraint':
        from moveit_msgs.msg import JointConstraint
        ik.constraints.joint_constraints = [JointConstraint()]
    elif defect == 'multi_tip':
        ik.ik_link_names = [solver.chains['left'].tip_link]
    elif defect == 'tip':
        ik.ik_link_name = 'unknown_tip'
    elif defect == 'timeout':
        ik.timeout.sec = 1
    elif defect == 'diff':
        ik.robot_state.is_diff = True
    elif defect == 'multi_dof':
        ik.robot_state.multi_dof_joint_state.joint_names = ['floating']
    response = call(request)
    assert response.error_code.val == code, response.error_code.message
    assert not response.solution.joint_state.name


def test_standard_fk_to_ik_roundtrip_and_full_state_preservation(ros_solver):
    solver, source, call = ros_solver
    request = GetPositionFK.Request()
    request.header.frame_id = solver.base_link
    request.header.stamp = source.get_clock().now().to_msg()
    original = {}
    for chain in solver.chains.values():
        request.fk_link_names.append(chain.tip_link)
        q = (chain.lower + chain.upper) / 2
        original.update(zip(chain.joint_names, q))
    original.update(left_gripper=0.02, right_gripper=0.03)
    request.robot_state.joint_state.name = list(original)[::-1]
    request.robot_state.joint_state.position = list(map(float, original.values()))[::-1]
    fk = call(request)
    assert fk.error_code.val == MoveItErrorCodes.SUCCESS, fk.error_code.message
    assert fk.fk_link_names == request.fk_link_names
    assert len(fk.pose_stamped) == 2
    for side, pose in zip(('left', 'right'), fk.pose_stamped):
        ik = GetPositionIK.Request()
        ik.ik_request.group_name = side + '_arm'
        ik.ik_request.pose_stamped = pose
        ik.ik_request.robot_state = request.robot_state
        result = call(ik)
        assert result.error_code.val == MoveItErrorCodes.SUCCESS, result.error_code.message
        state = result.solution.joint_state
        assert len(state.name) == 16
        np.testing.assert_allclose(state.position, [original[name] for name in state.name])


@pytest.mark.parametrize('defect', ['frame', 'tip', 'missing_right'])
def test_fk_errors_do_not_return_partial_poses(ros_solver, defect):
    solver, source, call = ros_solver
    ik, _ = _request(solver, source)
    request = GetPositionFK.Request()
    request.header = ik.ik_request.pose_stamped.header
    request.robot_state = ik.ik_request.robot_state
    request.fk_link_names = [solver.chains['left'].tip_link]
    if defect == 'frame':
        request.header.frame_id = 'wrong_frame'
    elif defect == 'tip':
        request.fk_link_names.append('wrong_tip')
    else:
        request.fk_link_names.append(solver.chains['right'].tip_link)
    response = call(request)
    assert response.error_code.val != MoveItErrorCodes.SUCCESS
    assert not response.pose_stamped
    assert not response.fk_link_names


def test_standalone_launch_uses_same_model_and_configured_frames(monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    path = Path(__file__).resolve().parents[1] / 'launch/ik.launch.py'
    spec = importlib.util.spec_from_file_location('standalone_ik_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'Node', lambda **kwargs: kwargs)
    context = LaunchContext()
    context.launch_configurations.update({
        'model': str(_model_path()), 'namespace': 'planning', 'robot_mode': 'arms',
        'base_link': 'world_root', 'left_tip': 'left_gripper_tip_middle_link',
        'right_tip': 'right_gripper_tip_middle_link',
    })
    actions = module._launch(context)
    assert len(actions) == 1
    node = actions[0]
    assert node['package'] == 'bar_teleop_ik'
    assert node['executable'] == 'ik_solver'
    assert node['namespace'] == 'planning'
    params = node['parameters'][0]
    assert params['base_link'] == 'world_root'
    assert params['left_tip'] == 'left_gripper_tip_middle_link'
    assert params['right_tip'] == 'right_gripper_tip_middle_link'
    assert params['use_sim_time'] is False
    assert '<ros2_control' not in params['robot_description'].evaluate(context)
