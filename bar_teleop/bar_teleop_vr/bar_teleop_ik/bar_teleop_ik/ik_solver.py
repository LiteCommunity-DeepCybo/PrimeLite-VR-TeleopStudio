"""Stateless MoveIt IK/FK services sharing the VR loop's native solver.

Only configured arm tips and base-frame poses are supported. Requests asking
for collision checking, constraints or scene state are rejected explicitly.
This node owns no hardware publishers, controllers or trajectory execution.
"""

from bar_teleop_ik.kinematics import KinematicChain
from bar_teleop_ik.model import ARM_SUFFIXES, JOINTS, SIDES
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetPositionFK, GetPositionIK
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from scipy.spatial.transform import Rotation


class RequestError(ValueError):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def _reject(condition, code, message):
    if condition:
        raise RequestError(code, message)


class IKSolver(Node):
    def __init__(self, **node_options):
        super().__init__('ik_solver', **node_options)
        readonly = ParameterDescriptor(read_only=True)

        def param(name, default):
            return self.declare_parameter(name, default, descriptor=readonly).value

        robot_description = param('robot_description', '')
        if not robot_description.strip():
            raise ValueError('robot_description is required; use ik.launch.py')
        self.base_link = param('base_link', 'world_root')
        self.chains = {
            side: KinematicChain(
                robot_description, self.base_link,
                param(f'{side}_tip', f'{side}_gripper_tip_middle_link'),
                [f'{side}_{suffix}' for suffix in ARM_SUFFIXES])
            for side in SIDES
        }
        if any(not chain.ik_supported for chain in self.chains.values()):
            raise ValueError('MoveIt KDL could not initialize both configured arm chains')
        self.bounds = {name: (lower, upper) for chain in self.chains.values()
                       for name, lower, upper in zip(chain.joint_names, chain.lower, chain.upper)}
        self.bounds.update(left_gripper=(0.0, 0.047), right_gripper=(0.0, 0.047))
        self.create_service(GetPositionIK, '~/compute_ik', self.on_ik)
        self.create_service(GetPositionFK, '~/compute_fk', self.on_fk)
        self.get_logger().info('MoveIt 2 KDL IK/FK ready; base=' + self.base_link)

    def _frame(self, frame):
        _reject(frame != self.base_link, MoveItErrorCodes.FRAME_TRANSFORM_FAILURE,
                f'frame_id must equal {self.base_link!r}; no implicit TF lookup')

    def _state(self, state):
        joint = state.joint_state
        names = list(joint.name)
        positions = np.asarray(joint.position, dtype=float)
        multi = state.multi_dof_joint_state
        _reject(bool(state.attached_collision_objects) or bool(multi.joint_names)
                or bool(multi.transforms) or bool(multi.twist) or bool(multi.wrench),
                MoveItErrorCodes.INVALID_ROBOT_STATE,
                'attached objects and multi-DOF state are not supported')
        _reject(state.is_diff, MoveItErrorCodes.INVALID_ROBOT_STATE,
                'provide explicit joint positions, not a scene/state diff')
        _reject(not names or len(names) != len(set(names)) or not set(names) <= set(JOINTS)
                or positions.shape != (len(names),) or not np.isfinite(positions).all(),
                MoveItErrorCodes.INVALID_ROBOT_STATE,
                'joint_state must contain unique canonical names and finite positions')
        values = dict(zip(names, positions))
        _reject(any(not self.bounds[name][0] <= value <= self.bounds[name][1]
                    for name, value in values.items()), MoveItErrorCodes.INVALID_ROBOT_STATE,
                'joint positions exceed URDF limits')
        return values

    @staticmethod
    def _seed(chain, values):
        _reject(not set(chain.joint_names) <= values.keys(),
                MoveItErrorCodes.INVALID_ROBOT_STATE, 'seed is missing arm joints')
        return np.array([values[name] for name in chain.joint_names])

    @staticmethod
    def _target(pose):
        translation = np.array([pose.position.x, pose.position.y, pose.position.z])
        quat = np.array([pose.orientation.x, pose.orientation.y,
                         pose.orientation.z, pose.orientation.w])
        _reject(not np.isfinite(translation).all() or not np.isfinite(quat).all()
                or abs(float(np.linalg.norm(quat)) - 1.0) > 1e-6,
                MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS,
                'target requires finite position and unit quaternion')
        target = np.eye(4)
        target[:3, :3] = Rotation.from_quat(quat).as_matrix()
        target[:3, 3] = translation
        return target

    @staticmethod
    def _status(response, code, message):
        response.error_code.val = code
        response.error_code.message = message
        response.error_code.source = 'bar_teleop_ik'
        return response

    def on_ik(self, request, response):
        try:
            ik = request.ik_request
            side = {'left_arm': 'left', 'right_arm': 'right'}.get(ik.group_name)
            _reject(side is None, MoveItErrorCodes.INVALID_GROUP_NAME,
                    'group_name must be left_arm or right_arm')
            chain = self.chains[side]
            _reject(ik.avoid_collisions, MoveItErrorCodes.COLLISION_CHECKING_UNAVAILABLE,
                    'this kinematic service has no PlanningScene; collision checking unavailable')
            constraints = ik.constraints
            _reject(any(getattr(constraints, field) for field in (
                'joint_constraints', 'position_constraints', 'orientation_constraints',
                'visibility_constraints')), MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS,
                'constraints require a planning service')
            _reject(bool(ik.ik_link_names) or bool(ik.pose_stamped_vector),
                    MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS,
                    'multi-tip IK requests are not supported; solve each arm separately')
            _reject(bool(ik.ik_link_name) and ik.ik_link_name != chain.tip_link,
                    MoveItErrorCodes.INVALID_LINK_NAME,
                    f'ik_link_name must be {chain.tip_link!r} or empty')
            self._frame(ik.pose_stamped.header.frame_id)
            values = self._state(ik.robot_state)
            seed = self._seed(chain, values)
            timeout = ik.timeout.sec + ik.timeout.nanosec / 1e9
            _reject(ik.timeout.sec < 0 or ik.timeout.nanosec >= 1_000_000_000
                    or not 0.0 <= timeout <= 0.1,
                    MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS,
                    'timeout must be in [0, 0.1] seconds (zero selects 5 ms default)')
            target = self._target(ik.pose_stamped.pose)
            result = chain.solve(target, seed, timeout_s=timeout or 0.005)
            if not result.success:
                return self._status(response, MoveItErrorCodes.NO_IK_SOLUTION,
                                    'no solution within the configured timeout and tolerances')
            q = np.asarray(result.q, dtype=float)
            if (q.shape != seed.shape or not np.isfinite(q).all()
                    or np.any(q < chain.lower) or np.any(q > chain.upper)):
                raise RuntimeError('invalid MoveIt solution')
            values.update(zip(chain.joint_names, q))
            names = [name for name in JOINTS if name in values]
            solution = response.solution.joint_state
            solution.header = ik.pose_stamped.header
            solution.name = names
            solution.position = [float(values[name]) for name in names]
            return self._status(response, MoveItErrorCodes.SUCCESS, 'solved')
        except RequestError as exc:
            return self._status(response, exc.code, str(exc))
        except Exception as exc:
            self.get_logger().error(f'MoveIt IK failure: {exc}')
            return self._status(response, MoveItErrorCodes.FAILURE, str(exc))

    def on_fk(self, request, response):
        try:
            self._frame(request.header.frame_id)
            links = list(request.fk_link_names)
            by_tip = {chain.tip_link: chain for chain in self.chains.values()}
            _reject(not links or len(links) != len(set(links)) or not set(links) <= by_tip.keys(),
                    MoveItErrorCodes.INVALID_LINK_NAME,
                    'fk_link_names must contain unique configured arm tips')
            values = self._state(request.robot_state)
            poses = []
            for link in links:
                chain = by_tip[link]
                matrix = chain.forward(self._seed(chain, values))
                pose = PoseStamped(header=request.header)
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (
                    float(value) for value in matrix[:3, 3])
                quat = Rotation.from_matrix(matrix[:3, :3]).as_quat()
                (pose.pose.orientation.x, pose.pose.orientation.y,
                 pose.pose.orientation.z, pose.pose.orientation.w) = map(float, quat)
                poses.append(pose)
            response.fk_link_names = links
            response.pose_stamped = poses
            return self._status(response, MoveItErrorCodes.SUCCESS, 'solved')
        except RequestError as exc:
            return self._status(response, exc.code, str(exc))
        except Exception as exc:
            self.get_logger().error(f'MoveIt FK failure: {exc}')
            return self._status(response, MoveItErrorCodes.FAILURE, str(exc))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = IKSolver()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except KeyboardInterrupt:
                pass
        if rclpy.ok():
            rclpy.shutdown()
