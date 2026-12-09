"""MoveIt 2 RobotState kinematics and its official KDL IK plugin.

All FK, Jacobian and inverse kinematics requests use the native MoveIt 2
binding. NumPy validates arrays; it never provides a replacement IK solver.
The native extension is required and there is no alternate backend.

All poses, geometric Jacobians and targets are expressed in ``base_link``.
Moving joints are supplied and returned in the caller's ``joint_names`` order.
"""

from dataclasses import dataclass
import math
from typing import Sequence
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

try:
    from bar_teleop_ik._moveit_backend import NativeChain
except ImportError as exc:
    raise ImportError(
        'The native MoveIt 2 backend is required; build bar_teleop_ik with '
        'MoveIt 2 and source the workspace install/setup.bash') from exc


@dataclass(frozen=True)
class IKResult:
    """An IK attempt; an unsuccessful result must not enable robot motion."""

    q: np.ndarray
    success: bool
    position_error: float
    orientation_error: float
    iterations: int


@dataclass(frozen=True)
class TrackingResult:
    """A verified bounded step; accepted never means the full target was reached."""

    q: np.ndarray
    accepted: bool
    position_error: float
    orientation_error: float
    cost_before: float
    cost_after: float
    status: str
    posture_error_before: float = 0.0
    posture_error_after: float = 0.0


def _vector(text: str, context: str) -> np.ndarray:
    try:
        values = np.array([float(value) for value in text.split()], dtype=float)
    except (AttributeError, TypeError, ValueError) as exc:
        raise ValueError(f'Invalid {context}: {text!r}') from exc
    if values.shape != (3,) or not np.all(np.isfinite(values)):
        raise ValueError(f'{context} must contain three finite numbers')
    return values


def _numbers(values) -> str:
    return ' '.join(format(float(value), '.17g') for value in values)


def _rotation_error(desired: np.ndarray, current: np.ndarray) -> np.ndarray:
    """Shortest rotation vector from current to desired, expressed in base axes."""
    return Rotation.from_matrix(desired @ current.T).as_rotvec()


class KinematicChain:
    """A serial, finite-limit URDF chain evaluated by native MoveIt 2.

    The input may be a full robot URDF; only the selected base-to-tip path is
    passed to MoveIt 2. Its root is ``base_link``, including when that link
    has moving ancestors in the original robot. Unrelated branches, geometry,
    inertias and xacro tags cannot add hidden degrees of freedom to the model.

    Fixed, revolute and prismatic joints are supported. Mimic joints in the
    selected path and unbounded/continuous joints are rejected. ``lower`` and
    ``upper`` contain finite position limits in radians or metres.
    """

    def __init__(
        self,
        urdf_xml: str,
        base_link: str,
        tip_link: str,
        joint_names: Sequence[str],
        *,
        tracking_backend: str = 'moveit',
    ):
        if tracking_backend not in ('moveit', 'lite_differential'):
            raise ValueError('tracking_backend must be moveit or lite_differential')
        self.tracking_backend = tracking_backend
        self.base_link = base_link
        self.tip_link = tip_link
        self.joint_names = tuple(joint_names)
        if not self.joint_names or len(set(self.joint_names)) != len(self.joint_names):
            raise ValueError('joint_names must be a nonempty sequence of unique names')
        try:
            robot = ET.fromstring(urdf_xml)
        except ET.ParseError as exc:
            raise ValueError(f'Invalid URDF XML: {exc}') from exc
        if robot.tag != 'robot':
            raise ValueError('URDF root must be <robot>')
        links = [link.get('name') for link in robot.findall('link')]
        if any(not name for name in links) or len(set(links)) != len(links):
            raise ValueError('URDF contains missing or duplicate link names')
        if base_link not in links or tip_link not in links:
            raise ValueError(f'URDF does not contain base {base_link!r} and tip {tip_link!r}')
        by_child = {}
        names = set()
        for joint in robot.findall('joint'):
            name = joint.get('name')
            parent, child = joint.find('parent'), joint.find('child')
            if not name or name in names:
                raise ValueError('URDF contains missing or duplicate joint names')
            if parent is None or child is None:
                raise ValueError(f'Joint {name!r} must name a parent and child')
            parent_name, child_name = parent.get('link'), child.get('link')
            if parent_name not in links or child_name not in links:
                raise ValueError(f'Joint {name!r} references a missing link')
            if child_name in by_child:
                raise ValueError(f'Link {child_name!r} has multiple parent joints')
            by_child[child_name] = (parent_name, joint)
            names.add(name)
        path, visited = [], set()
        link = tip_link
        while link != base_link:
            if link in visited:
                raise ValueError('Cycle in URDF chain')
            visited.add(link)
            if link not in by_child:
                raise ValueError(f'No URDF path from {base_link!r} to {tip_link!r}')
            link, joint = by_child[link]
            path.append(joint)
        path.reverse()
        moving = [joint.get('name') for joint in path if joint.get('type') != 'fixed']
        if set(moving) != set(self.joint_names):
            missing = sorted(set(moving) - set(self.joint_names))
            extra = sorted(set(self.joint_names) - set(moving))
            raise ValueError(f'Joint names do not match chain: missing={missing}, extra={extra}')

        self.lower = np.empty(len(self.joint_names))
        self.upper = np.empty(len(self.joint_names))
        indices = {name: index for index, name in enumerate(self.joint_names)}
        chain = ET.Element('robot', name='teleop_kinematic_chain')
        ET.SubElement(chain, 'link', name=base_link)
        for element in path:
            name, kind = element.get('name'), element.get('type')
            if kind not in ('fixed', 'revolute', 'prismatic'):
                raise ValueError(
                    f'Unsupported joint type {kind!r} for {name!r}; finite limits required')
            if element.find('mimic') is not None:
                raise ValueError(f'Mimic joint {name!r} is not supported in an IK chain')
            child = element.find('child').get('link')
            ET.SubElement(chain, 'link', name=child)
            parsed = ET.SubElement(chain, 'joint', name=name, type=kind)
            ET.SubElement(parsed, 'parent', link=element.find('parent').get('link'))
            ET.SubElement(parsed, 'child', link=child)
            origin = element.find('origin')
            if origin is not None:
                # Validate numeric input, then let MoveIt 2 parse URDF RPY.
                ET.SubElement(parsed, 'origin', **{
                    key: _numbers(_vector(origin.get(key, '0 0 0'), f'{name} origin {key}'))
                    for key in ('xyz', 'rpy')})
            if kind == 'fixed':
                continue
            index = indices[name]
            axis_element = element.find('axis')
            axis = _vector(
                '1 0 0' if axis_element is None else axis_element.get('xyz', ''),
                f'{name} axis')
            norm = float(np.linalg.norm(axis))
            if not math.isfinite(norm) or norm < 1e-12:
                raise ValueError(f'Joint {name!r} has a zero axis or invalid axis norm')
            ET.SubElement(parsed, 'axis', xyz=_numbers(axis / norm))
            limit = element.find('limit')
            try:
                lower = float(limit.get('lower')) if limit is not None else math.nan
                upper = float(limit.get('upper')) if limit is not None else math.nan
            except (TypeError, ValueError) as exc:
                raise ValueError(f'Joint {name!r} requires finite lower/upper limits') from exc
            if not math.isfinite(lower) or not math.isfinite(upper) or lower > upper:
                raise ValueError(f'Joint {name!r} requires finite, ordered lower/upper limits')
            self.lower[index], self.upper[index] = lower, upper
            # URDFDOM requires effort/velocity even for kinematics. These
            # parser-only placeholders never determine control gains or speed.
            ET.SubElement(parsed, 'limit', lower=str(lower), upper=str(upper),
                          effort='1', velocity='1')
        try:
            self._native = NativeChain(
                ET.tostring(chain, encoding='unicode'), base_link, tip_link,
                list(self.joint_names))
        except (ValueError, RuntimeError) as exc:
            raise ValueError(f'MoveIt 2 could not build the selected URDF chain: {exc}') from exc
        for key in ('lower', 'upper'):
            bounds = np.asarray(getattr(self._native, key), dtype=float)
            if (bounds.shape != self.lower.shape or not np.isfinite(bounds).all()
                    or not np.allclose(bounds, getattr(self, key), rtol=0, atol=1e-12)):
                raise ValueError(f'MoveIt 2 returned inconsistent {key} joint limits')
        self.lower.setflags(write=False)
        self.upper.setflags(write=False)

    def _configuration(self, q: Sequence[float]) -> np.ndarray:
        configuration = np.asarray(q, dtype=float)
        if configuration.shape != self.lower.shape or not np.all(np.isfinite(configuration)):
            raise ValueError(f'Expected {len(self.joint_names)} finite joint positions')
        return configuration

    def forward(self, q: Sequence[float]) -> np.ndarray:
        """Return the 4 x 4 tip pose in the base frame."""
        pose = np.asarray(self._native.forward(self._configuration(q).tolist()), dtype=float)
        if pose.shape != (4, 4) or not np.isfinite(pose).all():
            raise RuntimeError('MoveIt 2 returned an invalid FK transform')
        return pose.copy()

    def jacobian(self, q: Sequence[float]) -> np.ndarray:
        """Return [linear; angular] geometric Jacobian in the base frame."""
        jacobian = np.asarray(self._native.jacobian(self._configuration(q).tolist()), dtype=float)
        if jacobian.shape != (6, len(self.joint_names)) or not np.isfinite(jacobian).all():
            raise RuntimeError('MoveIt 2 returned an invalid geometric Jacobian')
        return jacobian.copy()

    @property
    def ik_supported(self) -> bool:
        """Whether the official KDL plugin initialized for this chain."""
        return bool(self._native.ik_supported)

    def solve(
        self,
        target: np.ndarray,
        seed: Sequence[float],
        *,
        position_tolerance: float = 0.002,
        orientation_tolerance: float = 0.02,
        timeout_s: float = 0.005,
        consistency_limit: float = 0.0,
    ) -> IKResult:
        """Solve using MoveIt 2's KDL plugin with finite joint bounds.

        ``timeout_s`` is the native search budget. ``consistency_limit`` bounds
        each returned joint's distance from the bounded seed when positive;
        zero leaves the native search unrestricted within the URDF limits.
        ``IKResult.iterations`` is zero for a numerically identical seed pose,
        or one for a native plugin call; it is not KDL's internal
        iteration count. No Python iteration, pseudoinverse or alternate IK
        solver is used. Solver tuning belongs to the MoveIt plugin.
        """
        target = np.asarray(target, dtype=float)
        if target.shape != (4, 4) or not np.all(np.isfinite(target)):
            raise ValueError('target must be a finite 4 x 4 rigid transform')
        rotation = target[:3, :3]
        if (not np.allclose(target[3], [0, 0, 0, 1], atol=1e-8)
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
                or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-6)):
            raise ValueError('target must be a rigid transform with a proper rotation')
        options = [position_tolerance, orientation_tolerance, timeout_s]
        if not np.all(np.isfinite(options)) or min(options) <= 0:
            raise ValueError('Solver tolerances and timeout_s must be finite and positive')
        if timeout_s > 0.1:
            raise ValueError('timeout_s must be in (0, 0.1] seconds')
        if not math.isfinite(consistency_limit) or consistency_limit < 0:
            raise ValueError('consistency_limit must be finite and nonnegative')
        initial = np.clip(self._configuration(seed), self.lower, self.upper)

        def result(q, native_success, count):
            pose = self.forward(q)
            pe = float(np.linalg.norm(target[:3, 3] - pose[:3, 3]))
            oe = float(np.linalg.norm(_rotation_error(rotation, pose[:3, :3])))
            success = native_success and pe <= position_tolerance and oe <= orientation_tolerance
            return IKResult(q.copy(), bool(success), pe, oe, count)

        stationary = result(initial, True, 0)
        # The caller's candidate tolerances must not become a motion dead zone.
        if (stationary.success and stationary.position_error <= 1e-9
                and stationary.orientation_error <= 1e-9):
            return stationary
        q, success, _, _ = self._native.solve(
            target.tolist(), initial.tolist(), timeout_s, consistency_limit,
            position_tolerance, orientation_tolerance)
        q = np.asarray(q, dtype=float)
        if (q.shape != initial.shape or not np.isfinite(q).all()
                or np.any(q < self.lower - 1e-9) or np.any(q > self.upper + 1e-9)
                or (consistency_limit > 0
                    and np.any(np.abs(q - initial) > consistency_limit + 1e-9))):
            return result(initial, False, 1)
        return result(np.clip(q, self.lower, self.upper), success, 1)

    @property
    def tracking_kernel(self) -> str:
        """The selected continuous tracking kernel."""
        return ('lite_differential' if self.tracking_backend == 'lite_differential'
                else self._native.tracking_kernel)

    def track(
        self,
        target: np.ndarray,
        seed: Sequence[float],
        *,
        max_joint_step: float,
        consistency_limit: float = 0.35,
        posture_reference: Sequence[float] | None = None,
        posture_weight: float = 0.1,
        posture_joint_weights: Sequence[float] | None = None,
        goal: np.ndarray | None = None,
    ) -> TrackingResult:
        """Take one bounded continuous-tracking step with orientation weight 0.1.

        Native MoveIt FK verifies the actual speed-limited output decreases
        ``position_error**2 + 0.01 * orientation_error**2``. This weighting is
        not equivalent to Mink's constrained QP. Six-or-more-DOF chains use the
        official Orocos KDL WDLS kernel with continuous damping 0.03; smaller
        chains use MoveIt's official KDL SVD kernel. There is no random restart.
        A soft preference away from joint limits decays with Cartesian error.
        Saturated joints get their individually bounded steps while the kernel
        redistributes the remaining twist, avoiding one joint slowing the whole
        arm. A globally scaled candidate is also evaluated. At most 2*(DOF+1)
        kernel calls and sixteen FK-only halvings are performed. Only actual
        bounded outputs with decreasing weighted pose cost can be accepted.
        ``max_joint_step`` and ``consistency_limit`` bound the returned step,
        not the plugin's uncommanded lookahead. Iterations are finite, but no
        hard real-time deadline is promised. ``solve`` retains strict pose IK.
        Only numerical stationarity (10 nm / 0.1 microradian) is ``at_target``.

        An optional bounded ``posture_reference`` supplies a rest preference,
        not a measured human elbow. ``posture_weight`` and per-joint weights
        are in [0, 1]; zero disables it. The selected backend projects the
        secondary motion after the primary step, within the original total step budget.
        Its extra TCP error is bounded by 0.2 mm / 0.002 rad relative to the
        primary result. Outside that small settled band total pose cost must
        still decrease. Within the band ``posture`` may trade that bounded
        pose error for decreasing posture error; ``posture_limited`` holds a
        numerically reached TCP when the preference cannot progress. This adds
        at most DOF+1 kernel calls and eight FK checks. Omitting the reference
        preserves the original tracking behavior exactly.

        An explicit ``goal`` enables deterministic near-boundary branch escape
        against the full hand target; omit it to retain ordinary tracking.
        ``branch_escape`` validates a complete short branch using MoveIt FK:
        the final goal cost decreases and the entire branch stays within 2 mm /
        0.02 rad of the initial goal error. This bound is anchored once, not
        accumulated per frame. Every output still obeys the joint-step limits
        and the translation/rotation budget from ``target`` to current FK.
        A changed/reversed goal or seed discards the old branch immediately;
        goal jitter within 2 mm / 0.02 rad retains the original fixed anchor.
        Returned
        pose errors and costs always refer to ``target``, including escape.
        """
        target = np.asarray(target, dtype=float)
        if target.shape != (4, 4) or not np.isfinite(target).all():
            raise ValueError('target must be a finite 4 x 4 rigid transform')
        rotation = target[:3, :3]
        if (not np.allclose(target[3], [0, 0, 0, 1], rtol=0, atol=1e-8)
                or not np.allclose(rotation.T @ rotation, np.eye(3), rtol=0, atol=1e-6)
                or not np.isclose(np.linalg.det(rotation), 1.0, rtol=0, atol=1e-6)):
            raise ValueError('target must be a rigid transform with a proper rotation')
        full_goal = target if goal is None else np.asarray(goal, dtype=float)
        if (full_goal.shape != (4, 4) or not np.isfinite(full_goal).all()
                or not np.allclose(full_goal[3], [0, 0, 0, 1], rtol=0, atol=1e-8)
                or not np.allclose(full_goal[:3, :3].T @ full_goal[:3, :3], np.eye(3),
                                   rtol=0, atol=1e-6)
                or not np.isclose(np.linalg.det(full_goal[:3, :3]), 1., rtol=0, atol=1e-6)):
            raise ValueError('goal must be a finite rigid transform')
        try:
            if isinstance(max_joint_step, (bool, np.bool_)) or isinstance(
                    consistency_limit, (bool, np.bool_)):
                raise ValueError('tracking step bounds must be numeric')
            max_joint_step, consistency_limit = float(max_joint_step), float(consistency_limit)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError('tracking step bounds must be finite numbers') from exc
        if (not math.isfinite(max_joint_step) or not math.isfinite(consistency_limit)
                or not 0 < max_joint_step <= consistency_limit):
            raise ValueError('track requires 0 < max_joint_step <= consistency_limit')
        initial = self._configuration(seed)
        if np.any(initial < self.lower) or np.any(initial > self.upper):
            raise ValueError('tracking seed exceeds URDF limits')
        try:
            if isinstance(posture_weight, (bool, np.bool_)):
                raise ValueError('posture_weight must be numeric')
            posture_weight = float(posture_weight)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError('posture_weight must be finite and in [0, 1]') from exc
        if not math.isfinite(posture_weight) or not 0 <= posture_weight <= 1:
            raise ValueError('posture_weight must be finite and in [0, 1]')
        reference = np.empty(0)
        joint_weights = np.empty(0)
        if posture_reference is not None:
            reference = self._configuration(posture_reference)
            if np.any(reference < self.lower) or np.any(reference > self.upper):
                raise ValueError('posture_reference exceeds URDF limits')
            joint_weights = (np.ones_like(initial) if posture_joint_weights is None
                             else np.asarray(posture_joint_weights, dtype=float))
            if (joint_weights.shape != initial.shape or not np.isfinite(joint_weights).all()
                    or np.any(joint_weights < 0) or np.any(joint_weights > 1)):
                raise ValueError(
                    'posture_joint_weights must have one finite value in [0, 1] per joint')
        elif posture_joint_weights is not None:
            raise ValueError('posture_joint_weights require a posture_reference')
        posture_active = bool(reference.size and posture_weight > 0 and np.any(joint_weights > 0))

        def posture_error(q):
            if not posture_active:
                return 0.0
            return float(np.linalg.norm(joint_weights * (q - reference)))

        posture_before = posture_error(initial)

        def errors(configuration):
            pose = self.forward(configuration)
            pe = float(np.linalg.norm(target[:3, 3] - pose[:3, 3]))
            oe = float(np.linalg.norm(_rotation_error(rotation, pose[:3, :3])))
            return pe, oe, pe * pe + 0.01 * oe * oe

        pe, oe, before = errors(initial)

        def held(status):
            return TrackingResult(initial.copy(), False, pe, oe, before, before, status,
                                  posture_before, posture_before)

        if self.tracking_backend == 'lite_differential':
            q, accepted, _, _, _, _, status = self._native.track_lite(
                target.tolist(), initial.tolist(), max_joint_step, consistency_limit,
                reference.tolist(), posture_weight, joint_weights.tolist())
        else:
            q, accepted, _, _, _, _, status = self._native.track(
                target.tolist(), initial.tolist(), max_joint_step, consistency_limit,
                reference.tolist(), posture_weight, joint_weights.tolist(),
                [] if goal is None else full_goal.tolist())
        q = np.asarray(q, dtype=float)
        if (q.shape != initial.shape or not np.isfinite(q).all()
                or np.any(q < self.lower) or np.any(q > self.upper)
                or np.any(np.abs(q - initial) > max_joint_step + 1e-12)
                or np.any(np.abs(q - initial) > consistency_limit + 1e-12)):
            return held('invalid_candidate')
        if not accepted:
            return held(status)
        actual_pe, actual_oe, after = errors(q)
        posture_after = posture_error(q)
        if status == 'at_target':
            if actual_pe > 1e-8 or actual_oe > 1e-7 or not np.array_equal(q, initial):
                return held('invalid_candidate')
        elif status == 'posture_limited':
            if (not posture_active or actual_pe > 1e-8 or actual_oe > 1e-7
                    or not np.array_equal(q, initial)):
                return held('invalid_candidate')
        elif status == 'posture':
            if (not posture_active or max(pe, actual_pe) > 2e-4
                    or max(oe, actual_oe) > 2e-3
                    or not posture_after < posture_before * (1.0 - 1e-10)):
                return held('invalid_candidate')
        elif status == 'branch_escape':
            # Native checks the whole branch against one fixed full-goal anchor.
            # Independently validate this actual output and its Cartesian budget.
            motion = self.forward(q)
            current = self.forward(initial)
            moved = np.linalg.norm(motion[:3, 3] - current[:3, 3])
            turned = np.linalg.norm(_rotation_error(motion[:3, :3], current[:3, :3]))
            if (actual_pe > pe + .002 + 1e-12 or actual_oe > oe + .02 + 1e-12
                    or moved > pe + 1e-8 or turned > oe + 1e-7):
                return held('invalid_candidate')
        elif status not in ('progress', 'lite_differential') \
                or not after < before * (1.0 - 1e-12):
            return held('invalid_candidate')
        return TrackingResult(q.copy(), True, actual_pe, actual_oe, before, after, status,
                              posture_before, posture_after)
