"""ROS feedback monitoring and explicit simulation/hardware FSM controls."""

from collections import deque
import hashlib
import math
import os
import re
import time
import xml.etree.ElementTree as ET

from bar_msgs.msg import ControlMode, MITCommand, SafetyStatus, StandbyState, VRState
from bar_teleop_ik.model import ARM_JOINTS, JOINTS
from bar_teleop_ik.startup_recovery import (
    START_MEASUREMENT_TOLERANCE, start_recovery_targets)
from bar_teleop_vr.feedback import HardwareFeedback
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


def format_status(left, right, core, vr_fresh, preview_fresh, status_fresh):
    """Describe actual received data, without treating a running process as ready."""
    ready = (vr_fresh and (left or right) and preview_fresh and status_fresh
             and core.startswith('enabled;'))
    phase = '已就绪' if ready else '等待就绪'
    detail = core if status_fresh else '等待状态'
    if (status_fresh and core ==
            'hardware feedback ready; disabled; waiting for explicit VR enable'):
        detail = '真机反馈已就绪；VR 未使能，等待接入'
    elif status_fresh and core == 'waiting for fresh hardware DynamicJointState with CAN metadata':
        detail = '等待包含 CAN 新鲜性信息的真机反馈'
    elif status_fresh and core == 'disabled by operator':
        detail = 'VR 未使能'
    elif status_fresh and core == 'enabled; hold X/A to follow':
        detail = '按住左 X / 右 A 跟随，松开保持'
    if status_fresh and core.startswith('simulation recovering;'):
        phase = '等待恢复'
        detail = '恢复追踪并松开 X/A/Y/B、Trigger 和 Grip；稳定 0.3 秒后自动就绪，再按 X/A 跟随'
    if status_fresh and core.startswith('enabled; limited: '):
        if ready:
            phase = '跟随受限'
        detail = core.removeprefix('enabled; limited: ')
        for side, label, button in (('left', '左臂', 'X'), ('right', '右臂', 'A')):
            detail = detail.replace(
                f'{side} IK waiting (move hand back or release and reclutch)',
                f'{label}暂时无法继续跟随：手柄移回，或松开 {button} 后重新按住')
            detail = detail.replace(f'{side} following with pose lag',
                                    f'{label}仍在跟随：速度或可达范围受限，位姿尚未到达')
            detail = detail.replace(f'{side} tracking lost', f'{label}追踪丢失')
            detail = detail.replace(f'{side} release {button} before following',
                                    f'{label}需先松开 {button} 再按住跟随')
    if status_fresh:
        if core.startswith('enabled;') and 'return queued;' in core:
            phase = '回零排队' if ready else phase
            detail = core.removeprefix('enabled; ')
        if core.startswith('enabled;') and (
                'returning home phase ' in core or 'home held:' in core):
            if not core.startswith('enabled; limited: '):
                detail = core.removeprefix('enabled; ')
            if ready:
                phase = ('回零暂停' if 'home held:' in core else
                         '跟随受限 · 正在回零' if core.startswith('enabled; limited: ') else '正在回零')
        if 'home blocked:' in core and not core.startswith('enabled;'):
            phase = '回零已停止'
        for side, label in (('left', '左臂'), ('right', '右臂')):
            detail = detail.replace(f'{side} return queued; waiting for stationary arms',
                                    f'{label}回零排队，等待双臂静止')
            detail = re.sub(
                rf'{side} returning home phase (\d+)/(\d+)',
                rf'{label}分段回零：第 \1/\2 段', detail)
            detail = detail.replace(f'{side} home held:', f'{label}回零暂停：')
            detail = detail.replace(f'{side} home blocked:', f'{label}回零已停止：')
        detail = detail.replace('home blocked:', '回零已停止：')
        detail = detail.replace('no collision-free home route:', '没有通过碰撞检查的回零路径：')
        detail = detail.replace('stationary arm or gripper moved; replan required',
                                '另一臂或夹爪发生移动，需要重新检查路径')
        detail = detail.replace('; release and reenable', '；松开按键并排查后重新使能')
    return '{}｜左：{}｜右：{}｜核心：{}'.format(
        phase,
        '跟踪' if vr_fresh and left else '未跟踪',
        '跟踪' if vr_fresh and right else '未跟踪',
        detail)


def _status_phase(text, phase):
    return phase + '｜' + text.split('｜', 1)[1]


class RosMonitor:
    """All methods belong to the manager's one worker thread, never the Tk thread."""

    #: Slack around a joint limit before the START band label may switch back.
    START_BAND_HYSTERESIS_RAD = math.radians(0.2)
    #: Joints currently reported as outside their limits; class-level default so
    #: lightweight monitors that skip __init__ still work.
    _start_band_joints = frozenset()

    def __init__(self):
        self.context, self.node, self.executor = Context(), None, None
        self.samples, self.last_vr_stamp = {}, 0
        self.left = self.right = False
        self.core = ''
        self._start_band_joints = set()
        self.description_subscription = None
        self.description_generation = 0
        self.configure()
        try:
            rclpy.init(args=[], context=self.context,
                       signal_handler_options=SignalHandlerOptions.NO)
            self.node = Node(
                f'vr_connection_monitor_{os.getpid()}', context=self.context,
                use_global_arguments=False, start_parameter_services=False, enable_rosout=False)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
            self.node.create_subscription(VRState, '/vr/input', self._input,
                                          qos_profile_sensor_data)
            self.node.create_subscription(JointState, '/vr/preview_joint_states', self._preview,
                                          qos_profile_sensor_data)
            self.node.create_subscription(String, '/vr/status', self._status, 1)
            self.node.create_subscription(JointState, '/lite/joint_states', self._actual,
                                          qos_profile_sensor_data)
            self.node.create_subscription(
                DynamicJointState, '/lite/dynamic_joint_states', self._hardware_actual,
                qos_profile_sensor_data)
            self._bind_description_subscription()
            self._subscribe_controller()
        except Exception as exc:
            self.close()
            raise RuntimeError('ROS 监控初始化失败，请检查 VR 环境') from exc

    def _subscribe_controller(self):
        self.node.create_subscription(ControlMode, '/control_mode', self._mode, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(
            StandbyState, '/standby_controller/state', self._standby, latched)
        self.node.create_subscription(SafetyStatus, '/safety_status', self._safety, latched)
        self.node.create_subscription(
            MITCommand, '/remote_policy_controller/command', self._command,
            qos_profile_sensor_data)

    def configure(self, mode='simulation', robot_mode='arms_grippers', joints=None,
                  cancelled=None, robot_description_topic='/robot_description', progress=None):
        if mode not in ('simulation', 'hardware'):
            raise ValueError('只支持 simulation 或 hardware')
        if robot_mode not in ('arms', 'arms_grippers'):
            raise ValueError('只支持 arms 或 arms_grippers')
        expected = ARM_JOINTS if robot_mode == 'arms' else JOINTS
        selected = tuple(expected if joints is None else joints)
        if len(selected) != len(expected) or set(selected) != set(expected):
            raise ValueError('关节列表必须完整匹配所选模式且不得重复')
        if not isinstance(robot_description_topic, str) or not robot_description_topic.strip():
            raise ValueError('机器人模型话题不能为空')
        self.mode, self.robot_mode, self.joints = mode, robot_mode, selected
        self.last_stamps, self.samples = {}, {}
        self.last_vr_stamp = 0
        self.actual_positions, self.command_positions = {}, {}
        self.actual_velocities = {}
        self.actual_acquired = -math.inf
        self.actual_fault = '等待包含 CAN 元数据的实际关节反馈'
        self.hardware_feedback = HardwareFeedback(self.joints, .15)
        self.robot_xml, self.joint_limits = None, {}
        self.robot_description_topic = robot_description_topic
        self.description_source = None
        self.description_locked = False
        self.description_fault = '等待实际机器人 URDF 限位'
        self.command_stamps = deque(maxlen=2)
        self.buttons_released, self.button_events = False, 0
        self.input_interruptions = 0
        self.controller, self.standby_finished = '', False
        self.standby_progress = 0.0
        self.transition_pending = False
        self.standby_after_load = 0
        self.safety = {}
        self.controllers, self.components = {}, []
        self.robot_checked = -math.inf
        self.cancelled = cancelled or (lambda: False)
        self.progress = progress or (lambda message: None)
        self.start_message = ''
        self.starting = False
        self.start_recovery_names = ()
        self.start_collision = None
        self.cleaning = False
        if self.node is not None:
            self._bind_description_subscription()

    def _bind_description_subscription(self):
        # A callback already queued for a previous session must not bind its model
        # to the new one, even when reusing the same monitor/context.
        self.description_generation = getattr(self, 'description_generation', 0) + 1
        generation = self.description_generation
        previous = getattr(self, 'description_subscription', None)
        if previous is not None:
            self.node.destroy_subscription(previous)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def receive(message):
            if generation == self.description_generation:
                self._description(message)

        self.description_subscription = self.node.create_subscription(
            String, self.robot_description_topic, receive, latched)

    def _model_source(self):
        topic = self.robot_description_topic
        endpoints = self.node.get_publishers_info_by_topic(topic)
        labels = [f'{item.node_namespace.rstrip("/")}/{item.node_name} '
                  f'(gid={bytes(item.endpoint_gid).hex()})' for item in endpoints]
        if len(endpoints) != 1:
            raise ValueError(
                f'需要唯一的实际机器人数据源：{topic}；来源：' + ('、'.join(labels) or '无'))
        identity = bytes(endpoints[0].endpoint_gid)
        if self.description_source is not None and identity != self.description_source[0]:
            raise ValueError(
                f'运行期间机器人模型来源改变：{topic}；原来源：{self.description_source[1]}；'
                f'新来源：{labels[0]}；请停止并重新连接')
        self.description_source = identity, labels[0]
        return labels[0]

    def _lock_description(self, reason):
        if not self.description_locked:
            self.description_locked = True
            self.joint_limits = {}
            self.description_fault = reason
            self.node.get_logger().error('运动已锁止：' + reason)

    def _cancel_guard(self):
        if not self.cleaning and self.cancelled():
            raise RuntimeError('操作已取消')

    def _receive(self, key, stamp, limit):
        source = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = (self.node.get_clock().now().nanoseconds - source) / 1e9
        valid = source > 0 and -0.05 <= age <= limit
        valid = valid and source > self.last_stamps.get(key, 0)
        if valid:
            self.last_stamps[key] = source
            if key == 'vr':
                self.last_vr_stamp = source
        self.samples[key] = (time.monotonic(), max(age, 0.0), source) if valid else None

    def _input(self, msg):
        self._receive('vr', msg.header.stamp, 0.15)
        analog = (msg.left_trigger, msg.right_trigger, msg.left_grip, msg.right_grip)
        digital_pressed = any((msg.left_follow, msg.right_follow, msg.left_reset, msg.right_reset))
        analog_released = all(math.isfinite(v) and 0 <= v < 0.5 for v in analog)
        self.buttons_released = not digital_pressed and analog_released
        if not self.buttons_released:
            self.button_events += 1
        for side in ('left', 'right'):
            pose = getattr(msg, side + '_pose')
            q = pose.orientation
            values = [pose.position.x, pose.position.y, pose.position.z, q.x, q.y, q.z, q.w]
            valid = (getattr(msg, side + '_valid') and all(map(math.isfinite, values))
                     and abs(math.sqrt(sum(v * v for v in (q.x, q.y, q.z, q.w))) - 1) <= 0.01)
            setattr(self, side, bool(valid))
        if (self.samples['vr'] is None or not (self.left or self.right)
                or not self.buttons_released):
            self.input_interruptions += 1

    def _preview(self, msg):
        self._receive('preview', msg.header.stamp, 0.5)
        if not self._positions_valid(msg.name, msg.position):
            self.samples['preview'] = None

    def _positions_valid(self, names, positions):
        return (len(names) == len(self.joints) and set(names) == set(self.joints)
                and len(positions) == len(names) and all(map(math.isfinite, positions))
                and all(0 <= position <= 0.047 for name, position in zip(names, positions)
                        if name.endswith('_gripper')))

    def _actual(self, msg):
        if self.mode == 'hardware':
            # A refreshed JointState header cannot prove fresh motor feedback.
            return
        self._receive('actual', msg.header.stamp, 0.15)
        if not self._positions_valid(msg.name, msg.position):
            self.samples['actual'] = None
            return
        self.actual_positions = dict(zip(msg.name, msg.position))

    def _description(self, msg):
        if self.mode != 'hardware' or self.description_locked:
            return
        try:
            source = self._model_source()
            if self.robot_xml is not None and msg.data != self.robot_xml:
                previous = hashlib.sha256(self.robot_xml.encode()).hexdigest()[:16]
                current = hashlib.sha256(msg.data.encode()).hexdigest()[:16]
                raise ValueError(
                    f'运行期间机器人模型改变：{self.robot_description_topic}；来源：{source}；'
                    f'SHA256 {previous} → {current}；请停止并重新连接')
            if self.robot_xml is not None:
                return
            limits = {}
            for joint in ET.fromstring(msg.data).findall('joint'):
                name = joint.get('name')
                if name not in self.joints:
                    continue
                if name in limits or joint.get('type') not in ('revolute', 'prismatic'):
                    raise ValueError(f'{name} 缺少唯一有限运动范围')
                limit = joint.find('limit')
                if limit is None:
                    raise ValueError(f'{name} 缺少 URDF 限位')
                lower, upper = float(limit.get('lower', 'nan')), float(limit.get('upper', 'nan'))
                if not all(map(math.isfinite, (lower, upper))) or lower >= upper:
                    raise ValueError(f'{name} 的 URDF 限位无效')
                limits[name] = (lower, upper)
            if set(limits) != set(self.joints):
                raise ValueError('实际机器人 URDF 缺少所选关节限位')
            self.robot_xml, self.joint_limits = msg.data, limits
            self.description_fault = ''
            self.node.get_logger().info(
                f'真机模型已绑定：{self.robot_description_topic}；来源：{source}；'
                f'SHA256 {hashlib.sha256(msg.data.encode()).hexdigest()[:16]}')
        except (ValueError, ET.ParseError) as exc:
            self._lock_description(str(exc))

    def _hardware_actual(self, msg):
        if self.mode != 'hardware':
            return
        self._receive('actual', msg.header.stamp, .15)
        try:
            if self.samples.get('actual') is None:
                raise ValueError('实际关节反馈时间戳重复、过期或无效')
            if (len(msg.joint_names) != len(self.joints)
                    or set(msg.joint_names) != set(self.joints)):
                raise ValueError('实际关节反馈与所选机器人关节不匹配')
            snapshot = self.hardware_feedback.accept(
                msg, now=time.monotonic(), source_age_s=self.samples['actual'][1])
            self.actual_positions = dict(zip(snapshot.names, snapshot.positions))
            self.actual_velocities = dict(zip(snapshot.names, snapshot.velocities))
            self.actual_acquired = snapshot.acquired_at
            self.actual_fault = ''
        except (ValueError, TypeError, AttributeError) as exc:
            self.samples['actual'] = None
            self.actual_fault = str(exc)

    def _verify_motion_feedback(self, *, allow_startup=False):
        if (not self._fresh('actual', .15)
                or time.monotonic() - self.actual_acquired > .15):
            raise RuntimeError('实际关节反馈未通过 CAN 新鲜性检查：' + self.actual_fault)
        if self.description_fault or set(self.joint_limits) != set(self.joints):
            raise RuntimeError('运动已锁止：' + self.description_fault)
        try:
            self._model_source()
        except ValueError as exc:
            self._lock_description(str(exc))
            raise RuntimeError('运动已锁止：' + self.description_fault) from exc
        if len(self.node.get_publishers_info_by_topic('/lite/dynamic_joint_states')) != 1:
            raise RuntimeError('需要唯一的实际机器人数据源：/lite/dynamic_joint_states')
        for name, (lower, upper) in self.joint_limits.items():
            position = self.actual_positions.get(name, math.nan)
            if not math.isfinite(position):
                raise RuntimeError(f'实际关节反馈无效：{name}')
            # Match the Demo: the arm range check belongs to START. During
            # following, measured poses stay raw and only command targets clip.
            if (name in ARM_JOINTS and not allow_startup
                    and (self.controller == 'remote_policy_controller' or
                         (self.controller == 'tracking_controller' and self.engaged))):
                continue
            tolerance = START_MEASUREMENT_TOLERANCE if name in ARM_JOINTS else 0.
            if not lower - tolerance <= position <= upper + tolerance:
                raise RuntimeError(
                    f'运动已锁止：{name} 实测 {position:.4f} 超出 URDF '
                    f'[{lower:.4f}, {upper:.4f}]，请检查标定')

    def _startup_targets(self):
        try:
            return start_recovery_targets(
                self.joints, [self.actual_positions[name] for name in self.joints],
                self.joint_limits)
        except (KeyError, ValueError) as exc:
            raise RuntimeError('启动边界检查失败：' + str(exc)) from exc

    def _start_band_pending(self):
        """Hysteretic view of the measured pose sitting outside its limits.

        A joint resting exactly on a limit makes the strict comparison toggle
        with sensor noise, which flipped the phase label between "waiting to
        attach" and "waiting for START" while nothing moved. Starting to report
        needs a real overshoot; stopping needs the pose to be clearly back
        inside with the same margin.
        """
        _, deviations = self._startup_targets()
        if deviations:
            self._start_band_joints = set(deviations)
            return True
        if not self._start_band_joints:
            return False
        margin = self.START_BAND_HYSTERESIS_RAD
        for name in self._start_band_joints:
            lower, upper = self.joint_limits[name]
            position = self.actual_positions.get(name, math.nan)
            if (not math.isfinite(position)
                    or min(position - lower, upper - position) <= margin):
                return True
        self._start_band_joints = set()
        return False

    def _check_start_recovery(self, *, path=False):
        """Use real measured geometry, never a clipped substitute for the start."""
        targets, deviations = self._startup_targets()
        if not deviations and not self.start_recovery_names:
            return
        if self.start_collision is None:
            from bar_teleop_ik.collision import FullBodyCollision
            try:
                self.start_collision = FullBodyCollision(
                    self.robot_xml, names=self.joints,
                    measurement_tolerance=START_MEASUREMENT_TOLERANCE)
            except (ValueError, RuntimeError) as exc:
                raise RuntimeError('启动碰撞模型不可用：' + str(exc)) from exc
        measured = [self.actual_positions[name] for name in self.joints]
        result = (self.start_collision.check_path(measured, targets) if path
                  else self.start_collision.check(measured))
        if not result.safe:
            raise RuntimeError('启动边界接管被碰撞检查阻止：' + result.reason)
        if path and deviations:
            self.start_recovery_names = tuple(deviations)
            self._start_progress('正在缓慢接入遥操…')
        self._cancel_guard()
        self._verify_motion_feedback(allow_startup=True)

    def motion_ready(self):
        """Advisory UI gate; service dispatch and the controller recheck independently."""
        if self.mode != 'hardware':
            return False
        try:
            self._verify_robot(allow_startup=True)
            return True
        except RuntimeError:
            return False

    def _verify_load(self):
        self._verify_robot('damping_controller')
        if not self.starting and any(
                abs(velocity) > (0.01 if name.endswith('_gripper') else 0.1)
                for name, velocity in self.actual_velocities.items()):
            raise RuntimeError('请先让双臂和夹爪静止，再进行原位接管')
        if self.starting:
            self._check_start_recovery(path=True)

    def _mode(self, msg):
        self._receive('mode', msg.header.stamp, 0.5)
        names = ('zero_torque_controller', 'damping_controller', 'standby_controller',
                 'rl_policy_controller', 'remote_policy_controller')
        if msg.mode >= len(names) or msg.controller_name != names[msg.mode]:
            self.samples['mode'] = None
            return
        self.transition_pending = msg.status_message.startswith('SWITCH_PENDING;')
        if msg.controller_name == 'standby_controller' and self.controller != msg.controller_name:
            self.standby_finished = False
            self.standby_after_load = max(
                self.standby_after_load, self.last_stamps.get('mode', 0))
        self.controller = msg.controller_name

    def _standby(self, msg):
        self._receive('standby', msg.header.stamp, 1.0)
        self.standby_finished = bool(self.samples['standby'] and msg.is_finished)
        self.standby_progress = (
            float(msg.progress) if self.samples['standby']
            and math.isfinite(msg.progress) and 0 <= msg.progress <= 1 else 0.)

    def _safety(self, msg):
        # Safety publishes only on changes; a fault must not expire into OK.
        self.safety[msg.source] = msg.level

    def _command(self, msg):
        self._receive('command', msg.header.stamp, 0.1)
        arrays = (msg.velocity, msg.effort, msg.stiffness, msg.damping)
        if (tuple(msg.joint_names) != self.joints
                or not self._positions_valid(msg.joint_names, msg.position)
                or any(len(values) != len(self.joints) or not all(map(math.isfinite, values))
                       for values in arrays)
                or any(value < 0 for values in (msg.stiffness, msg.damping) for value in values)):
            self.samples['command'] = None
            return
        if self.samples['command']:
            self.command_stamps.append(self.samples['command'][2])
            self.command_positions = dict(zip(msg.joint_names, msg.position))

    def _status(self, msg):
        self.core = msg.data
        self.samples['status'] = (time.monotonic(), 0.0, None)

    def _fresh(self, key, limit, now=None):
        sample = self.samples.get(key)
        if sample is None:
            return False
        received, age, stamp = sample
        # Callers that perform blocking service calls before asking must pass
        # the instant they sampled the state. Comparing against a later
        # monotonic clock reports a healthy 50 Hz stream as stale and makes the
        # window flicker between "ready" and "waiting".
        now = time.monotonic() if now is None else now
        if now - received + age > limit:
            return False
        return stamp is None or -0.05 <= (
            self.node.get_clock().now().nanoseconds - stamp) / 1e9 <= limit

    def spin(self, timeout=0.1):
        try:
            self.executor.spin_once(timeout_sec=timeout)
        except Exception as exc:
            raise RuntimeError('ROS 监控已中断') from exc

    def _core_count(self):
        return sum(name == 'vr_teleop' and namespace == '/'
                   for name, namespace in self.node.get_node_names_and_namespaces())

    def ensure_idle(self, timeout=1.5):
        deadline = time.monotonic() + timeout
        while True:
            if self._core_count() or self.node.get_publishers_info_by_topic('/vr/input'):
                raise RuntimeError('已有 VR 输入或核心节点运行，请先关闭；管理器不会接管')
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return
            self.spin(min(0.05, remaining))

    def _robot_nodes(self, required=True):
        nodes = self.node.get_node_names_and_namespaces()
        for name in ('controller_manager', 'mode_manager'):
            matches = [(n, ns) for n, ns in nodes if n == name]
            if len(matches) > 1 or (matches and matches[0][1] != '/'):
                raise RuntimeError('需要唯一且位于根命名空间的 controller_manager/mode_manager')
            if required and not matches:
                raise RuntimeError(f'等待真机节点 {name}')

    def ensure_robot_idle(self, timeout=1.5):
        deadline = time.monotonic() + timeout
        while True:
            if any(name in ('controller_manager', 'mode_manager', 'lite_bridge')
                   for name, _ in self.node.get_node_names_and_namespaces()):
                raise RuntimeError('已有真机控制堆栈运行，拒绝接管或重复启动')
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return
            self.spin(min(0.05, remaining))

    def _refresh_robot(self, timeout=0.5, force=False):
        self._robot_nodes()
        if not force and time.monotonic() - self.robot_checked < 0.25:
            return
        response = self._call(ListControllers, '/controller_manager/list_controllers',
                              ListControllers.Request(), timeout=timeout)
        names = [controller.name for controller in response.controller]
        if len(names) != len(set(names)):
            raise RuntimeError('controller_manager 返回重复控制器')
        controllers = {controller.name: controller.state for controller in response.controller}
        hardware = self._call(
            ListHardwareComponents, '/controller_manager/list_hardware_components',
            ListHardwareComponents.Request(), timeout=timeout)
        self._robot_nodes()
        self.controllers, self.components = controllers, list(hardware.component)
        self.robot_checked = time.monotonic()

    def _verify_robot(self, required=None, *, feedback=True, safety=True, allow_startup=False):
        self._robot_nodes()
        control_names = ('zero_torque_controller', 'damping_controller',
                         'standby_controller', 'remote_policy_controller')
        if (self.controllers.get('joint_state_broadcaster') != 'active'
                or any(name not in self.controllers for name in control_names)):
            raise RuntimeError('等待关节广播器 active 及四个主线控制器完成加载')
        active = [name for name in control_names if self.controllers[name] == 'active']
        if len(active) != 1:
            # The bringup activates zero_torque_controller first. If its spawner
            # lost the controller_manager's response, the controller is loaded
            # but never activated, and nothing else will pick it up: only a
            # fresh session can.
            detail = ('控制器已加载但没有一个处于 active，'
                      '通常是零力矩控制器未被激活' if not active else '同时有多个控制器 active')
            raise RuntimeError(f'{detail}；请点击停止全部后重新开启连接')
        if not self.components or any(component.state.id != 3 for component in self.components):
            raise RuntimeError('等待实际硬件组件全部 active')
        if not self._fresh('mode', 0.5) or self.controller != active[0]:
            raise RuntimeError('等待新鲜 ControlMode 与实际 active 控制器一致')
        if self.transition_pending:
            raise RuntimeError('等待主线异步控制器切换及排队 DAMP 完成')
        if required is not None and active[0] != required:
            raise RuntimeError(f'需要 {required} active，当前为 {active[0]}')
        if feedback:
            self._verify_motion_feedback(allow_startup=(
                (self.starting and active[0] != 'remote_policy_controller') or (
                    allow_startup and active[0] in (
                        'zero_torque_controller', 'damping_controller'))))
        if safety and any(level != SafetyStatus.OK for level in self.safety.values()):
            raise RuntimeError('主线 SafetyStatus 非 OK，禁止接入或恢复遥操')
        return active[0]

    def ensure_robot_ready(self, timeout=15.0):
        if self.mode != 'hardware':
            raise RuntimeError('真机检查仅适用于 hardware 模式')
        deadline, reason = time.monotonic() + timeout, '未收到真机状态'
        while time.monotonic() < deadline:
            self._cancel_guard()
            self._robot_nodes(required=False)
            try:
                self._refresh_robot(timeout=min(0.5, max(0.01, deadline - time.monotonic())))
                return self._verify_robot()
            except RuntimeError as exc:
                reason = str(exc)
            self.spin(min(0.05, max(0.0, deadline - time.monotonic())))
        raise RuntimeError('真机尚未就绪：' + reason)

    def _standby_complete(self):
        # Standby stops publishing once finished: preserve the completion event,
        # but require it to belong to this LOAD and the same active STANDBY mode.
        return (self.standby_finished and self.samples.get('standby') is not None
                and self.samples['standby'][2] > self.standby_after_load)

    def status(self):
        if (self._core_count() > 1
                or len(self.node.get_publishers_info_by_topic('/vr/input')) > 1):
            raise RuntimeError('发现重复 VR 核心或输入会话，请关闭外部会话；管理器仅停止自身')
        vr_fresh = self._fresh('vr', 0.15)
        text = format_status(self.left, self.right, self.core, vr_fresh,
                             self._fresh('preview', 0.5), self._fresh('status', 2.0))
        if self.mode == 'simulation':
            return text
        self._robot_nodes(required=False)
        # Sample the observation instant before any blocking service round
        # trip. Judging command freshness afterwards would call a healthy
        # 50 Hz stream stale whenever a list_controllers call took longer than
        # the 0.1 s window, which is what made the phase flicker.
        sampled = time.monotonic()
        try:
            self._refresh_robot(timeout=0.2)
            active = self._verify_robot(allow_startup=True)
            if active != 'remote_policy_controller':
                text = _status_phase(text, '等待接入')
            elif not self._fresh('command', 0.1, now=sampled):
                text = _status_phase(text, '等待有效命令')
            if active == 'standby_controller':
                phase = '正在缓慢建立原位保持，请等待完成'
                if self._standby_complete():
                    try:
                        self._released_input()
                        phase = '原位保持已完成；点击 START 开始遥操'
                    except RuntimeError as exc:
                        phase = '原位接管完成，保持当前位置；' + str(exc)
            elif active in ('zero_torque_controller', 'damping_controller'):
                phase = '检查已通过；点击 START 缓慢接入遥操'
                if self._start_band_pending():
                    text = _status_phase(text, '等待 START')
                    # START uses the original measured-pose tolerance; the
                    # command remains inside the model throughout the gain ramp.
                    text = text.split('｜核心：', 1)[0] + '｜核心：等待 START'
            else:
                phase = ''
            label = {
                'zero_torque_controller': '检查模式 · 零力矩',
                'damping_controller': '阻尼停止',
                'standby_controller': '保持当前位置',
                'remote_policy_controller': '遥操已接入',
            }[active]
            # Keep self.controller and ROS mode messages unchanged for diagnostics.
            return text + f'｜真机：{label}' + (f'（{phase}）' if phase else '')
        except RuntimeError as exc:
            return _status_phase(text, '等待真机') + '｜真机：' + str(exc)

    def _call(self, service_type, name, request, timeout=1.5, before_send=None):
        self._cancel_guard()
        client = self.node.create_client(service_type, name)
        deadline = time.monotonic() + timeout
        future = None
        try:
            while not client.service_is_ready() and time.monotonic() < deadline:
                self._cancel_guard()
                self.spin(min(0.05, max(0.0, deadline - time.monotonic())))
            if not client.service_is_ready():
                raise RuntimeError(f'ROS 服务尚未就绪：{name}')
            self._cancel_guard()
            if before_send is not None:
                before_send()
            future = client.call_async(request)
            while not future.done() and time.monotonic() < deadline:
                self._cancel_guard()
                self.spin(min(0.05, max(0.0, deadline - time.monotonic())))
            if not future.done():
                raise RuntimeError(f'ROS 服务响应超时：{name}')
            self._cancel_guard()
            response = future.result()
            if response is None:
                raise RuntimeError(f'ROS 服务没有返回结果：{name}')
            return response
        except RuntimeError:
            if future is not None and not future.done():
                future.cancel()
            raise
        except Exception as exc:
            raise RuntimeError(f'ROS 服务调用失败：{name}') from exc
        finally:
            self.node.destroy_client(client)

    def _verify_core(self):
        if self._core_count() != 1:
            raise RuntimeError('需要唯一的 vr_teleop 节点，拒绝控制')
        request = GetParameters.Request()
        request.names = ['mode']
        response = self._call(GetParameters, '/vr_teleop/get_parameters', request)
        if (len(response.values) != 1 or response.values[0].string_value != self.mode
                or self._core_count() != 1):
            raise RuntimeError(f'目标不是唯一 {self.mode} 节点，拒绝控制其他模式')

    def _enable(self, enabled, *, before_send=None):
        if enabled:
            self._cancel_guard()
        request = SetBool.Request()
        request.data = enabled
        response = self._call(SetBool, '/vr_teleop/enable', request, before_send=before_send)
        if not response.success:
            raise RuntimeError(response.message)
        return response.success, response.message

    def _wait_controller(self, name, timeout=3.0, *, feedback=True, safety=True,
                         after=0):
        deadline, reason = time.monotonic() + timeout, name
        while time.monotonic() < deadline:
            self._cancel_guard()
            self._robot_nodes(required=False)
            try:
                self._refresh_robot(timeout=min(0.5, max(0.01, deadline - time.monotonic())),
                                    force=True)
                self._verify_robot(name, feedback=feedback, safety=safety)
                if self.samples['mode'][2] <= after:
                    raise RuntimeError('等待本次请求之后的新 ControlMode 确认')
                return
            except RuntimeError as exc:
                reason = str(exc)
            self.spin(min(0.05, max(0.0, deadline - time.monotonic())))
        raise RuntimeError('控制器切换未确认：' + reason)

    def _fsm(self, action, controller, timeout=3.0, *, feedback=True, safety=True,
             before_send=None):
        self._robot_nodes()
        request_start = self.node.get_clock().now().nanoseconds

        def dispatch():
            nonlocal request_start
            if before_send is not None:
                before_send()
            request_start = self.node.get_clock().now().nanoseconds

        response = self._call(Trigger, '/bar/mode/' + action, Trigger.Request(),
                              before_send=dispatch)
        if not response.success:
            raise RuntimeError(response.message)
        # Ignore status generated while the request was still being handled.
        # The FSM publishes idle/pending at 50 Hz, including idempotent DAMP.
        request_start = max(request_start, self.node.get_clock().now().nanoseconds)
        self._wait_controller(controller, timeout, feedback=feedback, safety=safety,
                              after=request_start)

    def _damp(self, timeout=3.0, allow_absent=False):
        previous = self.cleaning
        self.cleaning = True
        try:
            return self._damp_uninterrupted(timeout, allow_absent)
        finally:
            self.cleaning = previous

    def _damp_uninterrupted(self, timeout, allow_absent):
        errors = []
        try:
            if not allow_absent or self._core_count():
                self._verify_core()
                self._enable(False)
        except RuntimeError as exc:
            errors.append('关闭 VR 使能失败：' + str(exc))
        try:
            self._fsm('damp', 'damping_controller', timeout, feedback=False, safety=False)
        except RuntimeError as exc:
            errors.append('DAMP 未确认：' + str(exc))
        if errors:
            raise RuntimeError('；'.join(errors))
        return True, '遥操已停止，阻尼已确认；需要继续时再次点击 START'

    def _released_input(self):
        if not self._fresh('vr', 0.15):
            raise RuntimeError('VR 数据未到达或已过期；请戴好头显并恢复设备发送')
        if not (self.left or self.right):
            raise RuntimeError('手柄未跟踪；请戴好头显，将手柄置于可跟踪范围')
        if not self.buttons_released:
            raise RuntimeError('接入前请松开 X/A/Y/B、Trigger 和 Grip')

    def _pre_enable_guard(self, buttons):
        """Recheck after ROS service discovery, immediately before enable(True)."""
        self._cancel_guard()
        if (self._core_count() != 1
                or len(self.node.get_publishers_info_by_topic('/vr/input')) != 1):
            raise RuntimeError('接入时需要唯一 VR 核心和输入会话')
        self._verify_robot('standby_controller')
        if not self._standby_complete():
            raise RuntimeError('本次原位接管尚未完成')
        self._released_input()
        if self.button_events != buttons:
            raise RuntimeError('接入过程中检测到按键，请松开后重新接入')

    def _hold_matches_actual(self):
        return (self.command_positions.keys() == self.actual_positions.keys()
                and all(lower <= self.command_positions[name] <= upper
                        and abs(self.command_positions[name] - min(upper, max(lower, position)))
                        <= (0.001 if name.endswith('_gripper') else 0.01)
                        for name, position in self.actual_positions.items()
                        for lower, upper in (self.joint_limits[name],)))

    def _wait_hold_stream(self, after, buttons, timeout=1.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._cancel_guard()
            self._released_input()
            if self.button_events != buttons:
                raise RuntimeError('接入过程中检测到按键，请松开后重新接入')
            if (len(self.node.get_publishers_info_by_topic(
                    '/remote_policy_controller/command')) != 1):
                raise RuntimeError('需要唯一 MITCommand 发布者，禁止同时接入其他策略')
            if (len(self.command_stamps) == 2 and self.command_stamps[0] > after
                    and self._fresh('command', 0.1) and self._fresh('actual', 0.15)
                    and self._hold_matches_actual()):
                return
            self.spin(0.02)
        raise RuntimeError('未确认新鲜连续且与实际姿态一致的保持命令，拒绝切换 REMOTE')

    def _handoff_guard(self, buttons, *, standby=True):
        # Called again at dispatch: service discovery and list RPCs spin callbacks,
        # so a released input checked before those waits is no longer sufficient.
        self._cancel_guard()
        if (self._core_count() != 1
                or len(self.node.get_publishers_info_by_topic('/vr/input')) != 1):
            raise RuntimeError('接入时需要唯一 VR 核心和输入会话')
        self._verify_robot('standby_controller' if standby else 'remote_policy_controller')
        if standby and not self._standby_complete():
            raise RuntimeError('本次 LOAD 的 STANDBY 准备动作尚未完成')
        self._released_input()
        if self.button_events != buttons:
            raise RuntimeError('接入过程中检测到按键，请松开后重新接入')
        if (len(self.node.get_publishers_info_by_topic(
                '/remote_policy_controller/command')) != 1
                or not self._fresh('command', 0.1) or not self._hold_matches_actual()):
            raise RuntimeError('保持命令已失效或偏离实际姿态，拒绝接入 REMOTE')

    def _remote(self):
        try:
            self._verify_core()
            self._enable(False)
            self._refresh_robot(force=True)
            active = self._verify_robot()
            if active in ('zero_torque_controller', 'damping_controller'):
                return False, '尚未原位接管：请先点击原位接管（LOAD），完成后再接入 VR'
            if active != 'standby_controller':
                raise RuntimeError('接入 VR 需要先完成原位接管（LOAD）')
            if not self._standby_complete():
                return False, '原位保持力矩仍在建立，请等待“原位接管完成”后再接入 VR'
            try:
                self._released_input()
            except RuntimeError as exc:
                # No enable(True) request has been sent. Healthy STANDBY can
                # continue holding while the operator restores neutral VR input.
                self._cancel_guard()
                return False, f'{exc}；VR 保持未使能，原位保持继续；恢复后直接重试接入 VR'
            buttons = self.button_events
            after = self.node.get_clock().now().nanoseconds
            self._enable(True, before_send=lambda: self._pre_enable_guard(buttons))
            self._wait_hold_stream(after, buttons)
            self._refresh_robot(force=True)
            self._handoff_guard(buttons)
            self._fsm('start_remote', 'remote_policy_controller',
                      before_send=lambda: self._handoff_guard(buttons))
            self._handoff_guard(buttons, standby=False)
            return True, 'REMOTE 与 VR 使能已确认；现在可按住 X/A 跟随'
        except RuntimeError as exc:
            try:
                self._damp()
            except RuntimeError as rollback:
                raise RuntimeError(f'{exc}；阻尼回退失败：{rollback}') from exc
            raise RuntimeError(f'{exc}；已关闭 VR 并回到 DAMPING') from exc

    def _start_progress(self, message):
        if message != self.start_message:
            self.start_message = message
            self.progress(message)

    def _wait_start_input(self, timeout=30.0, required=None):
        """Wait for continuous neutral input without enabling or moving the robot."""
        deadline = time.monotonic() + timeout
        neutral_since, neutral_events = None, self.input_interruptions
        while time.monotonic() < deadline:
            self._cancel_guard()
            self._refresh_robot()
            self._verify_robot(required)
            try:
                self._released_input()
            except RuntimeError:
                neutral_since = None
                self._start_progress('戴好头显，拿起手柄；先不要按手柄按键。准备好后会自动继续。')
            else:
                now = time.monotonic()
                if neutral_since is None or neutral_events != self.input_interruptions:
                    neutral_since, neutral_events = now, self.input_interruptions
                if now - neutral_since >= 0.3:
                    return
                self._start_progress('已收到手柄数据，请暂时不要按按钮，正在确认连接…')
            self.spin(min(0.02, max(0., deadline - time.monotonic())))
        raise RuntimeError('等待手柄超过 30 秒；戴好头显、拿起手柄且不按按钮后，再点击 START')

    def _wait_start_standby(self, timeout=15.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._cancel_guard()
            self._refresh_robot()
            self._verify_robot('standby_controller')
            if self.start_recovery_names:
                self._check_start_recovery()
            if self._standby_complete():
                # The original soft start ends when the gain ramp completes.
                # Feedback must still pass START's measured-pose range check.
                self._verify_motion_feedback()
                self._start_progress('原位保持已建立，正在自动接入遥操…')
                return
            current = self.samples.get('standby')
            progress = self.standby_progress if (
                current is not None and current[2] > self.standby_after_load) else 0.
            self._start_progress(f'正在缓慢接入遥操：{progress:.0%}')
            self.spin(min(0.02, max(0., deadline - time.monotonic())))
        raise RuntimeError('未收到本次原位保持完成确认，START 已停止')

    def _start(self):
        self.starting = True
        self.start_recovery_names = ()
        try:
            return self._start_checked()
        finally:
            self.starting = False
            self.start_recovery_names = ()

    def _start_checked(self):
        """Perform the explicit START operation using guarded ROS handover steps."""
        self.start_message = ''
        # START may be requested after an earlier handover has stopped producing
        # valid commands. Any preflight failure in an already powered mode must
        # stop that mode rather than leave it active while waiting for VR input.
        loaded = (self.controller in ('standby_controller', 'remote_policy_controller')
                  or any(self.controllers.get(name) == 'active' for name in (
                      'standby_controller', 'remote_policy_controller')))
        remote_attempted = False
        load_attempted = False
        try:
            self._verify_core()
            self._refresh_robot(force=True)
            active = self._verify_robot()
            loaded = active in ('standby_controller', 'remote_policy_controller')
            if (active == 'remote_policy_controller' and self._fresh('command', .1)
                    and self._fresh('status', 2.) and self.core.startswith('enabled;')
                    and len(self.node.get_publishers_info_by_topic('/vr/input')) == 1
                    and len(self.node.get_publishers_info_by_topic(
                        '/remote_policy_controller/command')) == 1):
                return True, '遥操已经开启；按住左 X / 右 A 跟随，松开保持'
            if active == 'remote_policy_controller':
                raise RuntimeError('现有遥操的命令或开启状态已失效，先停止；请再次点击 START')
            self._wait_start_input(required=active)
            self._start_progress('手柄已准备好，正在缓慢接管机器人当前位置…')
            loaded = True
            load_attempted = True
            ok, message = self.control('load')
            load_attempted = False
            if not ok:
                raise RuntimeError(message)
            self._wait_start_standby()
            self._wait_start_input(required='standby_controller')
            self._verify_motion_feedback()
            # Enable checks the measured START pose; the fresh hold stream is
            # separately checked against its nearest legal command targets.
            self.starting = False
            remote_attempted = True
            ok, message = self._remote()
            if not ok:
                # A last-moment tracking loss can still reject _remote before
                # enable(True). This START ends rather than silently retrying.
                remote_attempted = False
                raise RuntimeError(message)
            self._start_progress('遥操已开启：按住左 X / 右 A 跟随，松开保持。')
            return True, '遥操已开启；按住左 X / 右 A 跟随，松开保持'
        except RuntimeError as exc:
            powered = (loaded or self.controller in (
                'standby_controller', 'remote_policy_controller') or any(
                    self.controllers.get(name) == 'active' for name in (
                        'standby_controller', 'remote_policy_controller')))
            if powered and not remote_attempted and not load_attempted:
                try:
                    self._damp()
                except RuntimeError as rollback:
                    raise RuntimeError(f'{exc}；阻尼回退失败：{rollback}') from exc
                raise RuntimeError(f'{exc}；已停止接入并回到阻尼，需要继续时再次点击 START') from exc
            raise

    def control(self, action):
        if action not in ('pause', 'damp'):
            self._cancel_guard()
        if self.mode == 'simulation':
            if action not in ('pause', 'resume', 'reset'):
                raise RuntimeError('未知仿真操作')
            self._verify_core()
            if action == 'reset':
                response = self._call(Trigger, '/vr_teleop/reset_simulation', Trigger.Request())
                return response.success, response.message
            return self._enable(action == 'resume')
        if action not in ('pause', 'resume', 'damp', 'load', 'remote', 'start'):
            raise RuntimeError('真机不支持仿真复位；点击 START 接入遥操')
        if action in ('pause', 'damp'):
            return self._damp()
        if action == 'remote':
            return self._remote()
        if action == 'start':
            return self._start()
        if action == 'load':
            try:
                # The mainline stack starts in ZERO_TORQUE. One explicit LOAD
                # request first stops any VR command and confirms DAMPING.
                self._damp()
                self._cancel_guard()
                self._refresh_robot(force=True)
                self._verify_load()
                self.standby_finished = False
                self.standby_after_load = self.node.get_clock().now().nanoseconds
                self._fsm('load', 'standby_controller',
                          before_send=self._verify_load)
                return True, '原位接管已激活，请等待保持力矩缓慢建立后接入 VR'
            except RuntimeError as exc:
                try:
                    self._damp()
                except RuntimeError as rollback:
                    raise RuntimeError(f'{exc}；阻尼回退失败：{rollback}') from exc
                raise RuntimeError(f'{exc}；已回到 DAMPING') from exc
        if action == 'resume':
            self._verify_core()
            self._refresh_robot(force=True)
            self._verify_robot('remote_policy_controller')
            self._released_input()
            return self._enable(True)
        raise RuntimeError('真机只支持 LOAD、接入 VR 和阻尼；不支持仿真复位')

    def shutdown_hardware(self, timeout=3.0):
        if self.mode == 'hardware':
            self._damp(timeout, allow_absent=True)

    def close(self):
        if self.executor is not None:
            self.executor.shutdown(timeout_sec=0.5)
            self.executor = None
        if self.node is not None:
            self.node.destroy_node()
            self.node = None
        self.context.try_shutdown()
