"""Operator controls for the MIT protocol of lite_motor_controller's lite_bridge."""

import math
import time

from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from robstride_msgs.msg import MotionCommand, SafetyStatus
from robstride_msgs.srv import GetBridgeStatus, SetMode, SetSource
from std_msgs.msg import String
from std_srvs.srv import Trigger

from vr_monitor import RosMonitor, format_status


MODES = {0: 'zero_torque_controller', 1: 'hold_controller', 2: 'tracking_controller'}
COMMAND_TOPIC = '/lite_bridge/motion_command'


class BridgeMonitor(RosMonitor):
    """The VR core owns commands and ramp timing. The monitor owns bridge handover."""

    def configure(self, *, driver_sources=(), **kwargs):
        super().configure(**kwargs)
        self.driver_sources = set(driver_sources)

    def _subscribe_controller(self):
        latched = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.phase = 'disabled'
        self.bridge = None
        self.engaged = False
        self.node.create_subscription(String, '/vr_teleop/hardware_phase', self._phase, latched)
        self.node.create_subscription(MotionCommand, COMMAND_TOPIC, self._motion_command,
                                      qos_profile_sensor_data)
        self.node.create_subscription(SafetyStatus, '/safety_status', self._safety, latched)

    def _phase(self, message):
        self.phase = message.data

    def _motion_command(self, msg):
        if msg.source != 'teleop':
            return
        self._receive('command', msg.header.stamp, 0.15)
        arrays = (msg.velocity, msg.effort, msg.kp, msg.kd)
        if (msg.mode != MotionCommand.MODE_MIT or set(msg.joint_names) != set(self.joints)
                or not self._positions_valid(msg.joint_names, msg.position)
                or any(len(v) != len(self.joints) or not all(map(math.isfinite, v))
                       for v in arrays)
                or any(x < 0 for v in (msg.kp, msg.kd) for x in v)):
            self.samples['command'] = None
        if self.samples.get('command'):
            self.command_stamps.append(self.samples['command'][2])
            self.command_positions = dict(zip(msg.joint_names, msg.position))
            self.zero_command = all(x == 0.0 for v in arrays for x in v)

    def _refresh_robot(self, timeout=0.5, force=False):
        if not force and self.bridge and time.monotonic() - self.robot_checked < .3:
            return
        self.bridge = None
        nodes = self.node.get_node_names_and_namespaces()
        if nodes.count(('lite_bridge', '/')) != 1 or nodes.count(('controller_manager', '/')) != 1:
            raise RuntimeError('等待唯一的 lite_bridge 与 controller_manager')
        response = self._call(GetBridgeStatus, '/lite_bridge/get_status',
                              GetBridgeStatus.Request(), timeout=timeout)
        if not response.ok:
            raise RuntimeError(response.message)
        self.bridge = response
        self.controller = response.active_controller
        self.robot_checked = time.monotonic()

    def _verify_robot(self, required=None, **kwargs):
        state = self.bridge
        if (not state or state.protocol != SetMode.Request.PROTOCOL_MIT or not state.controller_active
                or MODES.get(state.mode) != state.active_controller
                or not (state.tracking_loaded and state.hold_loaded)
                or 'teleop' not in state.source_names or set(state.joint_names) != set(self.joints)):
            raise RuntimeError('MIT 控制器、teleop 数据源或桥层关节清单尚未就绪')
        if required and state.active_controller != required:
            raise RuntimeError(f'需要 {required}，当前为 {state.active_controller}')
        if not self.driver_sources or not self.driver_sources.issubset(self.safety):
            raise RuntimeError('等待左右 CAN 驱动的安全状态')
        if state.safety_level or any(self.safety[source] for source in self.driver_sources):
            raise RuntimeError('电机驱动报告异常，请检查 CAN 与电机状态')
        self._verify_motion_feedback()
        return state.active_controller

    def motion_ready(self):
        try:
            self._refresh_robot()
            self._verify_robot()
            return True
        except RuntimeError:
            return False

    def _guard(self, buttons=None):
        self._cancel_guard()
        self._refresh_robot()
        self._verify_robot()
        if self._core_count() != 1 or len(self.node.get_publishers_info_by_topic('/vr/input')) != 1:
            raise RuntimeError('需要唯一的 VR 核心与头显输入')
        endpoints = self.node.get_publishers_info_by_topic(COMMAND_TOPIC)
        if (len(endpoints) != 1 or endpoints[0].node_name != 'vr_teleop'
                or endpoints[0].node_namespace != '/'):
            raise RuntimeError('需要本次 VR 核心作为唯一的运动命令发布者')
        if buttons is not None:
            self._released_input()
            if self.button_events != buttons:
                raise RuntimeError('接入过程中检测到按键，请松开后重新 START')

    def _set_mode(self, mode, before_send=None):
        req = SetMode.Request(protocol=SetMode.Request.PROTOCOL_MIT, mode=mode)
        response = self._call(SetMode, '/lite_bridge/set_mode', req, timeout=16.,
                              before_send=before_send)
        if (not response.ok or response.actual_protocol != req.protocol or response.actual_mode != mode
                or not response.controller_active or response.active_controller != MODES[mode]):
            raise RuntimeError('桥层未确认模式切换：' + response.message)
        self.bridge = None

    def _source(self, lock):
        req = SetSource.Request(source='teleop' if lock else '',
                                mode=SetSource.Request.MODE_LOCK if lock else SetSource.Request.MODE_AUTO)
        reply = self._call(SetSource, '/lite_bridge/set_source', req)
        if lock:
            confirmed = (reply.source_online and reply.active_source == 'teleop'
                         and reply.manual_override == 'teleop')
        else:
            confirmed = not reply.manual_override
        if not reply.ok or not confirmed:
            raise RuntimeError('桥层未确认数据源：' + reply.message)

    def _tracking(self):
        if (self.bridge.mode != 2 or self.bridge.active_source != 'teleop'
                or self.bridge.manual_override != 'teleop' or self.bridge.arbitration_state != 1):
            raise RuntimeError('桥层未确认 TRACKING 由 teleop 独占')

    def _wait_for(self, predicate, timeout, message, guard):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.spin(.015)
            guard()
            if predicate():
                return
        raise RuntimeError(message)

    def _start(self):
        if self.engaged:
            try:
                self._guard()
                self._tracking()
                if self.phase != 'active' or not self._fresh('command', .15):
                    raise RuntimeError('先前的跟随已失效')
            except RuntimeError:
                self._damp()
                raise
            return True, '遥操已开启'
        self._verify_core()
        self._refresh_robot(force=True)
        self._verify_robot()
        if self.bridge.mode == 2:
            self._damp()
            raise RuntimeError('已将先前的 TRACKING 切回阻尼，请核对姿态后重新 START')
        self.start_recovery_names = ()
        self._wait_start_input(required=self.controller)
        buttons = self.button_events

        def guard():
            self._guard(buttons)

        try:
            self._set_mode(1, guard)
            self._start_progress('正在确认实测姿态与零增益命令…')
            after = self.node.get_clock().now().nanoseconds
            self._enable(True, before_send=guard)

            def prepared():
                return (self.phase == 'prepared' and len(self.command_stamps) == 2
                        and self.command_stamps[0] > after and self._fresh('command', .15)
                        and self.zero_command and self._hold_matches_actual())

            self._wait_for(prepared, 2., '未收到与实测姿态一致的零增益命令', guard)
            self._source(True)

            def switch_guard():
                guard()
                self._check_start_recovery(path=True)
                if not prepared():
                    raise RuntimeError('零增益起点已失效')

            self._set_mode(2, switch_guard)

            def ramp_guard():
                guard()
                self._check_start_recovery()
                self._tracking()
                if not self._fresh('command', .15):
                    raise RuntimeError('未收到连续的遥操命令')

            self._refresh_robot(force=True)
            response = self._call(Trigger, '/vr_teleop/start_ramp', Trigger.Request(),
                                  before_send=ramp_guard)
            if not response.success:
                raise RuntimeError(response.message)
            started = time.monotonic()

            def ramp_complete():
                if self.phase == 'disabled':
                    raise RuntimeError('VR 核心已中止接入')
                elapsed = time.monotonic() - started
                self._start_progress(f'正在缓慢接入遥操：{min(100, int(elapsed * 20))}%')
                return self.phase == 'active'

            self._wait_for(ramp_complete, 8., '五秒缓升未获得 VR 核心完成确认', ramp_guard)
            self.engaged = True
            return True, '遥操已开启；按住左 X / 右 A 跟随，松开保持'
        except RuntimeError as exc:
            try:
                self._damp()
            except RuntimeError as cleanup:
                raise RuntimeError(f'{exc}；回退阻尼未确认：{cleanup}') from exc
            raise

    def _damp_uninterrupted(self, timeout, allow_absent):
        self.engaged = False
        errors = []
        # Select the drive's pure damping controller even if the VR node has already exited.
        def disable_core():
            if allow_absent and self._core_count() == 0:
                return
            self._verify_core()
            self._enable(False)

        for action in (lambda: self._set_mode(1), disable_core,
                       lambda: self._source(False)):
            try:
                action()
            except RuntimeError as exc:
                errors.append(str(exc))
        if errors:
            raise RuntimeError('；'.join(errors))
        return True, '遥操已停止，桥层已确认阻尼'

    def control(self, action):
        if action in ('damp', 'pause'):
            return self._damp()
        if action == 'start':
            return self._start()
        raise RuntimeError('真机支持 START 与停止跟随')

    def status(self):
        base = format_status(self.left, self.right, self.core, self._fresh('vr', .15),
                             self._fresh('preview', .5), self._fresh('status', 2.))
        try:
            if self.engaged:
                self._guard()
                self._tracking()
                if self.phase != 'active' or not self._fresh('command', .15):
                    raise RuntimeError('VR 跟随状态或指令流已中断')
            else:
                self._refresh_robot()
                self._verify_robot()
            return base + '｜真机：' + {'disabled': '等待 START', 'prepared': '准备接入',
                                       'ramping': '五秒缓升', 'active': '遥操已接入'}.get(self.phase, self.phase)
        except RuntimeError as exc:
            if self.engaged:
                self._damp()
            return base + '｜真机：' + str(exc)
