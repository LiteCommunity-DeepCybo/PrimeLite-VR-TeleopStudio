"""ROS 2 VR input to the Lite motion bridge and isolated RViz preview."""

from dataclasses import replace
import math
import time

from bar_msgs.msg import VRState
from bar_teleop_ik.collision import FullBodyCollision
from bar_teleop_ik.kinematics import KinematicChain
from bar_teleop_vr.diagnostics import IKDiagnostics, StatusLogLimiter
from bar_teleop_vr.feedback import HardwareFeedback
from bar_teleop_vr.follow_target_tf import follow_target_transforms
from bar_teleop_vr.recovery import RECOVERABLE_STOPS, SimulationRecovery, StopKind
from bar_teleop_vr.safety import ARM_SUFFIXES, Hand, JOINTS, Settings, SIDES, TeleopEngine
from control_msgs.msg import DynamicJointState
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from robstride_msgs.msg import MotionCommand
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage


#: Per-joint arm MIT gains, ported from the original Lite-teleop program's
#: ``calibrations/arm_gains_gravcomp.json``. The original ran the arm at
#: kp 35..90; the flat kp=20 this port started with left a gravity-loaded arm
#: several degrees short of every target, which made a staged return unable to
#: satisfy its own arrival band. ``stiffness``/``damping`` remain as fallbacks
#: for any call site that does not set the per-joint values.
ARM_GAIN_DEFAULTS = {
    'shoulder_pitch': (90.0, 5.0),
    'shoulder_roll': (70.0, 4.0),
    'shoulder_yaw': (45.0, 3.0),
    'elbow_pitch': (70.0, 4.0),
    'wrist_yaw': (35.0, 2.0),
    'wrist_roll': (35.0, 2.0),
    'wrist_pitch': (35.0, 2.0),
}


HARDWARE_RAMP_SECONDS = 5.0


class VRTeleop(Node):
    def __init__(self, **node_options):
        super().__init__('vr_teleop', **node_options)
        readonly = ParameterDescriptor(read_only=True)

        def param(name, default):
            return self.declare_parameter(name, default, descriptor=readonly).value

        mode = param('mode', 'preview')
        if mode not in ('preview', 'simulation', 'hardware', 'policy'):
            raise ValueError('mode must be preview, simulation, policy or hardware')
        self.hardware = mode in ('hardware', 'policy')
        self.direct_hardware = mode == 'hardware'
        self.policy_target_pub = (self.create_publisher(TFMessage, 'vr/policy_follow_targets', 1)
                                  if mode == 'policy' else None)
        self.simulation = mode == 'simulation'
        device = param('device', 'pico')
        if device not in ('pico', 'quest'):
            raise ValueError('device must be pico or quest')
        self.simulation_auto_enable = bool(param('simulation_auto_enable', True))
        self._simulation_auto_enable_pending = self.simulation and self.simulation_auto_enable
        self._simulation_reset_stamp = 0
        self._simulation_initial_positions = None
        robot_description = param('robot_description', '')
        if not robot_description.strip():
            raise ValueError('robot_description is required; use vr.launch.py')
        names = param('joint_names', list(JOINTS))
        base_link = param('base_link', 'world_root')
        ik_backend = param('ik_backend', 'lite_differential')
        self._follow_base_link = base_link
        chains = {
            side: KinematicChain(
                robot_description, base_link,
                param(f'{side}_tip', f'{side}_gripper_tip_middle_link'),
                [f'{side}_{suffix}' for suffix in ARM_SUFFIXES],
                tracking_backend=ik_backend)
            for side in SIDES
        }
        if any(not chain.ik_supported for chain in chains.values()):
            raise ValueError('MoveIt KDL could not initialize both configured arm chains')
        self.rate = float(param('publish_rate_hz', 50.0))
        if not math.isfinite(self.rate) or not 30.0 <= self.rate <= 200.0:
            raise ValueError(
                'publish_rate_hz must be in [30, 200] for the 100 ms controller watchdog')
        cfg = Settings(**{name: float(param(name, default))
                          for name, default in vars(Settings()).items()})
        simulation_values = {}
        for field, default, minimum, maximum in (
                ('max_joint_speed', 3.1, .05, math.pi),
                ('filter_tau_s', .01, .005, 1.),
                ('max_translation_speed', 1.5, .05, 2.),
                ('max_rotation_speed', 7., .1, 10.),
                ('max_return_joint_speed', 3.0, .05, math.pi),
                ('return_acceleration', 4., .1, 10.),
                ('return_duration_s', 3., 1., 30.)):
            name = 'simulation_' + field
            value = float(param(name, default))
            if not math.isfinite(value) or not minimum <= value <= maximum:
                raise ValueError(f'{name} must be in [{minimum}, {maximum}]')
            simulation_values[field] = value
        if self.simulation:
            # Reserve at least half a nominal timer period for input and output.
            cfg = replace(cfg, **simulation_values,
                          return_planning_budget_s=min(.01, .5 / self.rate))
        # Tracking steps must be checked in the complete body configuration:
        # joint limits alone do not prevent a forearm entering the torso.
        # The original staged return remains a separate, non-certified path.
        collision_checker = FullBodyCollision(robot_description, names)
        self.engine = TeleopEngine(chains, names, hardware=self.hardware, settings=cfg,
                                   collision_checker=collision_checker,
                                   posture_device=device)
        self.hardware_feedback = HardwareFeedback(names, cfg.state_timeout_s)
        self.hardware_effort = None
        # Display is a separate consumer of authenticated CAN feedback. A
        # calibration/limit fault must not erase the measured robot from RViz,
        # and showing a measured pose must never make it eligible for control.
        self._hardware_display = None
        self._simulation_recovery = SimulationRecovery(cfg.input_timeout_s)
        gripper_gains = {key: float(param(key, default)) for key, default in (
            ('gripper_stiffness', 20.0), ('gripper_damping', 2.0))}
        arm_gains = {suffix: (float(param(f'arm_stiffness_{suffix}', kp)),
                              float(param(f'arm_damping_{suffix}', kd)))
                     for suffix, (kp, kd) in ARM_GAIN_DEFAULTS.items()}
        if any(not math.isfinite(value) or value < 0
               for value in [*gripper_gains.values(),
                             *(item for pair in arm_gains.values() for item in pair)]):
            raise ValueError('MIT gains must be finite and nonnegative')
        self.stiffness = [
            gripper_gains['gripper_stiffness'] if name.endswith('_gripper')
            else arm_gains[name.split('_', 1)[1]][0] for name in names]
        self.damping = [
            gripper_gains['gripper_damping'] if name.endswith('_gripper')
            else arm_gains[name.split('_', 1)[1]][1] for name in names]
        self.last_input_stamp = 0
        self.last_state_stamp = 0
        self.input_frame = None
        self.last_status = None
        self.last_status_time = -math.inf
        self.status_log_limiter = StatusLogLimiter()
        self.diagnostics = IKDiagnostics(time.monotonic())
        preview_topic = param('preview_topic', 'vr/preview_joint_states')
        joint_states_topic = param('joint_states_topic', 'lite/joint_states')
        dynamic_topic = param('dynamic_joint_states_topic', 'lite/dynamic_joint_states')
        command_topic = param('command_topic', 'lite_bridge/motion_command')
        if self.hardware:
            # Namespace expansion alone misses aliases introduced by ROS remaps.
            # Compare the same final names used when creating these endpoints.
            feedback_name = self.resolve_topic_name(joint_states_topic)
            preview_name = self.resolve_topic_name(preview_topic)
            if feedback_name == preview_name:
                self.destroy_node()
                raise ValueError(
                    'Hardware feedback and preview must resolve to different topics; '
                    f'both resolve to {feedback_name!r}')
            if self.resolve_topic_name(dynamic_topic) in (feedback_name, preview_name):
                self.destroy_node()
                raise ValueError('Hardware dynamic feedback must resolve to its own topic')
        self.status_pub = self.create_publisher(String, 'vr/status', 1)
        self.preview_pub = self.create_publisher(
            JointState, preview_topic, 1)
        self.follow_tf_pub = self.create_publisher(TFMessage, 'vr_preview/tf', 100)
        self.command_pub = None
        if self.direct_hardware:
            self.command_pub = self.create_publisher(
                MotionCommand, command_topic,
                QoSProfile(depth=1))
            self._ramp_started = None
            self.hardware_phase = None
            self.phase_pub = self.create_publisher(
                String, '~/hardware_phase', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self._set_phase('disabled')
            self.create_service(Trigger, '~/start_ramp', self.on_start_ramp)
        if self.hardware:
            self.create_subscription(
                DynamicJointState, dynamic_topic,
                self.on_dynamic_joint_state, qos_profile_sensor_data)
            self.engine.status = 'waiting for fresh hardware DynamicJointState with CAN metadata'
        else:
            defaults = {
                'left_shoulder_pitch': 0.3, 'left_shoulder_roll': -math.radians(80.0),
                'left_elbow_pitch': -1.7, 'left_wrist_yaw': -0.7,
                'left_wrist_pitch': 0.3,
                'right_shoulder_pitch': 0.3, 'right_shoulder_roll': math.radians(80.0),
                'right_elbow_pitch': 1.7, 'right_wrist_yaw': 0.7,
                'right_wrist_pitch': -0.3,
            }
            initial = param('preview_positions', [defaults.get(name, 0.0) for name in names])
            if not self.engine.update_state(names, initial, time.monotonic()):
                raise ValueError(f'invalid preview_positions: {self.engine.status}')
            if self.simulation:
                self._simulation_initial_positions = self.engine.state.copy()
        self.create_subscription(
            VRState, param('input_topic', 'vr/input'), self.on_input,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_service(SetBool, '~/enable', self.on_enable)
        if self.simulation:
            self.create_service(Trigger, '~/reset_simulation', self.on_reset_simulation)
        # Do not allow hardware configurations to silently bypass explicit arming.
        if bool(param('enabled', False)):
            self.get_logger().warn('enabled:=true ignored; arm using ~/enable after fresh input')
        self.create_timer(1.0 / self.rate, self.tick)
        if self._simulation_auto_enable_pending:
            self.engine.status = (
                'simulation waiting for tracked VR with X/A/Y/B/Trigger/Grip released')
        self.get_logger().info(
            f'VR {mode}: {len(names)} joints; '
            + (self.engine.status if self._simulation_auto_enable_pending
               else 'disabled. Release X/A/Y/B then call ~/enable.'))
        self.get_logger().info(f'IK tracking backend: {ik_backend}')
        self.get_logger().info(
            f'Effective response: follow={cfg.max_joint_speed:g} rad/s, '
            f'filter={cfg.filter_tau_s:g} s, '
            f'return<={min(cfg.max_joint_speed, cfg.max_return_joint_speed):g} rad/s, '
            f'return_acceleration={cfg.return_acceleration:g} rad/s², '
            f'Cartesian={cfg.max_translation_speed:g} m/s, {cfg.max_rotation_speed:g} rad/s')
        # Record the staged-return acceptance and the arm gains actually in
        # force. These decide whether Y/B can complete on a real arm, so a log
        # that omits them cannot be used to size a homing failure.
        self.get_logger().info(
            'Return acceptance: '
            f'stage={math.degrees(cfg.return_arrival_tolerance_rad):g} deg at '
            f'{math.degrees(cfg.return_arrival_velocity_tolerance_rad_s):g} deg/s, '
            f'final={math.degrees(cfg.return_final_tolerance_rad):g} deg at '
            f'{math.degrees(cfg.return_final_velocity_tolerance_rad_s):g} deg/s, '
            f'stall={cfg.return_stall_timeout_s:g} s after '
            f'{cfg.return_stall_grace_s:g} s, '
            f'phase_timeout={cfg.return_phase_timeout_s:g} s, '
            f'final_timeout={cfg.return_final_timeout_s:g} s')
        self.get_logger().info(
            'Arm gains (kp/kd): ' + ', '.join(
                f'{name}={self.stiffness[index]:g}/{self.damping[index]:g}'
                for index, name in enumerate(self.engine.names)
                if not name.endswith('_gripper')))
        self.get_logger().info(
            f'Posture preference: {device}, weight={cfg.ik_posture_weight:g}, '
            f'swivel left/right={cfg.elbow_swivel_left:g}/{cfg.elbow_swivel_right:g} deg '
            '(controller poses only; no human elbow measurement)')
        if self.hardware:
            self.get_logger().info(
                'RViz shows measured hardware feedback, including invalid calibrated poses; '
                'visibility does not confirm calibration or permit motion. '
                'Missing/stale feedback is never filled with zeros or command targets.')

    #: Source-stamp verdicts. Only an empty verdict means "fresh, in order".
    STAMP_MISSING = 'missing'
    STAMP_DUPLICATE = 'duplicate'
    STAMP_STALE = 'stale'
    STAMP_FUTURE = 'future'

    def stamp_verdict(self, stamp, timeout, previous):
        """Classify one source stamp; the caller decides how to react.

        A duplicate or reordered packet is ordinary transport behaviour and
        must not latch a nonrecoverable fault: PICO derives its header stamp
        from local receipt time, so a backward step is expected whenever the
        two controllers are received with different ages. The freshness
        watchdogs in update_input/step stay the authority on a source that
        really stopped, and they hold the last command until they expire.
        """
        source = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = (self.get_clock().now().nanoseconds - source) / 1e9
        if source <= 0:
            return source, self.STAMP_MISSING, age
        if source <= previous:
            return source, self.STAMP_DUPLICATE, age
        if age > timeout:
            return source, self.STAMP_STALE, age
        if age < -0.05:
            return source, self.STAMP_FUTURE, age
        return source, '', age

    def stamp_valid(self, stamp, timeout, previous):
        source, verdict, age = self.stamp_verdict(stamp, timeout, previous)
        return source, verdict == '', age

    def on_joint_state(self, msg):
        # Kept as an explicit compatibility boundary for direct callers: a JSB
        # heartbeat cannot authenticate the age of a cached motor sample.
        if self.hardware:
            return False
        return self._on_legacy_joint_state(msg)

    def _on_legacy_joint_state(self, msg):
        stamp, verdict, age = self.stamp_verdict(
            msg.header.stamp, self.engine.cfg.state_timeout_s, self.last_state_stamp)
        if verdict:
            self.engine.state_time = -math.inf
            if self.engine.enabled:
                self.engine.disable('stale or out-of-order joint feedback')
            return
        self.last_state_stamp = stamp
        self.engine.update_state(msg.name, msg.position, time.monotonic() - max(0.0, age),
                                 velocities=msg.velocity)

    def on_dynamic_joint_state(self, msg):
        if not self.hardware:
            return False
        stamp, verdict, age = self.stamp_verdict(
            msg.header.stamp, self.engine.cfg.state_timeout_s, self.last_state_stamp)
        if verdict:
            self.engine.state_time = -math.inf
            self.hardware_effort = None
            self._hardware_display = None
            # A cached, replayed or reordered sample is never shown as fresh
            # measured data. Only a running engine needs the explicit stop:
            # before arming, tick() keeps reporting bringup readiness instead of
            # latching a FAULT whose text would then never clear, and enable()
            # already refuses to arm from expired feedback.
            if self.engine.enabled:
                self.engine.disable(
                    'stale or out-of-order hardware feedback; release and reenable')
            return False
        self.last_state_stamp = stamp
        try:
            snapshot = self.hardware_feedback.accept(
                msg, now=time.monotonic(), source_age_s=max(0.0, age))
        except (ValueError, TypeError, AttributeError) as exc:
            self.engine.disable(f'invalid hardware feedback: {exc}')
            self.engine.state_time = -math.inf
            self.hardware_effort = None
            self._hardware_display = None
            return False
        self._hardware_display = snapshot
        accepted = self.engine.update_state(
            snapshot.names, snapshot.positions, snapshot.acquired_at,
            velocities=snapshot.velocities)
        self.hardware_effort = snapshot.efforts if accepted else None
        return accepted

    def on_input(self, msg):
        # Subscription callbacks can run before the overdue watchdog timer.
        # Classify the observed outage first, so a reconnect's cached first
        # packet cannot accidentally turn an ordinary timeout into a hard fault.
        if (self.simulation and self.simulation_auto_enable and self.engine.enabled
                and time.monotonic() - self.engine.input_time > self.engine.cfg.input_timeout_s):
            self.engine.disable('VR source gap; release and reenable',
                                stop_kind=StopKind.SOURCE_TIMEOUT)
            self._simulation_recovery.reset()
        stamp, verdict, age = self.stamp_verdict(
            msg.header.stamp, self.engine.cfg.input_timeout_s, self.last_input_stamp)
        if verdict:
            self._simulation_recovery.reset()
            # Reconnecting devices may first deliver a cached frame. Reject it
            # without turning an already recoverable stop into a latched fault.
            if (self.simulation and self.simulation_auto_enable and not self.engine.enabled
                    and (self.engine.stop_kind in RECOVERABLE_STOPS or (
                        self.engine.stop_kind == StopKind.STARTUP
                        and self._simulation_auto_enable_pending))):
                return
            # A cached, reordered or delayed frame is transport behaviour, not
            # a device fault, so it stops through the recoverable source path
            # and never latches a fault the operator cannot clear. A stamp that
            # is absent or from the future is a real fault.
            self.engine.disable(
                'stale, duplicate or out-of-order VR source stamp',
                stop_kind=(StopKind.SOURCE_TIMEOUT
                           if verdict in (self.STAMP_DUPLICATE, self.STAMP_STALE)
                           else StopKind.FAULT))
            self.engine.input_time = -math.inf
            return
        # A queued frame acquired before reset must not rearm the new session.
        if self.simulation and stamp <= self._simulation_reset_stamp:
            return
        self.last_input_stamp = stamp
        if self.input_frame is not None and self.input_frame != msg.header.frame_id:
            self.engine.disable('VR input reference frame changed; release and reenable',
                                stop_kind=StopKind.REFERENCE_CHANGED)
        self.input_frame = msg.header.frame_id
        hands = {}
        try:
            for side in SIDES:
                pose_msg = getattr(msg, f'{side}_pose')
                matrix = np.eye(4)
                tracked = getattr(msg, f'{side}_valid')
                if tracked:
                    position = pose_msg.position
                    quat = pose_msg.orientation
                    xyzw = np.array([quat.x, quat.y, quat.z, quat.w])
                    if not np.isfinite(xyzw).all() or abs(np.linalg.norm(xyzw) - 1.0) > 0.01:
                        raise ValueError(f'invalid {side} quaternion')
                    matrix[:3, :3] = Rotation.from_quat(xyzw).as_matrix()
                    matrix[:3, 3] = [position.x, position.y, position.z]
                hands[side] = Hand(
                    matrix, tracked, getattr(msg, f'{side}_follow'),
                    getattr(msg, f'{side}_reset'), getattr(msg, f'{side}_trigger'),
                    getattr(msg, f'{side}_grip'))
            if (self.direct_hardware and self.engine.enabled and self.hardware_phase in ('prepared', 'ramping')
                    and not self._controls_released(hands)):
                self.engine.disable('release all controls during hardware startup; reenable')
                self._set_phase('disabled')
            accepted = self.engine.update_input(hands, time.monotonic() - max(0.0, age))
            if accepted:
                self._try_simulation_enable()
        except (ValueError, TypeError) as exc:
            self.engine.disable(str(exc))
            self.engine.input_time = -math.inf

    def _try_simulation_enable(self):
        if not self.simulation or not self.simulation_auto_enable or self.engine.enabled:
            return
        hands = self.engine.hands
        released = hands is not None and not any(
            hand.follow or hand.reset or hand.trigger >= 0.5 or hand.grip >= 0.5
            for hand in hands.values())
        tracked = hands is not None and any(hand.valid for hand in hands.values())
        now = time.monotonic()
        startup = (self._simulation_auto_enable_pending
                   and self.engine.stop_kind == StopKind.STARTUP)
        if not (startup and released and tracked):
            if not self._simulation_recovery.observe(
                    now=now, source_time=self.engine.input_time,
                    stop_kind=self.engine.stop_kind,
                    stop_generation=self.engine.stop_generation,
                    tracked=tracked, released=released):
                if self.engine.stop_kind in RECOVERABLE_STOPS:
                    self.engine.status = (
                        'simulation recovering; restore tracking and release '
                        'X/A/Y/B/Trigger/Grip for 0.3 s')
                return
        success, _ = self.engine.enable(now)
        if success:
            self._simulation_auto_enable_pending = False
            self._simulation_recovery.reset()
            self.get_logger().info(
                'simulation started; hold X/A to follow' if startup else
                'simulation recovered after 0.3 s of neutral tracked input; hold X/A to follow')

    @staticmethod
    def _controls_released(hands):
        return hands and all(not (hand.follow or hand.reset or hand.trigger >= .5 or hand.grip >= .5)
                             for hand in hands.values())

    def _set_phase(self, phase):
        if phase == 'disabled':
            self._ramp_started = None
        if self.hardware_phase != phase:
            self.hardware_phase = phase
            self.phase_pub.publish(String(data=phase))

    def on_start_ramp(self, request, response):
        now = time.monotonic()
        if not self.engine.enabled or self.hardware_phase != 'prepared':
            response.message = 'hardware must be prepared before starting the gain ramp'
        elif (now - self.engine.state_time > self.engine.cfg.state_timeout_s
              or now - self.engine.input_time > self.engine.cfg.input_timeout_s
              or not self._controls_released(self.engine.hands)):
            self.engine.disable('hardware startup lost feedback or neutral input')
            self._set_phase('disabled')
            response.message = self.engine.status
        else:
            self.engine.command = self.engine.state.copy()
            self._ramp_started = now
            self._set_phase('ramping')
            response.success, response.message = True, 'started five-second hardware gain ramp'
        return response

    def on_enable(self, request, response):
        if request.data:
            if self.direct_hardware and self.engine.enabled:
                response.message = 'hardware already prepared or active; disable before rearming'
                return response
            if self.hardware and not self._controls_released(self.engine.hands):
                response.message = 'release X/A/Y/B/Trigger/Grip before enabling hardware'
                return response
            response.success, response.message = self.engine.enable(time.monotonic())
            if response.success:
                if self.direct_hardware:
                    self._set_phase('prepared')
                    response.message = 'hardware prepared; waiting for tracking and start_ramp'
                self._simulation_auto_enable_pending = False
        else:
            self._simulation_auto_enable_pending = False
            self._simulation_recovery.reset()
            self.engine.disable('disabled by operator', stop_kind=StopKind.MANUAL)
            if self.direct_hardware:
                self._set_phase('disabled')
            response.success, response.message = True, self.engine.status
        return response

    def on_reset_simulation(self, request, response):
        if not self.simulation:
            response.success, response.message = False, 'reset is only available in simulation'
            return response
        self._simulation_reset_stamp = self.get_clock().now().nanoseconds
        old = self.engine
        old.disable('simulation reset', stop_kind=StopKind.MANUAL)
        self.engine = TeleopEngine(old.chains, old.names, hardware=False, settings=old.cfg,
                                   posture_device=old.posture_device,
                                   collision_checker=old.collision_checker)
        self._simulation_recovery.reset()
        self.engine.update_state(
            old.names, self._simulation_initial_positions, time.monotonic())
        # Keep last_input_stamp to reject replay, but accept a new reference frame.
        self.input_frame = None
        self._simulation_auto_enable_pending = self.simulation_auto_enable
        self.engine.status = (
            'simulation reset; waiting for new tracked VR with X/A/Y/B/Trigger/Grip released'
            if self._simulation_auto_enable_pending
            else 'simulation reset; disabled; call ~/enable after new VR input')
        self.get_logger().info(self.engine.status)
        response.success, response.message = True, self.engine.status
        return response

    def tick(self):
        now = time.monotonic()
        try:
            gain_scale = 1.0
            if self.direct_hardware and self.engine.enabled and self.hardware_phase in ('prepared', 'ramping'):
                # Track the measured pose at zero gain, bounded by the URDF.
                # Once tracking is authorized, hold that target while impedance rises.
                self.engine.telemetry = {}
                self.engine.last_tick = now
                if self.hardware_phase == 'prepared':
                    gain_scale = 0.0
                    q = self.engine.state.copy()
                else:
                    gain_scale = min(1.0, max(0., (now - self._ramp_started) / HARDWARE_RAMP_SECONDS))
                    q = self.engine.command.copy()
            else:
                q = self.engine.step(now)
        except (ValueError, RuntimeError) as exc:
            self.engine.disable(f'MoveIt solve failed: {exc}; release and reenable')
            q = None
        # A solver timeout is a search budget, not a real-time guarantee. Recheck
        # freshness after the native call so an overrun cannot refresh MIT's TTL.
        completed = time.monotonic()
        source_expired = completed - self.engine.input_time > self.engine.cfg.input_timeout_s
        feedback_expired = (self.hardware and
                            completed - self.engine.state_time > self.engine.cfg.state_timeout_s)
        if q is not None and (source_expired or feedback_expired):
            self.engine.disable(
                'input or feedback expired during IK; release and reenable',
                stop_kind=StopKind.FAULT if feedback_expired else StopKind.SOURCE_TIMEOUT)
            q = None
        if self.direct_hardware and not self.engine.enabled:
            self._set_phase('disabled')
        stamp = self.get_clock().now().to_msg()
        if q is not None and self.command_pub is not None:
            msg = MotionCommand()
            msg.source = 'teleop'
            msg.mode = MotionCommand.MODE_MIT
            msg.timeout_ms = 100.0
            msg.header.stamp = stamp
            msg.joint_names = self.engine.names
            msg.position = q.tolist()
            msg.velocity = [0.0] * len(q)
            msg.effort = [0.0] * len(q)
            msg.kp = [value * gain_scale for value in self.stiffness]
            msg.kd = [value * gain_scale for value in self.damping]
            self.command_pub.publish(msg)
            if self.hardware_phase == 'ramping' and gain_scale == 1.0:
                self._set_phase('active')
        # Hardware diagnostics show the actual complete, finite CAN snapshot,
        # including out-of-range positions that the motion engine rejects. Do
        # not substitute command targets, clamp positions or fabricate missing
        # joints: any of those could disguise a calibration/feedback fault.
        if self.hardware:
            snapshot = self._hardware_display
            display = (snapshot.positions if snapshot is not None
                       and completed - snapshot.acquired_at <= self.engine.cfg.state_timeout_s
                       else None)
        else:
            # Simulation state remains visible while disabled, including faults.
            display = q if q is not None else self.engine.state
        if display is not None:
            msg = JointState()
            msg.header.stamp = stamp
            if self.hardware:
                msg.header.frame_id = 'hardware_measured_diagnostic'
            msg.name = self.engine.names
            msg.position = list(display)
            self.preview_pub.publish(msg)
            if not self.hardware and q is not None:
                self.engine.state = q.copy()
        # Show the same robot-space goals used by the solver. A target may lead
        # the measured hand when speed/reachability limits apply. Never infer
        # these goals from raw device TF, or publish a stale/disabled IK result.
        if q is not None and self.engine.enabled:
            target_tf = follow_target_transforms(
                self.engine.telemetry, self._follow_base_link, stamp)
            if target_tf.transforms:
                self.follow_tf_pub.publish(target_tf)
            if self.policy_target_pub is not None:
                accepted = {side: sample for side, sample in self.engine.telemetry.items()
                            if sample.get('accepted')}
                policy_tf = follow_target_transforms(accepted, self._follow_base_link, stamp)
                if policy_tf.transforms:
                    self.policy_target_pub.publish(policy_tf)
        # Successful feedback callbacks update the measured state, while an
        # unarmed engine deliberately never enters the following state machine.
        # Refresh only the initial waiting text here; retaining the constructor
        # text would incorrectly report missing CAN metadata after valid data
        # arrived. Do not overwrite manual stops or latched fault diagnostics.
        if (self.hardware and not self.engine.enabled
                and self.engine.stop_kind == StopKind.STARTUP):
            self.engine.status = (
                'hardware feedback ready; disabled; waiting for explicit VR enable'
                if self.engine.state is not None and not feedback_expired
                else 'waiting for fresh hardware DynamicJointState with CAN metadata')
        if self.engine.status != self.last_status or now - self.last_status_time >= 1.0:
            msg = String()
            msg.data = self.engine.status
            self.status_pub.publish(msg)
            if self.status_log_limiter.should_log(self.engine.status, now):
                self.get_logger().info(self.engine.status)
            self.last_status, self.last_status_time = self.engine.status, now
        # Evidence is collected after publishing control and status. Diagnostic
        # formatting or logger failures cannot suppress a command or a fault.
        try:
            self.diagnostics.record(getattr(self.engine, 'telemetry', {}),
                                    tick_ms=(completed - now) * 1000.0)
            summary = self.diagnostics.summary(
                completed, mode='hardware' if self.hardware else (
                    'simulation' if self.simulation else 'preview'), status=self.engine.status)
            if summary is not None:
                self.get_logger().info(summary)
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VRTeleop()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        except Exception:
            # Tearing the context down while the executor is inside a
            # subscription can surface as a native conversion error. That is a
            # shutdown artefact, not a runtime failure, and reporting it as a
            # crashed process hides real faults in the same log.
            if rclpy.ok():
                raise
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except KeyboardInterrupt:
                pass
        if rclpy.ok():
            rclpy.shutdown()
