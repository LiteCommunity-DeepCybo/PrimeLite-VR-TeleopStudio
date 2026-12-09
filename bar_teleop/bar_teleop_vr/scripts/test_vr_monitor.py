"""Monitor freshness and guarded ROS controls without starting hardware or a context."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')
messages = pytest.importorskip('bar_msgs.msg')
if not hasattr(messages, 'VRState'):
    pytest.skip('build and source bar_msgs first', allow_module_level=True)
JointState = pytest.importorskip('sensor_msgs.msg').JointState
String = pytest.importorskip('std_msgs.msg').String
DynamicJointState = pytest.importorskip('control_msgs.msg').DynamicJointState
InterfaceValue = pytest.importorskip('control_msgs.msg').InterfaceValue
spec = importlib.util.spec_from_file_location(
    'tested_vr_monitor', Path(__file__).with_name('vr_monitor.py'))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def endpoint(name='owned', identity=b'owned'):
    return SimpleNamespace(node_name=name, node_namespace='/', endpoint_gid=identity)


@pytest.fixture
def monitor(monkeypatch):
    clock = {'ros': 100_000_000_000, 'mono': 10.0}
    monkeypatch.setattr(module, 'time', SimpleNamespace(monotonic=lambda: clock['mono']))
    node = SimpleNamespace(
        nodes=[('vr_teleop', '/')], publishers=[endpoint()], subscriptions=[], destroyed=[],
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=clock['ros'])))
    node.get_node_names_and_namespaces = lambda: node.nodes
    node.get_publishers_info_by_topic = lambda topic: node.publishers
    node.get_logger = lambda: SimpleNamespace(info=lambda text: None, error=lambda text: None)

    def subscribe(message_type, topic, callback, qos):
        subscription = SimpleNamespace(topic=topic, callback=callback)
        node.subscriptions.append(subscription)
        return subscription

    node.create_subscription = subscribe
    node.destroy_subscription = node.destroyed.append
    value = object.__new__(module.RosMonitor)
    value.node, value.samples, value.last_vr_stamp = node, {}, 0
    value.left = value.right = False
    value.core = ''
    value.configure()
    value.spin = lambda timeout: clock.update(mono=clock['mono'] + timeout)
    return value, clock, node


def receive_ready(monitor):
    value, clock, _ = monitor
    frame = messages.VRState()
    frame.header.stamp.sec = clock['ros'] // 1_000_000_000
    frame.header.stamp.nanosec = clock['ros'] % 1_000_000_000
    frame.left_valid = frame.right_valid = True
    frame.left_pose.orientation.w = frame.right_pose.orientation.w = 1.0
    value._input(frame)
    preview = JointState()
    preview.header.stamp = frame.header.stamp
    preview.name = list(value.joints)
    preview.position = [0.0] * 16
    value._preview(preview)
    value._status(String(data='enabled; hold X/A to follow'))
    assert value.status().startswith('已就绪')
    return frame, preview


def test_ready_requires_received_data_not_only_processes(monitor):
    value, _, _ = monitor
    assert value.status().startswith('等待')
    receive_ready(monitor)
    value._status(String(data='disabled by operator'))
    assert value.status().startswith('等待')


@pytest.mark.parametrize('core,translated', [
    ('hardware feedback ready; disabled; waiting for explicit VR enable',
     '真机反馈已就绪；VR 未使能，等待接入'),
    ('waiting for fresh hardware DynamicJointState with CAN metadata',
     '等待包含 CAN 新鲜性信息的真机反馈'),
    ('disabled by operator', 'VR 未使能'),
])
def test_disabled_core_status_explains_actual_wait_reason(core, translated):
    status = module.format_status(True, True, core, True, True, True)
    assert status.startswith('等待')
    assert translated in status
    assert core not in status


@pytest.mark.parametrize('reason, translated', [
    ('left IK waiting (move hand back or release and reclutch)', '左臂暂时无法继续跟随'),
    ('right following with pose lag', '右臂仍在跟随'),
    ('right tracking lost', '右臂追踪丢失'),
    ('right release A before following', '右臂需先松开 A'),
])
def test_limited_following_is_distinct_from_ready_and_respects_freshness(
        monitor, reason, translated):
    value, clock, _ = monitor
    receive_ready(monitor)
    value._status(String(data='enabled; limited: ' + reason))
    for _ in range(3):
        assert value.status().startswith('跟随受限')
        assert translated in value.status()
    clock['mono'] += 0.16
    assert value.status().startswith('等待')
    assert '左：未跟踪' in value.status()


@pytest.mark.parametrize('core,phase,translated', [
    ('enabled; left returning home phase 1/4', '正在回零', '左臂分段回零：第 1/4 段'),
    ('enabled; right returning home phase 2/3', '正在回零', '右臂分段回零：第 2/3 段'),
    ('enabled; left home held: no progress', '回零暂停', '左臂回零暂停： no progress'),
    ('enabled; right return queued; waiting for stationary arms', '回零排队', '等待双臂静止'),
    ('left home blocked: feedback timeout; release and reenable', '回零已停止',
     '左臂回零已停止： feedback timeout；松开按键并排查后重新使能'),
])
def test_home_status_is_translated_without_claiming_normal_ready(monitor, core, phase, translated):
    value, _, _ = monitor
    receive_ready(monitor)
    value._status(String(data=core))
    assert value.status().startswith(phase)
    assert translated in value.status()


def test_two_arm_home_status_keeps_both_phases_and_freshness(monitor):
    value, clock, _ = monitor
    receive_ready(monitor)
    value._status(String(data=('enabled; left returning home phase 1/4 | '
                               'right returning home phase 3/4')))
    assert '左臂分段回零：第 1/4 段' in value.status()
    assert '右臂分段回零：第 3/4 段' in value.status()
    clock['mono'] += .16
    assert value.status().startswith('等待')


def test_home_phase_and_other_arm_limit_are_both_visible(monitor):
    value, _, _ = monitor
    receive_ready(monitor)
    value._status(String(data=('enabled; limited: right tracking lost | '
                               'left returning home phase 2/4')))
    assert value.status().startswith('跟随受限 · 正在回零')
    assert '左臂分段回零：第 2/4 段' in value.status()
    assert '右臂追踪丢失' in value.status()


@pytest.mark.parametrize('change', ['ros', 'mono', 'both'])
def test_vr_source_and_monotonic_expiry_each_stop_ready(monitor, change):
    value, clock, _ = monitor
    receive_ready(monitor)
    if change in ('ros', 'both'):
        clock['ros'] += 160_000_000
    if change in ('mono', 'both'):
        clock['mono'] += 0.16
    assert value.status().startswith('等待')
    assert '左：未跟踪' in value.status()


def test_original_source_age_is_part_of_monotonic_budget(monitor):
    value, clock, _ = monitor
    frame, _ = receive_ready(monitor)
    clock['ros'] += 100_000_000
    frame.header.stamp.nanosec = 1
    value._input(frame)  # Roughly 100ms old when first received.
    assert value.status().startswith('已就绪')
    clock['mono'] += 0.06  # Even with a frozen ROS clock, it is now too old.
    assert value.status().startswith('等待')


@pytest.mark.parametrize('offset_ns', [0, -1])
def test_duplicate_and_regressing_vr_stamp_never_refresh(monitor, offset_ns):
    value, clock, _ = monitor
    frame, _ = receive_ready(monitor)
    clock['ros'] += 10_000_000
    source = value.last_vr_stamp + offset_ns
    frame.header.stamp.sec, frame.header.stamp.nanosec = divmod(source, 1_000_000_000)
    value._input(frame)
    assert value.samples['vr'] is None
    assert value.status().startswith('等待')
    frame.header.stamp.sec, frame.header.stamp.nanosec = divmod(clock['ros'], 1_000_000_000)
    value._input(frame)
    assert value.status().startswith('已就绪')


@pytest.mark.parametrize('age', [-0.06, 0.16])
def test_future_or_stale_source_stamp_is_rejected(monitor, age):
    value, clock, _ = monitor
    frame, _ = receive_ready(monitor)
    source = clock['ros'] - round(age * 1e9)
    frame.header.stamp.sec, frame.header.stamp.nanosec = divmod(source, 1_000_000_000)
    value._input(frame)
    assert value.status().startswith('等待')


@pytest.mark.parametrize('kind', ['untracked', 'zero_quaternion', 'nonfinite_position'])
def test_invalid_tracking_cannot_report_ready(monitor, kind):
    value, clock, _ = monitor
    frame, _ = receive_ready(monitor)
    clock['ros'] += 1
    frame.header.stamp.nanosec += 1
    if kind == 'untracked':
        frame.left_valid = frame.right_valid = False
    elif kind == 'zero_quaternion':
        frame.left_pose.orientation.w = frame.right_pose.orientation.w = 0.0
    else:
        frame.left_pose.position.x = frame.right_pose.position.x = float('nan')
    value._input(frame)
    assert value.status().startswith('等待')


@pytest.mark.parametrize('key, age', [('preview', 0.51), ('status', 2.01)])
def test_preview_or_core_status_expiry_stops_ready(monitor, key, age):
    value, clock, _ = monitor
    receive_ready(monitor)
    value.samples[key] = (clock['mono'] - age, 0.0, None)
    assert value.status().startswith('等待')


def test_invalid_preview_joint_state_stops_ready(monitor):
    value, _, _ = monitor
    _, preview = receive_ready(monitor)
    preview.position[0] = float('nan')
    value._preview(preview)
    assert value.status().startswith('等待')


@pytest.mark.parametrize('conflict', ['core', 'input'])
def test_running_monitor_detects_new_conflicting_session(monitor, conflict):
    value, _, node = monitor
    receive_ready(monitor)
    if conflict == 'core':
        node.nodes.append(('vr_teleop', '/'))
    else:
        node.publishers.append('external input')
    with pytest.raises(RuntimeError, match='重复.*会话'):
        value.status()


def test_idle_discovery_waits_and_rejects_existing_or_late_arrival(monitor):
    value, clock, node = monitor
    node.nodes, node.publishers = [], []
    start = clock['mono']
    value.ensure_idle()
    assert clock['mono'] >= start + 1.5

    def spin(timeout):
        clock['mono'] += timeout
        node.publishers = ['late external input']

    value.spin = spin
    with pytest.raises(RuntimeError, match='不会接管'):
        value.ensure_idle()


@pytest.mark.parametrize('mode', ['hardware', 'preview', ''])
def test_controls_reject_every_non_simulation_mode(monitor, mode):
    value, _, _ = monitor
    calls = []

    def call(service_type, name, request):
        calls.append(name)
        return SimpleNamespace(values=[SimpleNamespace(string_value=mode)])

    value._call = call
    with pytest.raises(RuntimeError, match='拒绝控制其他模式'):
        value.control('resume')
    assert calls == ['/vr_teleop/get_parameters']


@pytest.mark.parametrize('count', [0, 2])
def test_control_requires_unique_core_before_service_calls(monitor, count):
    value, _, node = monitor
    node.nodes = [('vr_teleop', '/')] * count
    value._call = lambda *args: pytest.fail('service called without unique core')
    with pytest.raises(RuntimeError, match='唯一'):
        value.control('pause')


@pytest.mark.parametrize('action', ['pause', 'resume', 'reset'])
def test_simulation_controls_are_explicit_and_use_correct_services(monitor, action):
    value, _, _ = monitor
    calls = []

    def call(service_type, name, request, **kwargs):
        if kwargs.get('before_send') is not None:
            kwargs['before_send']()
        calls.append((name, request))
        if name.endswith('get_parameters'):
            return SimpleNamespace(values=[SimpleNamespace(string_value='simulation')])
        return SimpleNamespace(success=True, message='accepted')

    value._call = call
    assert value.control(action) == (True, 'accepted')
    assert calls[0][0] == '/vr_teleop/get_parameters'
    if action == 'reset':
        assert calls[1][0] == '/vr_teleop/reset_simulation'
    else:
        assert calls[1][0] == '/vr_teleop/enable'
        assert calls[1][1].data == (action == 'resume')


def test_control_rechecks_uniqueness_after_mode_response(monitor):
    value, _, node = monitor

    def call(*args):
        node.nodes.append(('vr_teleop', '/'))
        return SimpleNamespace(values=[SimpleNamespace(string_value='simulation')])

    value._call = call
    with pytest.raises(RuntimeError, match='唯一 simulation 节点'):
        value.control('resume')


def test_service_response_wait_is_bounded_and_client_is_destroyed(monitor):
    value, clock, node = monitor
    future = SimpleNamespace(done=lambda: False, cancel=lambda: cancelled.append(True))
    client = SimpleNamespace(service_is_ready=lambda: True, call_async=lambda request: future)
    cancelled, destroyed = [], []
    node.create_client = lambda *args: client
    node.destroy_client = lambda created: destroyed.append(created)
    start = clock['mono']
    with pytest.raises(RuntimeError, match='响应超时'):
        value._call(object, '/fake', object(), timeout=0.2)
    assert clock['mono'] >= start + 0.2
    assert cancelled == [True] and destroyed == [client]


@pytest.fixture(scope='module')
def hardware_description():
    from ament_index_python.packages import get_package_share_directory
    import xacro
    path = Path(get_package_share_directory('lite_urdf')) / 'urdf/lite.urdf.xacro'
    return xacro.process_file(str(path), mappings={'mode': 'arms_grippers'}).toxml()


@pytest.fixture
def hardware(monitor, hardware_description):
    value, clock, node = monitor
    value.configure(mode='hardware')
    value._description(String(data=hardware_description))
    node.nodes += [('controller_manager', '/'), ('mode_manager', '/')]
    node.get_publishers_info_by_topic = lambda topic: [endpoint()]
    state = SimpleNamespace(active='standby_controller', calls=[], commands=True,
                            moved=False, buttons=False, cancel_at='', cancelled=False,
                            switch=True, disable=True, pending=False, heartbeat=True,
                            sequence=0, positions={}, velocities={}, can_age=0.)
    value.cancelled = lambda: state.cancelled

    def stamp(message):
        clock['ros'] += 1_000_000
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(
            clock['ros'], 1_000_000_000)
        return message

    def mode():
        mode = stamp(messages.ControlMode())
        mode.controller_name = state.active
        mode.mode = {'zero_torque_controller': 0, 'damping_controller': 1,
                     'standby_controller': 2, 'remote_policy_controller': 4}[state.active]
        mode.status_message = 'SWITCH_PENDING; queued DAMP' if state.pending else 'idle'
        value._mode(mode)

    def feedback():
        state.sequence += 1
        actual = stamp(DynamicJointState())
        actual.joint_names = list(value.joints)
        actual.interface_values = [InterfaceValue(
            interface_names=list(module.HardwareFeedback.FIELDS),
            values=[state.positions.get(name, 0.02 if name.endswith('_gripper') else 0.),
                    state.velocities.get(name, 0.), 0., state.can_age, float(state.sequence)])
            for name in value.joints]
        value._hardware_actual(actual)
        mode()
        return actual

    def vr(pressed=False, *, tracked=True, **controls):
        message = stamp(messages.VRState())
        message.left_valid = message.right_valid = tracked
        message.left_pose.orientation.w = message.right_pose.orientation.w = 1.0
        message.left_follow = pressed
        for name, position in controls.items():
            setattr(message, name, position)
        value._input(message)

    def finished():
        message = stamp(messages.StandbyState())
        message.is_finished = True
        value._standby(message)

    def call(service_type, name, request, **kwargs):
        value._cancel_guard()
        if kwargs.get('before_send') is not None:
            kwargs['before_send']()
        state.calls.append((name, getattr(request, 'data', None)))
        if name.endswith('get_parameters'):
            response = SimpleNamespace(values=[SimpleNamespace(string_value='hardware')])
        elif name.endswith('list_controllers'):
            names = ('joint_state_broadcaster', 'zero_torque_controller',
                     'damping_controller', 'standby_controller', 'remote_policy_controller')
            response = SimpleNamespace(controller=[SimpleNamespace(
                name=item, state='active' if item in ('joint_state_broadcaster', state.active)
                else 'inactive') for item in names])
        elif name.endswith('list_hardware_components'):
            response = SimpleNamespace(component=[SimpleNamespace(state=SimpleNamespace(id=3))])
        else:
            response = SimpleNamespace(success=True, message='accepted')
            if name == '/vr_teleop/enable':
                if not request.data:
                    response.success = state.disable
                elif state.commands:
                    if state.buttons:
                        if isinstance(state.buttons, str):
                            vr(**{state.buttons: 1.0})
                        else:
                            vr(True)
                        vr(False)
                    for _ in range(2):
                        command = stamp(messages.MITCommand())
                        command.joint_names = list(value.joints)
                        command.position = [min(value.joint_limits[joint][1], max(
                            value.joint_limits[joint][0], value.actual_positions[joint]))
                            for joint in value.joints]
                        if state.moved:
                            command.position[0] += 0.1
                        for field in ('velocity', 'effort', 'stiffness', 'damping'):
                            setattr(command, field, [0.0] * len(value.joints))
                        value._command(command)
            elif name.startswith('/bar/mode/') and state.switch:
                state.active = {'damp': 'damping_controller', 'load': 'standby_controller',
                                'start_remote': 'remote_policy_controller'}[name.rsplit('/', 1)[1]]
                feedback()
        if name == state.cancel_at:
            state.cancelled = True
        value._cancel_guard()
        return response

    value._call = call
    spin = value.spin

    def heartbeat(timeout):
        spin(timeout)
        if state.heartbeat:
            mode()

    value.spin = heartbeat
    state.feedback, state.vr, state.finished = feedback, vr, finished
    feedback()
    vr()
    finished()
    return value, clock, node, state


def test_hardware_ready_requires_actual_feedback_and_real_controller_state(hardware):
    value, clock, _, _ = hardware
    assert value.ensure_robot_ready() == 'standby_controller'
    value.samples['actual'] = None
    with pytest.raises(RuntimeError, match='实际关节反馈'):
        value.ensure_robot_ready(timeout=0.1)
    assert clock['mono'] >= 10.1


@pytest.mark.parametrize('joint', [
    'left_shoulder_roll', 'right_shoulder_pitch', 'left_gripper'])
def test_incident_outside_model_feedback_cannot_dispatch_load(hardware, joint):
    value, _, _, state = hardware
    state.positions[joint] = value.joint_limits[joint][1] + .25
    state.feedback()
    value._refresh_robot()
    assert not value.motion_ready()
    with pytest.raises(RuntimeError, match='超出 URDF'):
        value.control('load')
    assert ('/bar/mode/load', None) not in state.calls
    assert state.active == 'damping_controller'


@pytest.mark.parametrize('fault', ['old_can', 'missing_metadata', 'replay', 'joint_state_only'])
def test_fresh_ros_header_cannot_hide_invalid_motor_feedback(hardware, fault):
    value, clock, _, state = hardware
    value._refresh_robot()
    assert value.motion_ready()
    if fault == 'old_can':
        state.can_age = .2
        state.feedback()
    elif fault == 'missing_metadata':
        frame = state.feedback()
        frame.header.stamp.nanosec += 1
        frame.interface_values[0].interface_names.pop()
        frame.interface_values[0].values.pop()
        value._hardware_actual(frame)
    else:
        frame = state.feedback()
        clock['mono'] += .2
        clock['ros'] += 200_000_000
        if fault == 'joint_state_only':
            frame = JointState(name=list(value.joints),
                               position=[0.] * len(value.joints))
        frame.header.stamp.sec, frame.header.stamp.nanosec = divmod(
            clock['ros'], 1_000_000_000)
        if fault == 'replay':
            value._hardware_actual(frame)
        else:
            value._actual(frame)
    with pytest.raises(RuntimeError, match='CAN 新鲜性'):
        value._verify_motion_feedback()
    assert not value.motion_ready()


@pytest.mark.parametrize('fault', ['bounds', 'velocity', 'can_age', 'description'])
def test_load_rechecks_feedback_at_service_dispatch(hardware, fault):
    value, _, _, state = hardware
    call = value._call

    def raced(service_type, name, request, **kwargs):
        if name == '/bar/mode/load':
            if fault == 'bounds':
                joint = value.joints[0]
                state.positions[joint] = value.joint_limits[joint][1] + .25
            elif fault == 'velocity':
                state.velocities[value.joints[0]] = .2
            elif fault == 'can_age':
                state.can_age = .3
            else:
                value._description(String(data='<robot name="changed"/>'))
            state.feedback()
        return call(service_type, name, request, **kwargs)

    value._call = raced
    with pytest.raises(RuntimeError):
        value.control('load')
    assert ('/bar/mode/load', None) not in state.calls
    assert state.active == 'damping_controller'


def test_changed_robot_description_stays_locked_even_if_original_reappears(hardware):
    value, _, _, state = hardware
    original = value.robot_xml
    value._description(String(data=original.replace('<robot ', '<robot changed="true" ', 1)))
    value._description(String(data=original))
    state.feedback()
    with pytest.raises(RuntimeError, match='机器人模型改变'):
        value._verify_motion_feedback()


@pytest.mark.parametrize('topic', ['/robot_description', '/lite/dynamic_joint_states'])
def test_duplicate_actual_source_blocks_motion(hardware, topic):
    value, _, node, _ = hardware
    node.get_publishers_info_by_topic = lambda name: (
        [endpoint(), endpoint('external', b'other')] if name == topic else [endpoint()])
    with pytest.raises(RuntimeError, match='唯一的实际机器人数据源'):
        value._verify_motion_feedback()


def test_configure_rebinds_model_and_ignores_callbacks_queued_for_old_session(
        monitor, hardware_description):
    value, _, node = monitor
    value.configure(mode='hardware', robot_description_topic='/vr_hardware/session_a/model')
    old = node.subscriptions[-1]
    old.callback(String(data=hardware_description))
    assert value.robot_xml == hardware_description
    value.configure(mode='hardware', robot_description_topic='/vr_hardware/session_b/model')
    current = node.subscriptions[-1]
    assert old in node.destroyed
    old.callback(String(data='<robot name="old_session"/>'))
    assert value.robot_xml is None and not value.description_locked
    current.callback(String(data=hardware_description))
    old.callback(String(data='<robot name="old_session"/>'))
    assert value.robot_xml == hardware_description and not value.description_fault


def test_private_model_gate_ignores_public_publishers(hardware):
    value, _, node, state = hardware
    original = value.robot_xml
    topic = '/vr_hardware/private/model'
    value.configure(mode='hardware', robot_description_topic=topic)
    node.get_publishers_info_by_topic = lambda name: (
        [endpoint('viewer_a', b'a'), endpoint('viewer_b', b'b')]
        if name == '/robot_description' else [endpoint()])
    value._description(String(data=original))
    state.feedback()
    value._verify_motion_feedback()
    assert value.robot_description_topic == topic
    # A normal repeat from the same owned publisher must not look like a model change.
    value._description(String(data=original))
    value._verify_motion_feedback()
    assert not value.description_locked


def test_owned_model_change_reports_bound_topic_source_and_hash(hardware):
    value, _, _, _ = hardware
    original = value.robot_xml
    changed = original.replace('<robot ', '<robot changed="true" ', 1)
    value._description(String(data=changed))
    assert value.description_locked
    for detail in ('/robot_description', '/owned', 'gid=', 'SHA256', ' → '):
        assert detail in value.description_fault
    assert module.hashlib.sha256(original.encode()).hexdigest()[:16] in value.description_fault
    assert module.hashlib.sha256(changed.encode()).hexdigest()[:16] in value.description_fault


def test_owned_model_publisher_replacement_stays_locked_even_with_same_xml(hardware):
    value, _, node, _ = hardware
    node.get_publishers_info_by_topic = lambda name: [endpoint('replacement', b'new')]
    with pytest.raises(RuntimeError, match='模型来源改变'):
        value._verify_motion_feedback()
    node.get_publishers_info_by_topic = lambda name: [endpoint()]
    value._description(String(data=value.robot_xml))
    with pytest.raises(RuntimeError, match='模型来源改变'):
        value._verify_motion_feedback()


def test_hardware_controller_and_feedback_gates_override_limited_following(hardware):
    value, clock, _, state = hardware
    value._status(String(data='enabled; limited: right tracking lost'))
    value.samples['preview'] = (clock['mono'], 0.0, None)
    assert value.status().startswith('等待接入')
    state.active = 'remote_policy_controller'
    state.feedback()
    value.robot_checked = -float('inf')
    assert value.status().startswith('等待有效命令')
    value.samples['command'] = (clock['mono'], 0.0, None)
    assert value.status().startswith('跟随受限')
    value.samples['actual'] = None
    assert value.status().startswith('等待真机')


@pytest.mark.parametrize('node_name', ['controller_manager', 'mode_manager'])
def test_hardware_idle_never_adopts_existing_or_namespaced_stack(monitor, node_name):
    value, _, node = monitor
    node.nodes = [(node_name, '/other_robot')]
    with pytest.raises(RuntimeError, match='拒绝接管'):
        value.ensure_robot_idle()


@pytest.mark.parametrize('fault', ['actual', 'mode', 'components', 'controllers', 'safety'])
def test_processes_alone_cannot_prove_hardware_ready(hardware, fault):
    value, _, _, _ = hardware
    value._refresh_robot()
    if fault in ('actual', 'mode'):
        value.samples[fault] = None
    elif fault == 'components':
        value.components[0].state.id = 2
    elif fault == 'controllers':
        value.controllers['remote_policy_controller'] = 'active'
    else:
        value.safety['left_bus'] = messages.SafetyStatus.FAULT
        value.safety['right_bus'] = messages.SafetyStatus.OK
    with pytest.raises(RuntimeError):
        value._verify_robot()


def test_remote_publishes_checked_hold_before_switch_and_never_auto_moves(hardware):
    value, _, _, state = hardware
    assert value.control('remote')[0]
    enabled = state.calls.index(('/vr_teleop/enable', True))
    switched = state.calls.index(('/bar/mode/start_remote', None))
    assert enabled < switched
    assert len(value.command_stamps) == 2
    assert value._hold_matches_actual()
    assert state.active == 'remote_policy_controller'


@pytest.mark.parametrize('fault', ['commands', 'moved', 'buttons'])
def test_remote_failed_prearm_damps_without_switching_remote(hardware, fault):
    value, _, _, state = hardware
    if fault == 'commands':
        state.commands = False
    elif fault == 'moved':
        state.moved = True
    elif fault == 'buttons':
        state.buttons = True
    with pytest.raises(RuntimeError, match='DAMPING'):
        value.control('remote')
    assert ('/bar/mode/start_remote', None) not in state.calls
    assert ('/bar/mode/damp', None) in state.calls
    assert state.active == 'damping_controller'


@pytest.mark.parametrize('fault,reason', [
    ('untracked', '手柄未跟踪'),
    ('stale', 'VR 数据未到达或已过期'),
    ('follow', '请松开 X/A/Y/B、Trigger 和 Grip'),
    ('trigger', '请松开 X/A/Y/B、Trigger 和 Grip'),
    ('grip', '请松开 X/A/Y/B、Trigger 和 Grip'),
    ('unfinished', '原位保持力矩仍在建立'),
])
def test_remote_input_precheck_keeps_standby_and_allows_retry_without_load(
        hardware, fault, reason):
    value, clock, _, state = hardware
    if fault == 'untracked':
        state.vr(tracked=False)
    elif fault == 'stale':
        clock['mono'] += .16
        clock['ros'] += 160_000_000
        state.feedback()
    elif fault == 'follow':
        state.vr(True)
    elif fault == 'trigger':
        state.vr(left_trigger=1.0)
    elif fault == 'grip':
        state.vr(right_grip=1.0)
    else:
        value.standby_finished = False

    success, message = value.control('remote')
    assert not success and reason in message
    assert state.active == 'standby_controller'
    assert ('/vr_teleop/enable', False) in state.calls
    assert ('/vr_teleop/enable', True) not in state.calls
    assert not any(name.startswith('/bar/mode/') for name, _ in state.calls)

    state.feedback()
    state.vr()
    state.finished()
    assert value.control('remote')[0]
    assert state.active == 'remote_policy_controller'
    assert ('/bar/mode/load', None) not in state.calls
    assert ('/bar/mode/damp', None) not in state.calls


@pytest.mark.parametrize('initial', ['zero_torque_controller', 'damping_controller'])
def test_remote_before_load_explains_required_action_without_switching(hardware, initial):
    value, _, _, state = hardware
    state.active = initial
    state.feedback()
    success, message = value.control('remote')
    assert not success and '请先点击原位接管（LOAD）' in message
    assert state.active == initial
    assert ('/vr_teleop/enable', False) in state.calls
    assert ('/vr_teleop/enable', True) not in state.calls
    assert not any(name.startswith('/bar/mode/') for name, _ in state.calls)


@pytest.mark.parametrize('fault', [
    'tracking', 'stale', 'buttons', 'trigger', 'grip', 'feedback', 'cancel'])
def test_remote_rechecks_after_enable_service_discovery_before_sending(hardware, fault):
    value, clock, _, state = hardware
    call = value._call

    def raced(service_type, name, request, **kwargs):
        if name == '/vr_teleop/enable' and request.data:
            if fault == 'tracking':
                state.vr(tracked=False)
            elif fault == 'stale':
                clock['mono'] += .16
                clock['ros'] += 160_000_000
                state.feedback()
            elif fault in ('buttons', 'trigger', 'grip'):
                if fault == 'buttons':
                    state.vr(True)
                else:
                    state.vr(**{'left_' + fault: 1.0})
                state.vr()  # A transient press is still a new user command.
            elif fault == 'feedback':
                value.samples['actual'] = None
            else:
                state.cancelled = True
        return call(service_type, name, request, **kwargs)

    value._call = raced
    with pytest.raises(RuntimeError, match='DAMPING'):
        value.control('remote')
    assert ('/vr_teleop/enable', True) not in state.calls
    assert ('/bar/mode/start_remote', None) not in state.calls
    assert ('/bar/mode/damp', None) in state.calls
    assert state.active == 'damping_controller'


@pytest.mark.parametrize('control', ['left_trigger', 'right_trigger', 'left_grip', 'right_grip'])
def test_transient_gripper_control_after_enable_rolls_back_to_damping(hardware, control):
    value, _, _, state = hardware
    state.buttons = control
    with pytest.raises(RuntimeError, match='接入过程中检测到按键.*DAMPING'):
        value.control('remote')
    assert ('/vr_teleop/enable', True) in state.calls
    assert ('/bar/mode/start_remote', None) not in state.calls
    assert ('/bar/mode/damp', None) in state.calls
    assert state.active == 'damping_controller'


@pytest.mark.parametrize('condition,expected', [
    ('zero', '点击 START 缓慢接入遥操'),
    ('damp', '点击 START 缓慢接入遥操'),
    ('unfinished', '正在缓慢建立原位保持，请等待完成'),
    ('untracked', '原位接管完成，保持当前位置；手柄未跟踪'),
    ('trigger', '请松开 X/A/Y/B、Trigger 和 Grip'),
    ('ready', '原位保持已完成；点击 START 开始遥操'),
])
def test_hardware_status_explains_next_action(hardware, condition, expected):
    value, _, _, state = hardware
    if condition in ('zero', 'damp'):
        state.active = ('zero_torque_controller' if condition == 'zero'
                        else 'damping_controller')
        state.feedback()
    elif condition == 'unfinished':
        value.standby_finished = False
    elif condition == 'untracked':
        state.vr(tracked=False)
    elif condition == 'trigger':
        state.vr(left_trigger=1.0)
    assert expected in value.status()


def test_latched_standby_completion_remains_valid_for_same_activation(hardware):
    value, clock, _, state = hardware
    clock['mono'] += 5
    clock['ros'] += 5_000_000_000
    state.feedback()
    state.vr()
    assert not value._fresh('standby', 1.0)
    assert value._standby_complete()
    assert value.control('remote')[0]


@pytest.mark.parametrize('initial', [
    'zero_torque_controller', 'standby_controller',
    'remote_policy_controller', 'damping_controller'])
def test_one_load_disables_then_damps_before_preparing_from_any_mode(hardware, initial):
    value, _, _, state = hardware
    state.active = initial
    state.feedback()
    assert value.control('load')[0]
    assert not value._standby_complete()
    assert state.active == 'standby_controller'
    assert (state.calls.index(('/vr_teleop/enable', False))
            < state.calls.index(('/bar/mode/damp', None))
            < state.calls.index(('/bar/mode/load', None)))
    assert ('/vr_teleop/enable', True) not in state.calls


def test_pause_and_shutdown_disable_then_damp_even_after_cancellation(hardware):
    value, _, _, state = hardware
    assert value.control('pause')[0]
    assert state.calls.index(('/vr_teleop/enable', False)) < state.calls.index(
        ('/bar/mode/damp', None))
    state.calls.clear()
    state.cancelled = True
    value.shutdown_hardware()
    assert ('/vr_teleop/enable', False) in state.calls
    assert ('/bar/mode/damp', None) in state.calls
    assert not value.cleaning


def test_disable_failure_still_attempts_and_verifies_damping(hardware):
    value, _, _, state = hardware
    state.disable = False
    with pytest.raises(RuntimeError, match='关闭 VR 使能失败'):
        value.shutdown_hardware()
    assert ('/bar/mode/damp', None) in state.calls
    assert state.active == 'damping_controller'


def test_fsm_accepted_response_does_not_claim_switch_completed(hardware):
    value, clock, _, state = hardware
    state.switch = False
    with pytest.raises(RuntimeError, match='DAMP 未确认'):
        value.shutdown_hardware(timeout=0.1)
    assert clock['mono'] >= 10.1


def test_same_damping_state_needs_post_request_confirmation(hardware):
    value, clock, _, state = hardware
    state.active = 'damping_controller'
    state.feedback()
    state.switch = False  # Accepted request, but only the old idle DAMP message exists.
    state.heartbeat = False
    with pytest.raises(RuntimeError, match='本次请求之后的新 ControlMode'):
        value.shutdown_hardware(timeout=0.1)
    assert clock['mono'] >= 10.1


def test_pending_controlmode_blocks_ready_even_when_controller_matches(hardware):
    value, _, _, state = hardware
    state.pending = True
    state.feedback()
    value._refresh_robot()
    assert value.transition_pending
    with pytest.raises(RuntimeError, match='异步控制器切换'):
        value._verify_robot()


def test_queued_damp_is_not_complete_until_new_idle_mode_arrives(hardware):
    value, _, _, state = hardware
    state.pending = True
    spin, waits = value.spin, []

    def finish_pending(timeout):
        waits.append(timeout)
        assert value.transition_pending
        spin(timeout)
        state.pending = False
        state.feedback()

    value.spin = finish_pending
    value.shutdown_hardware(timeout=0.2)
    assert waits
    assert not value.transition_pending
    assert state.active == 'damping_controller'


def test_persistent_pending_damp_cannot_be_reported_as_complete(hardware):
    value, _, _, state = hardware
    state.pending = True
    with pytest.raises(RuntimeError, match='DAMP 未确认.*异步控制器切换'):
        value.shutdown_hardware(timeout=0.1)


def test_hardware_reset_is_rejected_without_service_calls(hardware):
    value, _, _, state = hardware
    with pytest.raises(RuntimeError, match='不支持仿真复位'):
        value.control('reset')
    assert not state.calls


def test_cancel_during_readiness_response_prevents_enable_and_remote(hardware):
    value, _, _, state = hardware
    state.cancel_at = '/controller_manager/list_controllers'
    with pytest.raises(RuntimeError, match='操作已取消'):
        value.control('remote')
    assert ('/vr_teleop/enable', True) not in state.calls
    assert ('/bar/mode/start_remote', None) not in state.calls
    assert ('/bar/mode/damp', None) in state.calls


@pytest.mark.parametrize('fault', ['buttons', 'command', 'moved', 'safety', 'cancel'])
def test_remote_rechecks_after_final_controller_rpc_before_switch(hardware, fault):
    value, _, _, state = hardware
    call = value._call

    def raced(service_type, name, request, **kwargs):
        response = call(service_type, name, request, **kwargs)
        if (name.endswith('list_hardware_components')
                and ('/vr_teleop/enable', True) in state.calls
                and not value.cleaning):
            if fault == 'buttons':
                state.vr(True)
                state.vr(False)  # Even a fully released transient press cancels arming.
            elif fault == 'command':
                value.samples['command'] = None
            elif fault == 'moved':
                value.command_positions[value.joints[0]] += 0.1
            elif fault == 'safety':
                value.safety['bar_robstride/can0'] = messages.SafetyStatus.FAULT
            else:
                state.cancelled = True
        return response

    value._call = raced
    with pytest.raises(RuntimeError, match='DAMPING'):
        value.control('remote')
    assert ('/bar/mode/start_remote', None) not in state.calls
    assert ('/bar/mode/damp', None) in state.calls
    assert state.active == 'damping_controller'


def test_cancel_during_pre_enable_response_never_switches_remote(hardware):
    value, _, _, state = hardware
    call = value._call

    def raced(service_type, name, request, **kwargs):
        response = call(service_type, name, request, **kwargs)
        if name == '/vr_teleop/enable' and request.data:
            state.cancelled = True
        return response

    value._call = raced
    with pytest.raises(RuntimeError, match='操作已取消'):
        value.control('remote')
    assert ('/bar/mode/start_remote', None) not in state.calls
    assert state.active == 'damping_controller'


def test_cancel_during_load_damping_never_starts_load_or_enables(hardware):
    value, _, _, state = hardware
    state.cancel_at = '/bar/mode/damp'
    with pytest.raises(RuntimeError, match='操作已取消'):
        value.control('load')
    assert ('/bar/mode/load', None) not in state.calls
    assert ('/vr_teleop/enable', True) not in state.calls
    assert state.active == 'damping_controller'


def test_service_dispatch_guard_runs_after_waiting_and_can_prevent_request(monitor):
    value, clock, node = monitor
    sent, destroyed = [], []
    client = SimpleNamespace(service_is_ready=lambda: clock['mono'] > 10.01,
                             call_async=lambda request: sent.append(request))
    node.create_client = lambda *args: client
    node.destroy_client = lambda created: destroyed.append(created)

    def dispatch_guard():
        assert clock['mono'] > 10.01
        raise RuntimeError('接入过程中检测到按键')

    with pytest.raises(RuntimeError, match='检测到按键'):
        value._call(object, '/bar/mode/start_remote', object(), before_send=dispatch_guard)
    assert not sent
    assert destroyed == [client]


def test_cancelled_rpc_cancels_future_and_destroys_client(monitor):
    value, clock, node = monitor
    cancelled, destroyed = [], []
    future = SimpleNamespace(done=lambda: False, cancel=lambda: cancelled.append(True))
    client = SimpleNamespace(service_is_ready=lambda: True, call_async=lambda request: future)
    node.create_client = lambda *args: client
    node.destroy_client = lambda created: destroyed.append(created)
    value.cancelled = lambda: clock['mono'] > 10.01
    with pytest.raises(RuntimeError, match='操作已取消'):
        value._call(object, '/fake', object())
    assert cancelled == [True] and destroyed == [client]


def test_recovery_status_explains_release_without_claiming_ready():
    result = module.format_status(
        True, True,
        'simulation recovering; restore tracking and release X/A/Y/B/Trigger/Grip for 0.3 s',
        True, True, True)
    assert result.startswith('等待恢复')
    assert 'Trigger 和 Grip' in result and '0.3 秒' in result
    assert '已就绪' not in result


def start_stream(hardware, *, tracking_after=0., buttons_until=0., finish_after=5.,
                 fault=None, fault_after=0.5):
    """Synthetic streams exercise the real START and existing guarded handover."""
    value, clock, _, state = hardware
    state.active = 'zero_torque_controller'
    state.feedback()
    state.vr(tracked=tracking_after == 0., pressed=buttons_until > 0.)
    began = clock['mono']
    state.load_time = None
    state.progress_messages = []
    value.progress = state.progress_messages.append

    def spin(timeout):
        clock['mono'] += timeout
        clock['ros'] += round(timeout * 1e9)
        elapsed = clock['mono'] - began
        state.feedback()
        state.vr(tracked=elapsed >= tracking_after, pressed=elapsed < buttons_until)
        if state.active == 'standby_controller':
            if state.load_time is None:
                state.load_time = clock['mono']
            ramp_elapsed = clock['mono'] - state.load_time
            msg = messages.StandbyState()
            clock['ros'] += 1_000_000
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(
                clock['ros'], 1_000_000_000)
            msg.progress = min(1., ramp_elapsed / finish_after)
            msg.is_finished = ramp_elapsed >= finish_after
            value._standby(msg)
        if fault and elapsed >= fault_after:
            if fault == 'cancel':
                state.cancelled = True
            elif fault == 'feedback':
                value.samples['actual'] = None
            elif fault == 'model':
                value._lock_description('运行期间机器人模型改变')
            elif fault == 'old_finished':
                value.standby_finished = True
                value.samples['standby'] = (clock['mono'], 0., value.standby_after_load)
            elif fault == 'tracking':
                state.vr(tracked=False)
            elif fault == 'buttons':
                state.vr(pressed=True)

    value.spin = spin
    return began


def test_start_waits_for_headset_then_real_ramp_then_automatically_hands_over(hardware):
    value, clock, _, state = hardware
    began = start_stream(hardware, tracking_after=0.5)
    ok, message = value.control('start')
    assert ok and '遥操已开启' in message
    assert state.load_time >= began + .8
    assert clock['mono'] >= state.load_time + 5.3
    assert state.active == 'remote_policy_controller'
    assert state.calls.count(('/bar/mode/load', None)) == 1
    assert state.calls.count(('/bar/mode/start_remote', None)) == 1
    assert any('戴好头显，拿起手柄' in text for text in state.progress_messages)
    assert any('50%' in text for text in state.progress_messages)
    assert state.progress_messages[-1].startswith('遥操已开启')


def test_start_does_not_reject_original_soft_takeover_on_instantaneous_velocity(hardware):
    value, _, _, state = hardware
    start_stream(hardware)
    state.velocities['left_shoulder_pitch'] = .12
    state.feedback()
    assert value.control('start')[0]
    assert state.active == 'remote_policy_controller'
    assert state.calls.count(('/bar/mode/load', None)) == 1


@pytest.mark.parametrize('joint,boundary,noise', [
    ('right_elbow_pitch', 'lower', -.0001),
    ('left_elbow_pitch', 'upper', .0001),
])
def test_start_handoff_accepts_core_sensor_noise_with_legal_hold_commands(
        hardware, joint, boundary, noise):
    value, _, _, state = hardware
    start_stream(hardware)
    edge = value.joint_limits[joint][0 if boundary == 'lower' else 1]
    state.positions[joint] = edge + noise
    state.feedback()
    assert value.control('start')[0]
    assert state.active == 'remote_policy_controller'
    assert value.actual_positions[joint] == edge + noise
    assert value.command_positions[joint] == edge
    value._verify_motion_feedback()
    assert value._hold_matches_actual()
    assert not value.starting


def test_direct_load_keeps_stationary_requirement(hardware):
    value, _, _, state = hardware
    state.velocities['left_shoulder_pitch'] = .12
    state.feedback()
    with pytest.raises(RuntimeError, match='静止'):
        value.control('load')
    assert ('/bar/mode/load', None) not in state.calls
    assert state.active == 'damping_controller'


def test_rejected_start_load_rolls_back_once_and_next_start_can_succeed(hardware):
    value, _, _, state = hardware
    start_stream(hardware)
    call = value._call
    reject_load = True

    def reject_first_load(service_type, name, request, **kwargs):
        state.switch = not (reject_load and name == '/bar/mode/load')
        try:
            return call(service_type, name, request, **kwargs)
        finally:
            state.switch = True

    value._call = reject_first_load
    with pytest.raises(RuntimeError, match='控制器切换未确认') as error:
        value.control('start')
    assert state.active == 'damping_controller'
    assert state.calls.count(('/bar/mode/load', None)) == 1
    # One initial DAMP, one rollback; the outer START must not roll back again.
    assert state.calls.count(('/bar/mode/damp', None)) == 2
    assert str(error.value).count('已回到 DAMPING') == 1
    assert ('/vr_teleop/enable', True) not in state.calls
    reject_load = False
    assert value.control('start')[0]
    assert state.active == 'remote_policy_controller'
    assert state.calls.count(('/bar/mode/load', None)) == 2


def incident_elbow_pose(state):
    from bar_teleop_vr.postures import DEMO_HOME
    state.positions.update(dict(zip(module.ARM_JOINTS, DEMO_HOME['left'] + DEMO_HOME['right'])))
    state.positions['right_elbow_pitch'] = -.0763
    state.feedback()


def test_original_start_band_keeps_measured_pose_and_allows_bounded_load(hardware):
    value, _, _, state = hardware
    incident_elbow_pose(state)
    state.active = 'zero_torque_controller'
    state.feedback()
    value._refresh_robot(force=True)
    assert value.motion_ready()
    assert '检查已通过；点击 START 缓慢接入遥操' in value.status()
    assert '运动已锁止' not in value.status()
    value._verify_motion_feedback()
    assert value.actual_positions['right_elbow_pitch'] == -.0763
    assert value.control('load')[0]
    assert ('/bar/mode/load', None) in state.calls
    assert ('/vr_teleop/enable', True) not in state.calls


def test_near_zero_feedback_noise_does_not_change_waiting_start_status(hardware):
    value, _, _, state = hardware
    incident_elbow_pose(state)
    state.active = 'damping_controller'
    statuses = []
    for position in (-.00001, .00001, -.00002, .00002):
        state.positions['left_elbow_pitch'] = position
        state.feedback()
        value._refresh_robot(force=True)
        statuses.append(value.status())
    assert len(set(statuses)) == 1
    assert '等待 START' in statuses[0]
    assert '偏差' not in statuses[0]


@pytest.mark.parametrize('name,position', [
    ('right_elbow_pitch', -.175), ('left_gripper', -.0001),
    ('right_elbow_pitch', float('nan'))])
def test_start_cannot_use_tolerance_for_large_fault_or_gripper(hardware, name, position):
    value, _, _, state = hardware
    start_stream(hardware)
    state.positions[name] = position
    state.feedback()
    value._refresh_robot(force=True)
    assert not value.motion_ready()
    with pytest.raises(RuntimeError):
        value.control('start')
    assert ('/bar/mode/load', None) not in state.calls
    assert not value.starting


@pytest.mark.parametrize('settled', [.002301, -.046])
def test_start_checks_measured_path_and_hands_over_after_five_second_gain_ramp(hardware, settled):
    value, clock, _, state = hardware
    start_stream(hardware)
    incident_elbow_pose(state)
    spin = value.spin

    def recovering(timeout):
        if state.active == 'standby_controller' and state.load_time is not None:
            part = min(1., (clock['mono'] - state.load_time) / 4.5)
            state.positions['right_elbow_pitch'] = -.0763 + part * (settled + .0763)
            state.velocities['right_elbow_pitch'] = .001007
        spin(timeout)

    value.spin = recovering
    assert value.control('start')[0]
    assert state.active == 'remote_policy_controller'
    assert state.positions['right_elbow_pitch'] == pytest.approx(settled)
    assert value.command_positions['right_elbow_pitch'] == pytest.approx(max(0., settled))
    assert '正在缓慢接入遥操…' in state.progress_messages
    assert any('正在缓慢接入遥操：50%' in text for text in state.progress_messages)
    assert not value.starting
    assert value.start_collision is not None
    # Reproduce the next stretch in the actual log. These are measured poses,
    # not requests to command joints beyond their limits.
    state.positions['left_elbow_pitch'] = .0506
    state.positions['right_elbow_pitch'] = -.094
    state.feedback()
    value._refresh_robot(force=True)
    assert value.motion_ready()
    assert '运动已锁止' not in value.status()


def test_start_cannot_handoff_if_feedback_leaves_original_ten_degree_band(hardware):
    value, clock, _, state = hardware
    start_stream(hardware)
    incident_elbow_pose(state)
    spin = value.spin

    def out_of_band(timeout):
        if state.active == 'standby_controller' and state.load_time is not None:
            if clock['mono'] - state.load_time > 4.5:
                state.positions['right_elbow_pitch'] = -.18
        spin(timeout)

    value.spin = out_of_band
    with pytest.raises(RuntimeError, match='超出 URDF'):
        value.control('start')
    assert state.active == 'damping_controller'
    assert ('/vr_teleop/enable', True) not in state.calls
    assert ('/bar/mode/start_remote', None) not in state.calls
    assert not value.starting


def test_collision_blocks_boundary_recovery_before_load(hardware):
    value, _, _, state = hardware
    start_stream(hardware)
    incident_elbow_pose(state)
    paths = []

    def blocked(start, target):
        paths.append((start, target))
        return SimpleNamespace(safe=False, reason='left / right collision')

    value.start_collision = SimpleNamespace(check_path=blocked)
    with pytest.raises(RuntimeError, match='碰撞检查阻止'):
        value.control('start')
    elbow = value.joints.index('right_elbow_pitch')
    assert paths[0][0][elbow] == -.0763  # Never check a clipped start.
    assert paths[0][1][elbow] == 0.
    assert ('/bar/mode/load', None) not in state.calls
    assert ('/vr_teleop/enable', True) not in state.calls
    assert state.active == 'damping_controller'


def test_start_waits_for_buttons_without_asking_for_a_second_click(hardware):
    value, _, _, state = hardware
    began = start_stream(hardware, buttons_until=.6)
    assert value.control('start')[0]
    assert state.load_time >= began + .9
    assert state.calls.count(('/vr_teleop/enable', True)) == 1


def test_start_with_buttons_held_times_out_without_loading_or_enabling(hardware):
    value, _, _, state = hardware
    start_stream(hardware, buttons_until=100.)
    with pytest.raises(RuntimeError, match='等待手柄超过 30 秒'):
        value.control('start')
    assert state.active == 'zero_torque_controller'
    assert not any(name.startswith('/bar/mode/') for name, _ in state.calls)
    assert ('/vr_teleop/enable', True) not in state.calls


@pytest.mark.parametrize('fault', ['feedback', 'model', 'cancel'])
def test_start_does_not_load_when_waiting_input_and_hardware_or_cancel_fails(hardware, fault):
    value, _, _, state = hardware
    start_stream(hardware, tracking_after=10., fault=fault, fault_after=.1)
    with pytest.raises(RuntimeError):
        value.control('start')
    assert not any(name.startswith('/bar/mode/') for name, _ in state.calls)
    assert ('/vr_teleop/enable', True) not in state.calls


@pytest.mark.parametrize('fault', ['feedback', 'model', 'cancel'])
def test_start_damps_and_does_not_enable_after_ramp_fault_or_cancel(hardware, fault):
    value, _, _, state = hardware
    start_stream(hardware, fault=fault, fault_after=1.)
    with pytest.raises(RuntimeError, match='已停止接入并回到阻尼'):
        value.control('start')
    assert state.active == 'damping_controller'
    assert state.calls.count(('/bar/mode/load', None)) == 1
    assert ('/vr_teleop/enable', True) not in state.calls
    assert ('/bar/mode/start_remote', None) not in state.calls


@pytest.mark.parametrize('condition', ['unfinished', 'old_finished'])
def test_start_requires_completion_from_this_load(hardware, condition):
    value, _, _, state = hardware
    start_stream(hardware, finish_after=100.,
                 fault='old_finished' if condition == 'old_finished' else None)
    with pytest.raises(RuntimeError, match='未收到本次原位保持完成确认'):
        value.control('start')
    assert state.active == 'damping_controller'
    assert ('/vr_teleop/enable', True) not in state.calls
    assert ('/bar/mode/start_remote', None) not in state.calls


@pytest.mark.parametrize('fault', ['tracking', 'buttons'])
def test_start_rechecks_input_after_ramp_and_cannot_enable_if_not_restored(hardware, fault):
    value, _, _, state = hardware
    start_stream(hardware, fault=fault, fault_after=1.)
    with pytest.raises(RuntimeError, match='等待手柄超过 30 秒'):
        value.control('start')
    assert state.active == 'damping_controller'
    assert ('/vr_teleop/enable', True) not in state.calls
    assert ('/bar/mode/start_remote', None) not in state.calls


def test_start_already_enabled_is_idempotent_without_disabling_or_damping(hardware):
    value, _, _, state = hardware
    start_stream(hardware)
    assert value.control('start')[0]
    value._status(String(data='enabled; hold X/A to follow'))
    state.calls.clear()
    assert value.control('start') == (
        True, '遥操已经开启；按住左 X / 右 A 跟随，松开保持')
    assert not any(name.startswith('/bar/mode/') for name, _ in state.calls)
    assert not any(name == '/vr_teleop/enable' for name, _ in state.calls)


@pytest.mark.parametrize('interruption', ['tracking', 'button'])
def test_start_neutral_dwell_restarts_after_transient_input_between_spins(hardware, interruption):
    value, clock, _, state = hardware
    began = start_stream(hardware)
    spin = value.spin
    interrupted = False

    def transient(timeout):
        nonlocal interrupted
        spin(timeout)
        if not interrupted and clock['mono'] - began >= .2:
            interrupted = True
            if interruption == 'tracking':
                state.vr(tracked=False)
            else:
                state.vr(pressed=True)
            state.vr()

    value.spin = transient
    assert value.control('start')[0]
    assert state.load_time >= began + .5


@pytest.mark.parametrize('fault', ['command', 'status', 'disabled', 'feedback', 'model'])
def test_start_from_unhealthy_remote_damps_without_waiting_or_rearming(hardware, fault):
    value, _, _, state = hardware
    assert value.control('remote')[0]
    value._status(String(data='enabled; hold X/A to follow'))
    if fault in ('command', 'status', 'feedback'):
        value.samples['actual' if fault == 'feedback' else fault] = None
    elif fault == 'disabled':
        value._status(String(data='disabled by operator'))
    else:
        value._lock_description('运行期间机器人模型改变')
    state.calls.clear()
    progress = []
    value.progress = progress.append
    with pytest.raises(RuntimeError, match='已停止接入并回到阻尼'):
        value.control('start')
    assert state.active == 'damping_controller'
    assert progress == []
    assert ('/vr_teleop/enable', False) in state.calls
    assert ('/bar/mode/damp', None) in state.calls
    assert ('/vr_teleop/enable', True) not in state.calls
    assert ('/bar/mode/load', None) not in state.calls
    assert ('/bar/mode/start_remote', None) not in state.calls


@pytest.mark.parametrize('initial,label', [
    ('zero_torque_controller', '检查模式 · 零力矩'),
    ('damping_controller', '阻尼停止'),
    ('standby_controller', '保持当前位置'),
    ('remote_policy_controller', '遥操已接入'),
])
def test_normal_hardware_state_uses_operator_labels_preserving_raw_controller(
        hardware, initial, label):
    value, _, _, state = hardware
    state.active = initial
    state.feedback()
    text = value.status()
    assert f'真机：{label}' in text
    assert initial not in text
    assert value.controller == initial


@pytest.mark.parametrize('topic', ['/vr/input', '/remote_policy_controller/command'])
def test_start_does_not_treat_conflicting_remote_sources_as_already_healthy(hardware, topic):
    value, _, node, state = hardware
    assert value.control('remote')[0]
    value._status(String(data='enabled; hold X/A to follow'))
    node.get_publishers_info_by_topic = lambda name: (
        [endpoint(), endpoint('foreign', b'foreign')] if name == topic else [endpoint()])
    state.calls.clear()
    with pytest.raises(RuntimeError, match='已停止接入并回到阻尼'):
        value.control('start')
    assert state.active == 'damping_controller'
    assert ('/bar/mode/load', None) not in state.calls
    assert ('/bar/mode/start_remote', None) not in state.calls


def test_start_damps_if_controller_refresh_discovers_unconfirmed_remote(hardware):
    value, _, _, state = hardware
    state.active = 'zero_torque_controller'
    state.feedback()
    value._refresh_robot(force=True)
    # The controller service changes before its matching mode message arrives.
    state.active = 'remote_policy_controller'
    state.calls.clear()
    with pytest.raises(RuntimeError, match='已停止接入并回到阻尼'):
        value.control('start')
    assert state.active == 'damping_controller'
    assert ('/bar/mode/load', None) not in state.calls
    assert ('/bar/mode/start_remote', None) not in state.calls


def test_freshness_is_judged_at_the_observation_instant(hardware):
    import time as clock
    value, _, _, state = hardware
    state.active = 'remote_policy_controller'
    state.feedback()
    value._refresh_robot(force=True)
    recorded = clock.monotonic()
    value.samples['command'] = (recorded, 0.0, None)
    assert value._fresh('command', 0.1, now=recorded)
    # status() performs blocking service round trips before asking. Judging the
    # same observation against the later clock reported a healthy command
    # stream as stale and flickered the phase label between "ready" and
    # "waiting for a valid command", so the observation instant is passed in.
    assert not value._fresh('command', 0.1, now=recorded + 0.5)


def test_limit_boundary_noise_does_not_flip_the_start_band_phase(hardware):
    import math
    value, _, _, state = hardware
    incident_elbow_pose(state)
    state.active = 'damping_controller'
    state.feedback()
    value._refresh_robot(force=True)
    assert '等待 START' in value.status()
    lower, upper = value.joint_limits['right_elbow_pitch']
    boundary, direction = ((lower, 1.0) if -.0763 < lower else (upper, -1.0))
    # Returning inside the limit by less than the hysteresis band must not
    # change the phase: the measured pose is still sitting on the boundary.
    state.positions['right_elbow_pitch'] = boundary + direction * math.radians(0.05)
    state.feedback()
    value._refresh_robot(force=True)
    assert '等待 START' in value.status()
    # A clear return inside the limits ends the condition.
    state.positions['right_elbow_pitch'] = boundary + direction * math.radians(2.0)
    state.feedback()
    value._refresh_robot(force=True)
    assert '等待 START' not in value.status()
