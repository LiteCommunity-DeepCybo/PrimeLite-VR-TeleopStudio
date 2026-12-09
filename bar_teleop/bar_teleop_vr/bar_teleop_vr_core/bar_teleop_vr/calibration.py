"""Read-only CAN-feedback capture for canonical Lite calibration.

The raw stack reports s = direction * raw_motor_position. A known reference
therefore gives motor-frame offset = direction * (median(s) - reference_q).
No publisher or motor command is created by this program.

Both methods finish all 16 axes in one pass, matching the reference station:

* ``ii_pose`` (quick): sample the natural-hanging arm reference, then reuse
  each saved gripper endpoint only when its ID/direction/330-degree travel
  still match the current motor model. Otherwise sample the gripper closed end
  in the same session and infer the open end from the nominal 330-degree span.
* ``range`` (full): sweep the arm travel limits manually and sample the
  gripper closed end, then infer the open end the same way.

Every selected axis is checked against the motor model (ID, direction,
travel/endpoint) and the two USB-CAN adapter serial numbers before the file is
replaced. A failed check writes nothing and prints the per-axis reason.
"""

import argparse
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import select
import shutil
import signal
import statistics
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

from bar_teleop_ik.model import ARM_JOINTS, JOINTS
import yaml

from .postures import DEMO_HOME


PROMPT_PREFIX = 'LITE_CALIBRATION_PROMPT='
ERROR_PREFIX = 'LITE_CALIBRATION_ERROR='
PROGRESS_PREFIX = 'LITE_CALIBRATION_PROGRESS='
RESULT_PREFIX = 'LITE_CALIBRATION_RESULT='
GRIPPER_PREFIX = 'LITE_CALIBRATION_GRIPPERS='
FEEDBACK_TIMEOUT = .15
ENCODER_TOLERANCE = math.radians(1.)
MAX_CAPTURE_ATTEMPTS = 10

# Reference station progress stages (web_jobs.py): one label and step per stage.
PROGRESS_STAGES = {
    'prepare': ('确认机身', 1),
    'connect': ('连接标定驱动', 2),
    'sample': ('标定采样', 3),
    'save': ('校验并保存', 4),
    'done': ('本机标定完成', 5),
}
PROGRESS_TOTAL = len(PROGRESS_STAGES)

# Same mechanism constants as the reference calibration (lite_calibration):
# the 330-degree gripper only measures its closed end; the open end is inferred
# from the fixed transmission ratio, so the span can never be under-swept.
GRIPPER_OPEN_SPAN_DEG = 330.
GRIPPER_SPAN_TOLERANCE_DEG = 5.

# Probe endpoints used by the reference calibrate.launch.py to recover a
# gripper's direction-applied raw position from its metre-space opening.
# With ±100 rad the driver's clamp never engages, so the opening can be inverted
# exactly. These must match lite_calibration.GRIPPER_PROBE_CLOSED/_OPEN.
GRIPPER_PROBE_CLOSED = -100.0
GRIPPER_PROBE_OPEN = 100.0


@dataclass(frozen=True)
class JointSpec:
    name: str
    can_id: int
    direction: int
    lower: float
    upper: float
    is_gripper: bool = False
    motor_controller: bool = False


def _params(element):
    result = {}
    for param in element.findall('param'):
        key = param.get('name')
        if not key or key in result:
            raise ValueError('missing or duplicate URDF hardware parameter')
        result[key] = (param.text or '').strip()
    return result


def _ensure_probe_calibration(path):
    """Raw capture needs zero arm zeroing; the launch passes a probe file.

    ``mc_launch_args`` writes ``identity.yaml``/``gripper_probe.yaml`` (0 arm
    homing offsets, optional ±100 rad gripper endpoints) so the driver can pass
    its endpoint window while still reporting unfolded raw positions. A real
    calibration file would double-apply offsets during capture, so reject it.
    """
    try:
        data = yaml.safe_load(Path(path).read_text('utf-8'))
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f'calibration_file 不是可读取的标定探针：{exc}') from exc
    if not isinstance(data, dict):
        raise ValueError('calibration_file 必须是 YAML 映射（标定探针）')
    for name, entry in data.items():
        if not isinstance(entry, dict) or name.endswith('_gripper'):
            continue
        if entry.get('homing_offset') not in (None, 0, 0.0):
            raise ValueError(
                f'calibration_file 含非零 homing_offset（{name}），不是标定探针')


def parse_description(xml, robot_mode):
    """Require an uncalibrated real Robstride model with exactly 14/16 joints."""
    if robot_mode not in ('arms', 'arms_grippers'):
        raise ValueError('robot_mode must be arms or arms_grippers')
    root = ET.fromstring(xml)
    specs, bus_ids = {}, set()
    for block in root.findall('ros2_control'):
        if block.get('type') != 'system':
            raise ValueError('raw calibration requires ros2_control system hardware')
        hardware = block.find('hardware')
        if hardware is None:
            raise ValueError('ros2_control hardware is missing')
        plugin = (hardware.findtext('plugin') or '').strip()
        if plugin not in ('bar_robstride/RobstrideSystem', 'lite_driver/LiteDriverSystem'):
            raise ValueError('calibration requires real raw Robstride hardware')
        params = _params(hardware)
        calibration_file = params.get('calibration_file', '').strip()
        if calibration_file:
            _ensure_probe_calibration(calibration_file)
        bus = params.get('can_interface', '')
        if not bus:
            raise ValueError('raw hardware can_interface is missing')
        for joint in block.findall('joint'):
            name = joint.get('name')
            if name in specs or name not in JOINTS:
                raise ValueError(f'noncanonical or duplicate hardware joint: {name}')
            p = _params(joint)
            try:
                can_id = int(p['can_id'])
                direction = float(p['direction'])
                lower, upper = float(p['lower_limit']), float(p['upper_limit'])
            except (KeyError, ValueError) as exc:
                raise ValueError(f'{name}: invalid/missing static configuration') from exc
            if (direction not in (-1., 1.) or not 1 <= can_id <= 127
                    or not all(math.isfinite(v) for v in (lower, upper)) or lower >= upper):
                raise ValueError(f'{name}: invalid direction, CAN ID or limits')
            if (bus, can_id) in bus_ids:
                raise ValueError(f'duplicate CAN ID {can_id} on {bus}')
            bus_ids.add((bus, can_id))
            gripper = name.endswith('_gripper')
            interface = p.get('interface_type', 'joint_position')
            if interface != ('gripper_opening' if gripper else 'joint_position'):
                raise ValueError(f'{name}: incorrect raw interface type')
            specs[name] = JointSpec(name, can_id, int(direction), lower, upper, gripper,
                                    plugin == 'lite_driver/LiteDriverSystem')
    expected = JOINTS if robot_mode == 'arms_grippers' else ARM_JOINTS
    if set(specs) != set(expected):
        raise ValueError(f'raw model must contain exactly canonical {len(expected)} joints')
    return {name: specs[name] for name in expected}


class _UniqueLoader(yaml.SafeLoader):
    pass


def _unique_mapping(loader, node, deep=False):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if not isinstance(key, str) or key in result:
            raise ValueError('calibration YAML has nonstring or duplicate keys')
        result[key] = loader.construct_object(value_node, deep=deep)
    return result


_UniqueLoader.add_constructor(
    yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _unique_mapping)


def _number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f'{label} must be a finite number')
    return float(value)


def validate_entry(name, entry, *, allow_invalid_span=False):
    if not isinstance(entry, dict):
        raise ValueError(f'{name}: calibration entry must be a mapping')
    can_id = _number(entry.get('id'), f'{name}.id')
    if not can_id.is_integer() or not 1 <= can_id <= 127:
        raise ValueError(f'{name}: invalid CAN ID')
    if _number(entry.get('direction'), f'{name}.direction') not in (-1., 1.):
        raise ValueError(f'{name}: invalid direction')
    _number(entry.get('homing_offset'), f'{name}.homing_offset')
    if (name.endswith('_gripper') or entry.get('interface_type') == 'gripper_opening'
            or 'closed_position' in entry or 'open_position' in entry):
        if entry.get('interface_type') != 'gripper_opening':
            raise ValueError(f'{name}: gripper_opening interface is required')
        closed = _number(entry.get('closed_position'), f'{name}.closed_position')
        opened = _number(entry.get('open_position'), f'{name}.open_position')
        # Endpoints are direction-adjusted raw motor radians.
        span = closed - opened
        mc_window = entry['direction'] == -1 and 325 <= math.degrees(-span) <= 335
        if not allow_invalid_span and not mc_window and (not math.isfinite(span) or span < .05):
            raise ValueError(f'{name}: closed-open gripper span must be at least 0.05 raw radians')
    elif entry.get('interface_type', 'joint_position') != 'joint_position':
        raise ValueError(f'{name}: joint_position interface is required')


class CalibrationData(dict):
    """Validated entries with the exact bytes observed before capture."""

    def __init__(self, values, fingerprint):
        super().__init__(values)
        self.fingerprint = fingerprint


def _fingerprint(path):
    return hashlib.sha256(path.read_bytes()).digest() if path.exists() else None


def load_existing(path, *, repair_grippers=None, preserve_invalid_spans=False):
    """Never silently discard a damaged calibration file during a partial save."""
    path = Path(path)
    if not path.exists():
        return CalibrationData({}, None)
    raw = path.read_bytes()
    try:
        data = yaml.load(raw, Loader=_UniqueLoader)
    except yaml.YAMLError as exc:
        raise ValueError(f'existing calibration YAML is invalid: {exc}') from exc
    if not isinstance(data, dict):
        raise ValueError('existing calibration YAML must be a mapping')
    for name, entry in data.items():
        spec = (repair_grippers or {}).get(name)
        repair = (spec is not None and spec.is_gripper and isinstance(entry, dict)
                  and entry.get('id') == spec.can_id and entry.get('direction') == spec.direction)
        # Only finite, structurally complete endpoints for this exact hardware
        # may be replaced by a new explicit gripper sweep. Nothing is guessed.
        # Independent arm calibration must not be blocked by finite legacy
        # gripper endpoints. Preserve their exact values, never reuse them as
        # valid endpoints. Hardware startup validates every enabled joint.
        validate_entry(name, entry, allow_invalid_span=repair or preserve_invalid_spans)
    return CalibrationData(data, hashlib.sha256(raw).digest())


def validate_mc_entry(spec, entry):
    validate_entry(spec.name, entry)
    if entry['id'] != spec.can_id or entry['direction'] != spec.direction:
        raise ValueError(f'{spec.name}: 标定 ID/方向与当前电机模型不一致，请重新标定')
    if not spec.is_gripper and entry.get('interface_type', 'joint_position') != 'joint_position':
        raise ValueError(f'{spec.name}: 双臂必须使用 joint_position 标定')
    if spec.is_gripper:
        degrees = math.degrees(entry['open_position'] - entry['closed_position'])
        if not 325 <= degrees <= 335:
            raise ValueError(f'{spec.name}: 夹爪闭合到张开的有符号行程 {degrees:.2f}° 不在 325–335°；请重新标定')


def validate_for_spec(spec, entry):
    """One per-axis gate shared by reuse decisions, save reports and tests.

    Reference ``_validate_calibration_data`` semantics: the saved ID and
    direction must still match the current motor model, the gripper endpoint
    span must stay inside the 330° mechanism window, and every arm needs a
    finite homing offset. The legacy ``bar_robstride`` backend keeps its own
    endpoint sign convention (closed > open), so it is checked without the
    motor-controller helper.
    """
    if spec.motor_controller:
        validate_mc_entry(spec, entry)
        return
    if spec.is_gripper and isinstance(entry, dict):
        if 'closed_position' in entry and 'open_position' in entry:
            closed = entry['closed_position']
            opened = entry['open_position']
            if isinstance(closed, (int, float)) and isinstance(opened, (int, float)) \
                    and not isinstance(closed, bool) and not isinstance(opened, bool):
                if closed <= opened:
                    raise ValueError(
                        f'{spec.name}: 夹爪闭合端必须大于全开端（方向约定不符），请重新标定')
                degrees = math.degrees(closed - opened)
                if not (GRIPPER_OPEN_SPAN_DEG - GRIPPER_SPAN_TOLERANCE_DEG
                        <= degrees <= GRIPPER_OPEN_SPAN_DEG + GRIPPER_SPAN_TOLERANCE_DEG):
                    raise ValueError(
                        f'{spec.name}: 夹爪闭合到张开的行程 {degrees:.2f}° 不在 325–335°；'
                        '请重新标定')
    validate_entry(spec.name, entry)
    if entry.get('id') != spec.can_id or entry.get('direction') != spec.direction:
        raise ValueError(f'{spec.name}: 标定 ID/方向与当前电机模型不一致，请重新标定')


def gripper_endpoints(spec, *, low, high, reference=None):
    """Closed endpoint from hardware plus the inferred nominal open endpoint.

    ``lite_driver`` publishes direction-applied raw radians and its 330°
    mechanism closes at the low end (``default_closed_deg=0`` <
    ``default_open_deg=330``). The legacy ``bar_robstride`` backend keeps the
    opposite sign convention used by the previous full-sweep capture, so its
    closed end is the high sample. ``reference`` overrides the observed closed
    end with a stable median (the quick method holds the gripper closed).
    """
    if not (math.isfinite(low) and math.isfinite(high)):
        raise ValueError(f'{spec.name}: 夹爪没有有效的闭合端采样，请重新采集')
    span = math.radians(GRIPPER_OPEN_SPAN_DEG)
    if reference is not None:
        closed = float(reference)
    else:
        closed = float(low if spec.motor_controller else high)
    opened = closed + span if spec.motor_controller else closed - span
    return closed, opened


def matching_gripper(spec, entry):
    """True only when a saved endpoint may be reused without resampling."""
    if not isinstance(entry, dict):
        return False
    try:
        validate_for_spec(spec, entry)
    except (ValueError, TypeError, KeyError):
        return False
    return entry.get('interface_type') == 'gripper_opening'


def describe_entry(spec, entry):
    """Human-readable ID/direction/travel line for the calibration report."""
    parts = [f'ID {spec.can_id}', f'方向 {spec.direction}']
    if spec.is_gripper:
        closed = float(entry['closed_position'])
        opened = float(entry['open_position'])
        parts.append(f'闭合端 {closed:+.5f} rad / 全开端 {opened:+.5f} rad '
                     f'（{abs(math.degrees(opened - closed)):.1f}°）')
    else:
        parts.append(f'homing_offset {float(entry["homing_offset"]):+.6f} rad')
    return ' / '.join(parts)


def axis_report(specs, entries, *, selected=None):
    """Per-axis verification rows shared by the report and the machine markers.

    ``state`` is ``ok``, ``preserved`` (advanced partial save, not recaptured),
    ``preserved-invalid``, ``failed`` or ``missing``.
    """
    rows = []
    for name, spec in specs.items():
        entry = entries.get(name)
        row = {'name': name, 'id': spec.can_id, 'direction': spec.direction,
               'kind': 'gripper' if spec.is_gripper else 'arm',
               'state': 'ok', 'detail': ''}
        if entry is None:
            if selected is not None and name not in selected:
                row.update(state='preserved-missing',
                           detail='本次未重采，文件中也没有该轴')
            else:
                row.update(state='missing', detail='缺少标定数据')
            rows.append(row)
            continue
        if selected is not None and name not in selected:
            try:
                validate_entry(name, entry)
            except ValueError as exc:
                row.update(state='preserved-invalid', detail=str(exc))
            else:
                row.update(state='preserved', detail=describe_entry(spec, entry))
            rows.append(row)
            continue
        try:
            validate_for_spec(spec, entry)
        except (ValueError, TypeError, KeyError) as exc:
            row.update(state='failed', detail=str(exc))
        else:
            row.update(detail=describe_entry(spec, entry))
        rows.append(row)
    return rows


def verification_report(specs, entries, *, selected=None):
    """Validate every axis and return (ok, lines) for the operator report."""
    ok, lines = True, []
    for row in axis_report(specs, entries, selected=selected):
        state = row['state']
        if state in ('failed', 'missing', 'preserved-invalid'):
            ok = False
        label = {'ok': '[通过]', 'failed': '[未通过]', 'missing': '[未通过]',
                 'preserved': '[保留]', 'preserved-missing': '[保留]',
                 'preserved-invalid': '[保留未核对]'}[state]
        lines.append(f'  {row["name"]}: {label} {row["detail"]}'.rstrip())
    return ok, lines


def _marker(prefix, payload):
    print(prefix + json.dumps(payload, ensure_ascii=False), flush=True)


def progress_marker(stage, detail, *, total=PROGRESS_TOTAL):
    """Emit the reference-style stage line consumed by both consoles."""
    if stage not in PROGRESS_STAGES:
        raise ValueError(f'unknown calibration stage: {stage}')
    label, step = PROGRESS_STAGES[stage]
    _marker(PROGRESS_PREFIX, {'stage': stage, 'label': label, 'detail': detail,
                              'step': step, 'total': total})


_SYS_CLASS_NET = Path('/sys/class/net')
_CAN_BUS_KEYS = ('can_interface_left', 'can_interface_right')


def can_port_inventory(root=None):
    """Map SocketCAN interface names to their USB adapter serial numbers.

    Mirrors ``scripts/vr_can.list_can_ports`` without importing the operator
    GUI package from the installed ROS node.
    """
    root = Path(root) if root is not None else _SYS_CLASS_NET
    ports = {}
    try:
        entries = sorted(root.iterdir())
    except OSError:
        return ports
    for entry in entries:
        try:
            if (entry / 'type').read_text(encoding='utf-8').strip() != '280':
                continue
            serial = ''
            device = ((entry / 'device').resolve(strict=True)
                      if (entry / 'device').exists() else None)
            if device is not None:
                for parent in (device, *device.parents):
                    if (parent / 'idVendor').is_file():
                        if (parent / 'serial').is_file():
                            serial = (parent / 'serial').read_text(
                                encoding='utf-8').strip()
                        break
            ports[entry.name] = serial
        except (OSError, ValueError):
            continue
    return ports


def verify_can_binding(hardware_config, ports=None):
    """Require both USB adapter serials to still resolve to the configured buses.

    The reference station refuses to replace a calibration when its robot
    binding no longer matches. On this single-host dual-CAN variant the
    binding lives in the hardware YAML: ``buses.left_can_serial`` and
    ``buses.right_can_serial`` must each map to exactly the recorded interface.
    An unbound inventory only checks the bus names, matching
    ``vr_can.resolve_can_config``.
    """
    path = Path(hardware_config)
    try:
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
    except (OSError, UnicodeError, yaml.YAMLError) as exc:
        raise ValueError(f'无法读取硬件配置以核对 CAN 串号：{path}（{exc}）') from exc
    buses = data.get('buses') if isinstance(data, dict) else None
    if not isinstance(buses, dict):
        raise ValueError(f'硬件配置缺少 buses，无法核对 CAN 串号：{path}')
    expected = {key: buses.get(key) for key in _CAN_BUS_KEYS}
    if any(not isinstance(value, str) or not value for value in expected.values()):
        raise ValueError(f'硬件配置缺少有效 CAN 总线名：{path}')
    serials = {side: buses.get(f'{side}_can_serial') for side in ('left', 'right')}
    report = {'bound': False, 'left': {}, 'right': {}}
    if all(serial is None for serial in serials.values()):
        report['note'] = '硬件配置未绑定 USB 串号，本次只核对总线名'
        return report
    if (any(not isinstance(serial, str) or not serial.strip()
            for serial in serials.values())
            or len(set(serials.values())) != 2):
        raise ValueError('CAN 串号绑定核对失败：左右臂必须各绑定一个不同且非空的 USB 串号')
    if ports is None:
        ports = can_port_inventory()
    for side in ('left', 'right'):
        serial = serials[side]
        recorded = buses[f'can_interface_{side}']
        matches = sorted(name for name, value in ports.items() if value == serial)
        if len(matches) != 1:
            raise ValueError(
                f'CAN 串号绑定核对失败：{side} 的 USB 串号 {serial} 对应 {len(matches)} 个 '
                'CAN 接口；请核对适配器接线并重新记录端口')
        if matches[0] != recorded:
            raise ValueError(
                f'CAN 串号绑定核对失败：{side} 的 USB 串号 {serial} 现在是 {matches[0]}，'
                f'硬件配置记录为 {recorded}；请重新记录端口后再标定')
        report[side] = {'serial': serial, 'bus': matches[0]}
    report['bound'] = True
    return report


def describe_can_binding(report):
    if not report:
        return 'CAN 串号绑定：未核对'
    if not report.get('bound'):
        return 'CAN 串号绑定：' + (report.get('note') or '未绑定')
    return ('CAN 串号绑定：左 ' + report['left']['serial'] + ' → ' + report['left']['bus']
            + '；右 ' + report['right']['serial'] + ' → ' + report['right']['bus'])


def save_calibration(path, entries, existing, *, cancelled=lambda: False):
    """Validate, back up, then atomically replace; preserve all unselected joints."""
    path = Path(path)
    if not entries:
        raise ValueError('no joints selected; calibration was not written')
    result = dict(existing)
    result.update(entries)
    for name, entry in result.items():
        # Only selected entries acquire new validity from this capture. An
        # unrelated gripper may still need its own explicit endpoint sweep.
        validate_entry(name, entry, allow_invalid_span=name not in entries)

    def unchanged():
        if isinstance(existing, CalibrationData):
            same = _fingerprint(path) == existing.fingerprint
        else:
            same = load_existing(path, preserve_invalid_spans=True) == existing
        if not same:
            raise ValueError('calibration file changed during capture; restart calibration')

    unchanged()
    if cancelled():
        raise InterruptedError('calibration cancelled; no file written')
    path.parent.mkdir(parents=True, exist_ok=True)
    backup = None
    if path.exists():
        backup = path.with_name(path.name + f'.bak-{time.time_ns()}')
        shutil.copy2(path, backup)
    descriptor, temporary = tempfile.mkstemp(prefix='.' + path.name, dir=path.parent)
    try:
        with os.fdopen(descriptor, 'w') as stream:
            yaml.safe_dump(result, stream, sort_keys=False)
            stream.flush()
            os.fsync(stream.fileno())
        if cancelled():
            raise InterruptedError('calibration cancelled; no file written')
        unchanged()
        # Reading/hashing the original can yield while an operator cancellation
        # arrives. Recheck at the commit boundary, after the final file check.
        if cancelled():
            raise InterruptedError('calibration cancelled; no file written')
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)
    return backup


def sample_value_from_joint(spec, joint_position):
    """Convert a ``/joint_states`` position into the raw sample for calibration.

    This mirrors ``lite_calibration.calibration.sample_value_from_joint``:

    * arm joints are published in joint coordinates under the identity
      calibration (``homing_offset=0``, turn folding off), so
      ``raw = direction * position``;
    * the Lite driver publishes gripper openings in metres, so the direction-
      applied raw position is recovered from the probe endpoints;
    * the legacy ``bar_robstride`` backend publishes the direction-applied raw
      position directly, so it is used unchanged.
    """
    if spec.is_gripper:
        if spec.motor_controller:
            return gripper_raw_from_joint(spec, joint_position)
        return float(joint_position)
    return spec.direction * float(joint_position)


def gripper_raw_from_joint(spec, joint_position,
                           probe_closed=GRIPPER_PROBE_CLOSED,
                           probe_open=GRIPPER_PROBE_OPEN):
    """Recover a Lite gripper's direction-applied raw position from its opening.

    Inverts the driver's probe mapping exactly:

        opening    = (joint - lower) / (upper - lower)
        signed_raw = probe_closed + opening * (probe_open - probe_closed)

    The probe endpoints are wide enough that the driver's clamp never engages,
    so the inversion is exact. A saturated opening (already clamped) means the
    bringup did not mount the probe calibration file.
    """
    if not (math.isfinite(spec.lower) and math.isfinite(spec.upper)):
        raise ValueError(f'{spec.name}: 夹爪缺少 lower/upper 限位，无法反解原始位置')
    span = spec.upper - spec.lower
    if not math.isfinite(span) or span <= 0.0:
        raise ValueError(f'{spec.name}: 夹爪 upper_limit 必须大于 lower_limit')
    if not math.isfinite(joint_position):
        raise ValueError(f'{spec.name}: 开度非有限值')
    opening = (joint_position - spec.lower) / span
    if opening <= 1e-9 or opening >= 1.0 - 1e-9:
        raise ValueError(
            f'{spec.name}: 开度 {opening:.6f} 已贴到端点，原始位置不可反推；'
            '通常意味着 bringup 未挂夹爪探针标定文件')
    return probe_closed + opening * (probe_open - probe_closed)


class CalibrationCollector:
    """Pure capture: only complete, newly received joint snapshots count as samples."""

    def __init__(self, specs, method):
        if method not in ('ii_pose', 'range'):
            raise ValueError('method must be ii_pose or range')
        self.specs, self.method = dict(specs), method
        self.last_stamp_ns = 0
        self.last_fresh = -math.inf
        self.latest = None
        self.error = ''
        self.active = False
        self.begin(0.)
        self.active = False

    def begin(self, now):
        self.started = now
        self.samples = {name: [] for name in self.specs}
        self.extrema = {name: [math.inf, -math.inf] for name in self.specs}
        self.count = 0
        self.capture_error = ''
        self.finished = None
        self.active = True

    def freeze(self, now=None):
        self.active = False
        self.finished = now if now is not None else getattr(self, '_last_capture', self.started)

    def ingest(self, message, *, now, source_age_s=0.):
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        try:
            if (stamp_ns <= self.last_stamp_ns or stamp_ns <= 0
                    or not math.isfinite(source_age_s)
                    or not 0 <= source_age_s <= FEEDBACK_TIMEOUT):
                raise ValueError('stale, duplicate or invalid ROS feedback timestamp')
            names = list(message.name)
            positions = list(message.position)
            if (len(names) != len(positions) or len(set(names)) != len(names)
                    or not set(self.specs).issubset(names)):
                raise ValueError('incomplete or duplicate hardware feedback')
            by_name = dict(zip(names, positions))
            raw_values = {}
            for name, spec in self.specs.items():
                try:
                    value = sample_value_from_joint(spec, by_name[name])
                except (TypeError, ValueError) as exc:
                    raise ValueError(f'{name}: {exc}') from exc
                if not math.isfinite(value):
                    raise ValueError(f'{name}: nonfinite hardware feedback')
                raw_values[name] = value
        except (ValueError, TypeError, AttributeError) as exc:
            self.error = str(exc)
            if self.active and self.method == 'ii_pose':
                self.capture_error = self.error
            return False
        self.last_stamp_ns = stamp_ns
        self.last_fresh = now
        self.error = ''
        if not self.active or now - source_age_s < self.started:
            return True
        if self.method == 'ii_pose' and self.count and now - self._last_capture > FEEDBACK_TIMEOUT:
            self.capture_error = 'CAN feedback gap during reference capture; retry'
        self._last_capture = now
        self.count += 1
        for name, value in raw_values.items():
            low, high = self.extrema[name]
            self.extrema[name] = [min(low, value), max(high, value)]
            if self.method == 'ii_pose' and len(self.samples[name]) < 2000:
                self.samples[name].append(value)
        return True

    def _require_reference_capture(self, label):
        """Quick-method capture gates shared by the arm pose and closed gripper."""
        if self.capture_error:
            raise ValueError(self.capture_error)
        if self.count < 20:
            raise ValueError(f'{label}需要至少 20 个新的完整 CAN 帧（当前 {self.count}）')
        if self.finished is None or self.finished - self.started < 1.:
            raise ValueError(f'{label}必须稳定保持至少 1 秒')

    def arm_entries(self, names=None):
        names = tuple(names if names is not None else ARM_JOINTS)
        if not names:
            return {}
        if self.method == 'ii_pose':
            self._require_reference_capture('参考零位')
        entries = {}
        references = dict(zip(ARM_JOINTS, DEMO_HOME['left'] + DEMO_HOME['right']))
        for name in names:
            spec = self.specs[name]
            low, high = self.extrema[name]
            if not math.isfinite(low) or not math.isfinite(high):
                raise ValueError(f'{name}: no fresh samples')
            if self.method == 'ii_pose':
                if not spec.lower <= references[name] <= spec.upper:
                    raise ValueError(f'{name}: II-pose reference is outside configured limits')
                if high - low >= ENCODER_TOLERANCE:
                    raise ValueError(f'{name}: II-pose moved at least 1 degree; retry')
                # raw = direction * q, so offset = raw - direction * reference.
                offset = statistics.median(self.samples[name]) - spec.direction * references[name]
            else:
                span = high - low
                expected = spec.upper - spec.lower
                if span < .95 * expected:
                    raise ValueError(
                        f'{name}: sweep {span:.4f} rad is below 95% of {expected:.4f}')
                if span > 1.05 * expected + ENCODER_TOLERANCE:
                    raise ValueError(
                        f'{name}: sweep exceeds 105% + 1 degree; verify hardware/model')
                # raw = direction * q; map the extrema back to the joint side the
                # same way lite_calibration.solve_homing_offset does.
                joint_lo = spec.direction * low
                joint_hi = spec.direction * high
                if joint_lo > joint_hi:
                    joint_lo, joint_hi = joint_hi, joint_lo
                offset = spec.direction * ((joint_lo - spec.lower) + (joint_hi - spec.upper)) / 2.
            entries[name] = {'id': spec.can_id, 'direction': spec.direction,
                             'homing_offset': float(offset)}
        return entries

    def gripper_entries(self, names=None, *, stable=False):
        """Gripper entries from the measured closed end and the nominal 330° span.

        ``stable`` is the quick method: the operator holds the closed end for one
        second and the median of the frames is used, so a stray first sample
        cannot move the endpoint. The range method uses the lowest observed
        endpoint (highest for the legacy backend) while the gripper is swept
        from slightly open to closed.
        """
        if stable:
            self._require_reference_capture('夹爪闭合端')
        entries = {}
        for name in (names if names is not None else tuple(
                name for name, spec in self.specs.items() if spec.is_gripper)):
            spec = self.specs[name]
            low, high = self.extrema[name]
            if not math.isfinite(low) or not math.isfinite(high):
                raise ValueError(f'{name}: 没有夹爪闭合端采样，请轻合到机械全闭端后重试')
            if stable and high - low >= ENCODER_TOLERANCE:
                raise ValueError(
                    f'{name}: 闭合端采样期间移动 {math.degrees(high - low):.2f}°；'
                    '请轻合到机械全闭端并保持静止')
            reference = statistics.median(self.samples[name]) if stable else None
            closed, opened = gripper_endpoints(
                spec, low=low, high=high, reference=reference)
            entry = {'id': spec.can_id, 'direction': spec.direction,
                     'homing_offset': 0., 'interface_type': 'gripper_opening',
                     'closed_position': float(closed),
                     'open_position': float(opened)}
            validate_for_spec(spec, entry)
            entries[name] = entry
        return entries


class CalibrationNode:
    """ROS adapter kept separate from the capture and file validation logic."""

    def __init__(self, robot_mode, *, context=None,
                 robot_description_topic='/robot_description'):
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        self.node = Node('calibrate_vr', context=context)
        self.robot_mode = robot_mode
        self.lock = threading.RLock()
        self.collector = None
        self.description = None
        self.description_topic = robot_description_topic
        self.sources = {}
        self.fatal = ''
        self.method = 'ii_pose'
        self._urdf_sub = self.node.create_subscription(
            String, robot_description_topic, self._description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self._state_sub = self.node.create_subscription(
            JointState, '/joint_states',
            self._feedback, qos_profile_sensor_data)

    def _source(self, topic):
        # Jazzy's rclpy message-info dict has no publisher GID. Verify the
        # unique graph endpoint instead; the GUI also isolates the model topic.
        endpoints = self.node.get_publishers_info_by_topic(topic)
        labels = [f'{endpoint.node_namespace.rstrip("/")}/{endpoint.node_name}'
                  f' (gid={bytes(endpoint.endpoint_gid).hex()})' for endpoint in endpoints]
        if len(endpoints) > 1:
            raise ValueError(f'标定数据源冲突：{topic} 有多个发布者：' + ', '.join(labels))
        if not endpoints:
            raise ValueError(f'标定数据源消失：{topic}；请检查本次标定进程')
        gid = bytes(endpoints[0].endpoint_gid).hex()
        previous = self.sources.get(topic)
        source = labels[0]
        if previous is not None and previous[0] != gid:
            raise ValueError(f'标定数据源改变：{topic}；原来源 {previous[1]}；'
                             f'新来源 {source}。请结束冲突会话后重新标定')
        self.sources[topic] = (gid, source)
        return source

    def _fault(self, reason):
        # Preserve the first cause; stopping feedback after a model/source
        # fault must not turn that cause into a misleading CAN timeout.
        if not self.fatal:
            self.fatal = reason
            if self.collector is not None:
                self.collector.freeze(time.monotonic())
            self.node.get_logger().error('标定已中止，本次未保存：' + reason)

    def _description(self, message):
        with self.lock:
            if self.fatal:
                return
            try:
                source = self._source(self.description_topic)
                if self.description is not None and message.data != self.description:
                    old = hashlib.sha256(self.description.encode()).hexdigest()[:16]
                    new = hashlib.sha256(message.data.encode()).hexdigest()[:16]
                    raise ValueError(
                        '机器人描述发生变化，须重新标定（robot_description changed）：'
                        f'{self.description_topic}；{source}；SHA256 {old} -> {new}')
                if self.collector is None:
                    specs = parse_description(message.data, self.robot_mode)
                    self.collector = CalibrationCollector(specs, self.method)
                    self.description = message.data
                    digest = hashlib.sha256(message.data.encode()).hexdigest()[:16]
                    self.node.get_logger().info(
                        f'标定模型来源：{self.description_topic}；{source}；SHA256 {digest}')
            except (ValueError, ET.ParseError) as exc:
                self._fault(str(exc))

    def _feedback(self, message):
        with self.lock:
            if self.collector is None or self.fatal:
                return
            try:
                self._source('/joint_states')
            except ValueError as exc:
                self._fault(str(exc))
                return
            stamp = message.header.stamp
            stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            age = (self.node.get_clock().now().nanoseconds - stamp_ns) / 1.e9
            self.collector.ingest(message, now=time.monotonic(), source_age_s=age)


def _prompt(phase, text, *, check=None):
    print(text, flush=True)
    print(PROMPT_PREFIX + phase, flush=True)
    if check is None:
        return input().strip()
    # A model/source fault must end a manual sweep immediately, without
    # waiting for the operator to finish moving both arms and press Save.
    while True:
        check()
        ready, _, _ = select.select([sys.stdin], [], [], .05)
        if ready:
            line = sys.stdin.readline()
            check()
            if not line:
                raise EOFError('标定输入已关闭，本次未保存')
            return line.strip()


def _waiting():
    print(PROMPT_PREFIX + 'waiting', flush=True)


def _select(specs, response):
    if response == '1':
        return list(specs)
    if response == '2':
        return [name for name, spec in specs.items() if not spec.is_gripper]
    if response == '3':
        return [name for name, spec in specs.items() if spec.is_gripper]
    ids = [part.strip() for part in response.split(',')]
    if not ids or any(not part.isdigit() for part in ids):
        raise ValueError('请输入逗号分隔的 CAN ID')
    requested = set(map(int, ids))
    names = [name for name, spec in specs.items() if spec.can_id in requested]
    if requested != {specs[name].can_id for name in names}:
        raise ValueError('CAN ID 不在当前模型中')
    return names


def capture_report(collector, *, arm_entries=None, gripper_entries=None, names=None,
                   gripper_sources=None):
    """Report frozen progress without replacing save-time validation."""
    lines = [f'采集快照：{collector.count} 个新 CAN 完整帧；方法 {collector.method}']
    for name, spec in collector.specs.items():
        if names is not None and name not in names:
            continue
        low, high = collector.extrema[name]
        span = high - low
        try:
            if spec.is_gripper:
                if name in (gripper_entries or {}):
                    entry = gripper_entries[name]
                    source = (gripper_sources or {}).get(name, '已有夹爪端点')
                    lines.append(
                        f'  {name}: {source}；闭合端 '
                        f'{float(entry["closed_position"]):+.5f} rad / 全开端 '
                        f'{float(entry["open_position"]):+.5f} rad [合格]')
                    continue
                entry = collector.gripper_entries([name])[name]
                detail = (f'闭合端 {float(entry["closed_position"]):+.5f} rad；'
                          f'全开按 {GRIPPER_OPEN_SPAN_DEG:.0f}° 名义行程推算 '
                          f'{float(entry["open_position"]):+.5f} rad')
            elif arm_entries is not None and collector.method == 'ii_pose':
                lines.append(f'  {name}: 自然下垂参考零位已稳定采集 [合格]')
                continue
            else:
                collector.arm_entries([name])
                if collector.method == 'range':
                    expected = spec.upper - spec.lower
                    detail = f'跨度 {span:.4f} / 理论 {expected:.4f} rad ({span / expected:.1%})'
                else:
                    detail = f'稳定跨度 {math.degrees(span):.3f}° / 上限1°'
            lines.append(f'  {name}: {detail} [合格]')
        except ValueError as exc:
            lines.append(f'  {name}: [未合格] {exc}')
    return '\n'.join(lines)


POSE_READY_TEXT = (
    '快速标定：固定底座，让空载双臂自然下垂，伸直双肘，'
    '肩部旋转和手腕对齐实体中立标记，保持静止后按 Enter 采集 1 秒。')
GRIPPER_QUICK_TEXT = (
    '缺少合格夹爪端点：{names}。请把两个夹爪轻合到机械全闭端并保持静止，'
    '按 Enter 采集 1 秒；全开端按名义 330° 行程推算。')
RANGE_TEXT = (
    '完整标定：托稳各段，逐关节手动缓慢扫至两端机械限位（至少理论行程 95%）；'
    '左右夹爪从微张轻合至闭合端，完成后按 Enter。')
GRIPPER_ONLY_TEXT = (
    '夹爪独立重采：请把两个夹爪轻合到机械全闭端，完成后按 Enter；'
    '全开端按名义 330° 行程推算，已有双臂标定保留。')


def _interactive(adapter, args, cancelled):
    def check():
        if cancelled():
            raise InterruptedError('标定已取消，本次未保存')
        if adapter.fatal:
            raise ValueError(adapter.fatal)

    def prompt(phase, text):
        return _prompt(phase, text, check=check)

    joint_group = getattr(args, 'joint_group', 'all')
    if joint_group not in ('all', 'arms', 'grippers'):
        raise ValueError('joint_group must be all, arms or grippers')
    # Every method now finishes all 16 axes in one pass and saves automatically.
    # The old save menu is only kept for the advanced arms/grippers exports.
    auto_save = getattr(args, 'auto_save', False) or joint_group == 'all'
    deadline = time.monotonic() + 15.
    while time.monotonic() < deadline:
        if cancelled() or adapter.fatal:
            raise ValueError(adapter.fatal or '标定已取消')
        with adapter.lock:
            collector = adapter.collector
            if (collector is not None
                    and time.monotonic() - collector.last_fresh < FEEDBACK_TIMEOUT):
                break
        time.sleep(.02)
    else:
        detail = collector.error if collector is not None else '没有 raw robot_description'
        raise ValueError('等待有效 /joint_states 反馈超时：' + detail)
    selected = {name: spec for name, spec in collector.specs.items()
                if joint_group == 'all' or spec.is_gripper == (joint_group == 'grippers')}
    if not selected:
        raise ValueError('当前机器人模式没有所选标定关节')
    try:
        existing = load_existing(args.output, repair_grippers=selected,
                                 preserve_invalid_spans=joint_group == 'arms')
    except ValueError as exc:
        if joint_group != 'all':
            raise
        # The main flow replaces every axis, so a legacy file that no longer
        # passes strict validation must not block the recovery calibration. The
        # original bytes are still fingerprinted and backed up before the write.
        print(f'原标定文件未通过严格核对，本次重新标定全部 16 轴并保留原文件备份：{exc}',
              flush=True)
        existing = CalibrationData({}, _fingerprint(Path(args.output)))
    for name, entry in existing.items():
        if name not in selected:
            try:
                validate_entry(name, entry)
            except ValueError as exc:
                print(f'保留未选中关节的原始数据：{exc}。'
                      '该关节尚未标定合格，含夹爪真机连接将拒绝；请另做夹爪标定。', flush=True)
    # The reference checks the adapter binding before replacing a calibration.
    hardware_config = getattr(args, 'hardware_config', None)
    binding = None
    if hardware_config:
        binding = verify_can_binding(hardware_config)
        print(describe_can_binding(binding), flush=True)
    print(f'{len(selected)} 个标定轴的 CAN 反馈已就绪；方法 {collector.method}。', flush=True)
    progress_marker('sample', (
        '完整标定需要逐轴轻扫两端，两个夹爪分别从微张轻合至闭合端。'
        if args.method == 'range' else
        '快速标定需要空载双臂自然下垂，双肘伸直，肩部旋转和手腕对齐实体中立标记。'))

    def fresh():
        with adapter.lock:
            if adapter.fatal:
                raise ValueError(adapter.fatal)
            if time.monotonic() - collector.last_fresh > FEEDBACK_TIMEOUT:
                raise ValueError('CAN 反馈中断，请恢复后重试')

    def reference_capture(phase, text):
        """One stable second of fresh frames, as in the reference quick method."""
        prompt(phase, text)
        if cancelled():
            raise InterruptedError('标定已取消，本次未保存')
        if adapter.fatal:
            raise ValueError(adapter.fatal)
        _waiting()
        with adapter.lock:
            collector.begin(time.monotonic())
        until = time.monotonic() + 1.
        while time.monotonic() < until and not cancelled() and not adapter.fatal:
            time.sleep(.01)
        with adapter.lock:
            collector.freeze(time.monotonic())
            if adapter.fatal:
                raise ValueError(adapter.fatal)
            fresh()

    def sweep_capture(phase, text):
        """Operator moves the joints, then Enter freezes the sweep."""
        with adapter.lock:
            collector.begin(time.monotonic())
        prompt(phase, text)
        if cancelled():
            raise InterruptedError('标定已取消，本次未保存')
        with adapter.lock:
            collector.freeze()
            if adapter.fatal:
                raise ValueError(adapter.fatal)
            fresh()

    def summary_line(names):
        count = len(names)
        label = '16 轴' if count == 16 else f'{count} 轴'
        if hardware_config and binding is not None and binding.get('bound'):
            return f'{label}标定和序列号已核对。'
        if hardware_config:
            return f'{label}标定已核对（硬件配置未绑定 USB 串号，仅核对总线名）。'
        return f'{label}标定已核对（未提供硬件配置，未核对 CAN 串号）。'

    def report_result(ok, message, *, axis=None, gripper_mode=None, grippers=None):
        _marker(RESULT_PREFIX, {
            'ok': bool(ok), 'message': message, 'axis': axis or [],
            'gripper_mode': gripper_mode, 'grippers': grippers or []})

    def save_selected(names, saved_arms, saved_grippers):
        arms = [name for name in names if not collector.specs[name].is_gripper]
        grippers = [name for name in names if collector.specs[name].is_gripper]
        with adapter.lock:
            if adapter.fatal:
                raise ValueError(adapter.fatal)
            entries = {}
            if arms:
                if args.method == 'ii_pose' and saved_arms:
                    entries.update({name: saved_arms[name] for name in arms})
                else:
                    entries.update(collector.arm_entries(arms))
            for name in grippers:
                entries[name] = (saved_grippers[name] if name in saved_grippers
                                 else collector.gripper_entries(
                                     [name], stable=args.method == 'ii_pose')[name])
            progress_marker('save', f'正在验证 {len(names)} 轴的 ID/方向/行程和 CAN 串号绑定。')
            print(f'正在验证 {len(names)} 个标定轴的 ID/方向/行程…', flush=True)
            # Unselected axes are preserved from the loaded file, so the report
            # must show them as retained instead of missing.
            report_entries = dict(existing)
            report_entries.update(entries)
            ok, lines = verification_report(selected, report_entries, selected=names)
            print('\n'.join(lines), flush=True)
            if not ok:
                report_result(False, '逐轴校验未通过，本次未写入文件',
                              axis=axis_report(selected, report_entries, selected=names))
                raise ValueError('逐轴校验未通过，本次未写入文件')
            if hardware_config:
                verify_can_binding(hardware_config)
            # The source/model callbacks use this same lock. Keep their fatal
            # decision and the atomic file commit mutually exclusive, rather
            # than releasing the lock between validation and replacement.
            backup = save_calibration(
                args.output, entries, existing,
                cancelled=lambda: cancelled() or bool(adapter.fatal))
        print(f'标定已保存：{Path(args.output).resolve()}', flush=True)
        if backup:
            print(f'原文件备份：{backup}', flush=True)
        try:
            # Partial saves keep unselected joints verbatim; a legacy gripper may
            # still be structurally readable without being valid for startup.
            persisted = load_existing(args.output, repair_grippers=selected,
                                      preserve_invalid_spans=True)
        except ValueError as exc:
            raise ValueError(f'标定已写入但回读校验失败：{exc}') from exc
        ok, _ = verification_report(selected, persisted, selected=names)
        if not ok:
            if backup is not None:
                shutil.copy2(backup, args.output)
            else:
                Path(args.output).unlink(missing_ok=True)
            raise ValueError('标定回读校验未通过，已恢复原标定；请重新标定')
        if hardware_config:
            print(describe_can_binding(binding), flush=True)
        summary = summary_line(names)
        gripper_list = [{'name': name,
                         'source': 'reused' if '沿用' in (gripper_sources.get(name) or '')
                         else 'captured'}
                        for name in names if collector.specs[name].is_gripper]
        mode = None
        if gripper_list and args.method == 'ii_pose':
            sources = {item['source'] for item in gripper_list}
            mode = ('reuse' if sources == {'reused'} else
                    'capture' if sources == {'captured'} else 'mixed')
        report_result(True, summary, axis=axis_report(selected, persisted, selected=names),
                      gripper_mode=mode, grippers=gripper_list)
        print(summary, flush=True)
        progress_marker('done', summary)
        return True

    attempts = 0
    while not cancelled():
        if adapter.fatal:
            raise ValueError(adapter.fatal)
        attempts += 1
        if attempts > MAX_CAPTURE_ATTEMPTS:
            message = f'连续 {MAX_CAPTURE_ATTEMPTS} 次采集未通过，本次未写入标定；请检查姿态、接线后重新开始'
            report_result(False, message)
            print(message, flush=True)
            raise ValueError(message)
        saved_arms, saved_grippers, gripper_sources = {}, {}, {}
        try:
            if joint_group == 'grippers':
                sweep_capture('gripper_sampling', GRIPPER_ONLY_TEXT)
                for name, entry in collector.gripper_entries().items():
                    saved_grippers[name] = entry
                    gripper_sources[name] = '只采闭合端，按名义 330° 推算全开'
            elif args.method == 'ii_pose':
                reference_capture('pose_ready', POSE_READY_TEXT)
                saved_arms = collector.arm_entries()
                print(f'快速标定参考位姿完成：{collector.count} 个新 CAN 完整帧，'
                      '全部机械臂关节稳定 <1°。', flush=True)
                for name, spec in selected.items():
                    if spec.is_gripper and matching_gripper(spec, existing.get(name)):
                        saved_grippers[name] = existing[name]
                        gripper_sources[name] = '沿用已通过 ID/方向/行程校验的旧端点'
                missing = [name for name, spec in selected.items()
                           if spec.is_gripper and name not in saved_grippers]
                if missing:
                    reference_capture('gripper_sampling',
                                      GRIPPER_QUICK_TEXT.format(names=', '.join(missing)))
                    for name, entry in collector.gripper_entries(
                            missing, stable=True).items():
                        saved_grippers[name] = entry
                        gripper_sources[name] = '同场只采闭合端，按名义 330° 推算全开'
                gripper_list = [
                    {'name': name,
                     'source': 'reused' if '沿用' in (gripper_sources.get(name) or '')
                     else 'captured'}
                    for name in selected if collector.specs[name].is_gripper]
                if gripper_list:
                    sources = {item['source'] for item in gripper_list}
                    mode = ('reuse' if sources == {'reused'} else
                            'capture' if sources == {'captured'} else 'mixed')
                    _marker(GRIPPER_PREFIX, {'mode': mode, 'grippers': gripper_list})
            else:
                sweep_capture('sampling', RANGE_TEXT)
                arms = [name for name in selected if not collector.specs[name].is_gripper]
                saved_arms = collector.arm_entries(arms)
                for name, entry in collector.gripper_entries().items():
                    saved_grippers[name] = entry
                    gripper_sources[name] = '扫描中采闭合端，按名义 330° 推算全开'
        except ValueError as exc:
            if adapter.fatal:
                raise ValueError(adapter.fatal) from exc
            print('采集未通过（本次未写入文件）：' + str(exc), flush=True)
            print(capture_report(collector, names=selected), flush=True)
            progress_marker('sample', '采集未通过：' + str(exc))
            continue
        with adapter.lock:
            if adapter.fatal:
                raise ValueError(adapter.fatal)
            print(capture_report(
                collector, arm_entries=saved_arms or None,
                gripper_entries=saved_grippers, names=selected,
                gripper_sources=gripper_sources), flush=True)
        if not auto_save:
            while not cancelled():
                if adapter.fatal:
                    raise ValueError(adapter.fatal)
                response = prompt(
                    'menu', '保存：1全部 2双臂 3夹爪 4指定CAN ID；r重新采集；Enter取消退出。')
                if response in ('', '\x1b'):
                    return False
                if response.lower() == 'r':
                    break
                try:
                    if response == '4':
                        response = prompt('can_ids', '输入 CAN ID，逗号分隔；Enter返回菜单。')
                        if not response:
                            continue
                        requested = {int(part.strip()) for part in response.split(',')}
                        names = [name for name, spec in selected.items()
                                 if spec.can_id in requested]
                        if requested != {collector.specs[name].can_id for name in names}:
                            raise ValueError('CAN ID 不在当前模型中')
                    elif response in ('1', '2', '3'):
                        names = _select(selected, response)
                    else:
                        raise ValueError('请选择 1/2/3/4/r')
                    return save_selected(names, saved_arms, saved_grippers)
                except (ValueError, OSError) as exc:
                    print('未写入标定：' + str(exc), flush=True)
            continue
        try:
            return save_selected(selected, saved_arms, saved_grippers)
        except (ValueError, OSError) as exc:
            if cancelled():
                raise
            print('保存前校验未通过（本次未写入标定）：' + str(exc), flush=True)
            continue
    return False


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--method', choices=('ii_pose', 'range'), default='ii_pose',
                        help='ii_pose=自然下垂姿态快速标定；range=上下极限全行程扫描')
    parser.add_argument('--output', required=True)
    parser.add_argument('--robot-mode', choices=('arms', 'arms_grippers'), default='arms_grippers')
    parser.add_argument('--robot-description-topic', default='/robot_description',
                        help='Description topic from the owned raw calibration stack.')
    parser.add_argument('--joint-group', choices=('all', 'arms', 'grippers'), default='all',
                        help='Select calibration joints; all finishes 16 axes in one pass.')
    parser.add_argument('--auto-save', action='store_true',
                        help='Save a valid capture after one confirmation (advanced '
                             'arms/grippers exports; all always saves automatically).')
    parser.add_argument('--hardware-config', default=None,
                        help='Hardware YAML used to verify both USB-CAN serial bindings '
                             'before the calibration file is replaced.')
    parser.add_argument('--inline-display', action='store_true')
    args = parser.parse_args(argv)
    if args.joint_group == 'grippers' and args.robot_mode == 'arms':
        parser.error('--joint-group grippers requires --robot-mode arms_grippers')
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    context = rclpy.context.Context()
    context.init(args=[])
    adapter = CalibrationNode(args.robot_mode, context=context,
                              robot_description_topic=args.robot_description_topic)
    adapter.method = args.method
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(adapter.node)
    worker = threading.Thread(target=executor.spin, name='calibration-feedback')
    cancelled = threading.Event()

    def interrupt(_signum, _frame):
        cancelled.set()
        raise KeyboardInterrupt

    handlers = {}
    result = 1
    try:
        handlers = {sig: signal.signal(sig, interrupt) for sig in (signal.SIGINT, signal.SIGTERM)}
        worker.start()
        result = 0 if _interactive(adapter, args, cancelled.is_set) else 1
    except (ValueError, OSError, EOFError, KeyboardInterrupt) as exc:
        print(f'标定结束，未确认保存：{exc}', file=sys.stderr, flush=True)
        print(ERROR_PREFIX + json.dumps(str(exc), ensure_ascii=False), flush=True)
    finally:
        cancelled.set()
        print(PROMPT_PREFIX + 'closed', flush=True)
        executor.shutdown(timeout_sec=2.)
        worker.join(timeout=2.)
        adapter.node.destroy_node()
        context.shutdown()
        for sig, handler in handlers.items():
            signal.signal(sig, handler)
    return result


if __name__ == '__main__':
    sys.exit(main())
