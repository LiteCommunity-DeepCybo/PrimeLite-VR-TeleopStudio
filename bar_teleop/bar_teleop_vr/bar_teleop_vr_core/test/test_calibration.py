"""Verify raw calibration capture and file safety without ROS or hardware."""

import json
import math
from types import SimpleNamespace
import xml.etree.ElementTree as ET

from bar_teleop_ik.model import ARM_JOINTS, JOINTS
from bar_teleop_vr import calibration
from bar_teleop_vr.calibration import (
    CalibrationCollector, JointSpec, load_existing, matching_gripper,
    parse_description, save_calibration,
)
import pytest
import yaml


FIELDS = ('position', 'velocity', 'effort', 'feedback_age_s', 'feedback_sequence')
REFERENCES = {name: 0.0 for name in ARM_JOINTS}
REFERENCES.update(left_shoulder_roll=-math.radians(80), right_shoulder_roll=math.radians(80))


def specs_for(names=JOINTS):
    specs = {}
    for name in names:
        side = 10 if name.startswith('left_') else 20
        is_gripper = name.endswith('_gripper')
        index = 7 if is_gripper else ARM_JOINTS.index(name) % 7
        specs[name] = JointSpec(
            name, side + index + 1, -1 if JOINTS.index(name) % 2 == 0 else 1,
            0.0 if is_gripper else -2.0, 0.047 if is_gripper else 2.0, is_gripper)
    return specs


def raw_description(names=JOINTS):
    root = ET.Element('robot', name='calibration-test')
    specs = specs_for(names)
    for side in ('right', 'left'):
        block = ET.SubElement(root, 'ros2_control', name=side, type='system')
        hardware = ET.SubElement(block, 'hardware')
        ET.SubElement(hardware, 'plugin').text = 'bar_robstride/RobstrideSystem'
        ET.SubElement(hardware, 'param', name='can_interface').text = (
            'can0' if side == 'left' else 'can1')
        ET.SubElement(hardware, 'param', name='calibration_file').text = ''
        for name, spec in reversed(tuple(specs.items())):
            if not name.startswith(side + '_'):
                continue
            joint = ET.SubElement(block, 'joint', name=name)
            for key, value in {
                'can_id': spec.can_id, 'direction': spec.direction,
                'lower_limit': spec.lower, 'upper_limit': spec.upper,
                'interface_type': 'gripper_opening' if spec.is_gripper else 'joint_position',
            }.items():
                ET.SubElement(joint, 'param', name=key).text = str(value)
    return root


def parse(root, mode='arms_grippers'):
    return parse_description(ET.tostring(root, encoding='unicode'), mode)


def dynamic(specs, *, now, sequence, positions=None, source_sequence=None, stamp_ns=None):
    if stamp_ns is None:
        stamp_ns = round(now * 1_000_000_000)
    items = []
    for name in specs:
        value = positions[name] if positions is not None else 0.0
        seq = source_sequence.get(name, sequence) if source_sequence else sequence
        items.append(SimpleNamespace(
            interface_names=list(FIELDS), values=[value, 0., 0., 0., seq]))
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(
            sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)),
        joint_names=list(specs), interface_values=items)


def set_value(sample, name, field, value):
    item = sample.interface_values[sample.joint_names.index(name)]
    item.values[item.interface_names.index(field)] = value


def reference_positions(specs, offset=0.3):
    return {name: REFERENCES.get(name, 0.) + spec.direction * offset
            for name, spec in specs.items()}


def capture_reference(collector, *, count=20, spacing=0.05, start=10., positions=None):
    collector.begin(start)
    if positions is None:
        positions = reference_positions(collector.specs)
    for index in range(1, count + 1):
        now = start + index * spacing
        assert collector.ingest(
            dynamic(collector.specs, now=now, sequence=index, positions=positions), now=now)
    collector.freeze(now=start + count * spacing)


def arm_entry(can_id=11, direction=-1, offset=0.25):
    return {'id': can_id, 'direction': direction, 'homing_offset': offset}


def gripper_entry(can_id=18, direction=-1):
    closed = 1.3
    return {'id': can_id, 'direction': direction, 'homing_offset': 0.0,
            'interface_type': 'gripper_opening',
            'closed_position': closed,
            'open_position': closed - math.radians(calibration.GRIPPER_OPEN_SPAN_DEG)}


@pytest.mark.parametrize('names,mode', [(ARM_JOINTS, 'arms'), (JOINTS, 'arms_grippers')])
def test_description_returns_canonical_inventory_and_raw_configuration(names, mode):
    specs = parse(raw_description(names), mode)
    assert tuple(specs) == tuple(names)
    assert specs == specs_for(names)


@pytest.mark.parametrize('mode', ['arms_neck', 'mock', ''])
def test_description_rejects_unsupported_robot_modes(mode):
    with pytest.raises(ValueError):
        parse(raw_description(), mode)


@pytest.mark.parametrize('mutation', [
    'mock-plugin', 'missing-hardware', 'wrong-block-type', 'calibrated', 'missing-bus',
    'missing-joint', 'extra-joint', 'duplicate-joint', 'duplicate-parameter',
    'duplicate-hardware-parameter', 'same-bus-can-id', 'wrong-arm-interface',
    'wrong-gripper-interface',
])
def test_description_rejects_ambiguous_or_nonraw_hardware(mutation):
    root = raw_description()
    block = root.find('ros2_control')
    hardware = block.find('hardware')
    joint = block.find('joint')
    if mutation == 'mock-plugin':
        hardware.find('plugin').text = 'mock_components/GenericSystem'
    elif mutation == 'missing-hardware':
        block.remove(hardware)
    elif mutation == 'wrong-block-type':
        block.set('type', 'actuator')
    elif mutation == 'calibrated':
        hardware.find("param[@name='calibration_file']").text = '/old/calibration.yaml'
    elif mutation == 'missing-bus':
        hardware.remove(hardware.find("param[@name='can_interface']"))
    elif mutation == 'missing-joint':
        block.remove(joint)
    elif mutation == 'extra-joint':
        joint.set('name', 'neck_yaw')
    elif mutation == 'duplicate-joint':
        block.append(ET.fromstring(ET.tostring(joint)))
    elif mutation == 'duplicate-parameter':
        ET.SubElement(joint, 'param', name='direction').text = '-1'
    elif mutation == 'duplicate-hardware-parameter':
        ET.SubElement(hardware, 'param', name='calibration_file').text = ''
    elif mutation == 'same-bus-can-id':
        second = block.findall('joint')[1]
        second.find("param[@name='can_id']").text = joint.find("param[@name='can_id']").text
    elif mutation == 'wrong-arm-interface':
        arm = next(item for item in block.findall('joint')
                   if not item.get('name').endswith('gripper'))
        arm.find("param[@name='interface_type']").text = 'gripper_opening'
    else:
        joint.find("param[@name='interface_type']").text = 'joint_position'
    with pytest.raises(ValueError):
        parse(root)


@pytest.mark.parametrize('field,value', [
    ('direction', '1.5'), ('direction', '0'), ('direction', 'nan'),
    ('can_id', '0'), ('can_id', '128'), ('can_id', '255'), ('can_id', '11.5'),
    ('lower_limit', 'nan'), ('upper_limit', 'inf'), ('lower_limit', '2.0'),
    ('lower_limit', '3.0'),
])
def test_description_rejects_invalid_static_configuration(field, value):
    root = raw_description(ARM_JOINTS)
    root.find(f"ros2_control/joint/param[@name='{field}']").text = value
    with pytest.raises(ValueError):
        parse(root, 'arms')


@pytest.mark.parametrize('field', ['can_id', 'direction', 'lower_limit', 'upper_limit'])
def test_description_requires_each_static_parameter(field):
    root = raw_description(ARM_JOINTS)
    joint = root.find('ros2_control/joint')
    joint.remove(joint.find(f"param[@name='{field}']"))
    with pytest.raises(ValueError):
        parse(root, 'arms')


def test_same_can_id_on_different_buses_is_unambiguous():
    root = raw_description(ARM_JOINTS)
    left = root.find("ros2_control[@name='left']/joint/param[@name='can_id']")
    right = root.find("ros2_control[@name='right']/joint/param[@name='can_id']")
    right.text = left.text
    assert len(parse(root, 'arms')) == 14


@pytest.mark.parametrize('method', ['zero', '', None])
def test_collector_rejects_unknown_methods(method):
    with pytest.raises(ValueError):
        CalibrationCollector(specs_for(), method)


def test_reference_pose_median_and_direction_produce_motor_frame_offsets():
    specs = specs_for()
    collector = CalibrationCollector(specs, 'ii_pose')
    collector.begin(10.)
    positions = reference_positions(specs)
    for index in range(1, 21):
        sample = positions.copy()
        if index == 20:
            sample['left_shoulder_pitch'] += 0.005
        now = 10. + index * .05
        assert collector.ingest(dynamic(specs, now=now, sequence=index, positions=sample), now=now)
    collector.freeze(now=11.)
    entries = collector.arm_entries()
    assert tuple(entries) == ARM_JOINTS
    for name, entry in entries.items():
        assert entry == {'id': specs[name].can_id, 'direction': specs[name].direction,
                         'homing_offset': pytest.approx(0.3)}


@pytest.mark.parametrize('count,spacing', [(19, .06), (20, .01)])
def test_reference_pose_requires_frame_count_and_full_capture_second(count, spacing):
    collector = CalibrationCollector(specs_for(), 'ii_pose')
    capture_reference(collector, count=count, spacing=spacing)
    with pytest.raises(ValueError):
        collector.arm_entries()


def test_reference_capture_rejects_one_degree_motion():
    collector = CalibrationCollector(specs_for(), 'ii_pose')
    collector.begin(10.)
    positions = reference_positions(collector.specs)
    for index in range(1, 21):
        sample = positions.copy()
        sample[ARM_JOINTS[0]] += math.radians(1.01) if index == 20 else 0.
        now = 10. + index * .05
        assert collector.ingest(
            dynamic(collector.specs, now=now, sequence=index, positions=sample), now=now)
    collector.freeze(now=11.)
    with pytest.raises(ValueError, match='moved'):
        collector.arm_entries()


def test_begin_discards_prereference_extrema_and_cached_baseline():
    specs = specs_for()
    collector = CalibrationCollector(specs, 'ii_pose')
    before = dynamic(specs, now=9., sequence=1, positions={name: 100. for name in specs})
    assert collector.ingest(before, now=9.)
    collector.begin(9.01)
    assert not collector.ingest(dynamic(
        specs, now=9.02, sequence=1, positions={name: 100. for name in specs}), now=9.02)
    assert collector.count == 0
    for index in range(2, 22):
        now = 9.01 + (index - 1) * .05
        assert collector.ingest(dynamic(
            specs, now=now, sequence=index, positions=reference_positions(specs)), now=now)
    collector.freeze(now=10.01)
    assert collector.arm_entries()[ARM_JOINTS[0]]['homing_offset'] == pytest.approx(0.3)


def test_only_complete_all_joint_sequence_advances_count_as_capture_frames():
    specs = specs_for()
    collector = CalibrationCollector(specs, 'range')
    collector.begin(10.)
    assert collector.ingest(dynamic(specs, now=10., sequence=1), now=10.)
    assert not collector.ingest(dynamic(specs, now=10.05, sequence=1), now=10.05)
    assert not collector.ingest(dynamic(
        specs, now=10.1, sequence=2, source_sequence={JOINTS[-1]: 1}), now=10.1)
    assert collector.count == 1
    assert collector.ingest(dynamic(specs, now=10.125, sequence=2), now=10.125)
    assert collector.count == 2


@pytest.mark.parametrize('fault', [
    'missing', 'nonfinite', 'stale', 'duplicate-stamp', 'zero-stamp',
])
def test_invalid_frame_does_not_commit_any_capture_extrema(fault):
    specs = specs_for()
    collector = CalibrationCollector(specs, 'range')
    collector.begin(10.)
    assert collector.ingest(dynamic(specs, now=10., sequence=1), now=10.)
    rejected = dynamic(specs, now=10.05, sequence=2, positions={name: 123. for name in specs})
    if fault == 'missing':
        rejected.interface_values[-1].interface_names.pop()
        rejected.interface_values[-1].values.pop()
    elif fault == 'nonfinite':
        set_value(rejected, JOINTS[-1], 'position', float('nan'))
    elif fault == 'stale':
        set_value(rejected, JOINTS[-1], 'feedback_age_s', .2)
    else:
        rejected.header.stamp = SimpleNamespace(
            sec=10 if fault == 'duplicate-stamp' else 0, nanosec=0)
    assert not collector.ingest(rejected, now=10.05)
    assert collector.count == 1
    assert all(pair == [0., 0.] for pair in collector.extrema.values())


def test_reference_feedback_failure_stays_invalid_after_new_samples_arrive():
    specs = specs_for()
    collector = CalibrationCollector(specs, 'ii_pose')
    collector.begin(10.)
    invalid = dynamic(specs, now=10.01, sequence=1)
    set_value(invalid, JOINTS[-1], 'feedback_age_s', .2)
    assert not collector.ingest(invalid, now=10.01)
    for index in range(1, 21):
        now = 10. + index * .05
        assert collector.ingest(dynamic(
            specs, now=now, sequence=index, positions=reference_positions(specs)), now=now)
    collector.freeze(now=11.)
    with pytest.raises(ValueError):
        collector.arm_entries()


def test_reference_capture_rejects_feedback_gap_even_with_enough_frames_and_duration():
    specs = specs_for()
    collector = CalibrationCollector(specs, 'ii_pose')
    collector.begin(10.)
    for index in range(1, 21):
        now = 10. + index * .05 + (.2 if index > 10 else 0.)
        assert collector.ingest(dynamic(
            specs, now=now, sequence=index, positions=reference_positions(specs)), now=now)
    collector.freeze(now=11.2)
    with pytest.raises(ValueError, match='gap'):
        collector.arm_entries()


def test_sequence_regression_is_sticky_even_after_begin_retry():
    specs = specs_for()
    collector = CalibrationCollector(specs, 'range')
    collector.begin(10.)
    assert collector.ingest(dynamic(specs, now=10., sequence=5), now=10.)
    assert not collector.ingest(dynamic(specs, now=10.01, sequence=1), now=10.01)
    collector.begin(10.02)
    assert not collector.ingest(dynamic(specs, now=10.03, sequence=6), now=10.03)
    with pytest.raises(ValueError):
        collector.arm_entries([ARM_JOINTS[0]])


def test_range_offsets_use_full_raw_signed_sweep_with_asymmetric_joint_limits():
    specs = specs_for()
    for name, spec in tuple(specs.items()):
        if not spec.is_gripper:
            specs[name] = JointSpec(name, spec.can_id, spec.direction, -2., 1.)
    collector = CalibrationCollector(specs, 'range')
    collector.begin(10.)
    for sequence, endpoint in ((1, 'lower'), (2, 'upper')):
        positions = {name: getattr(spec, endpoint) + spec.direction * 4.0
                     if not spec.is_gripper else (1.3 if sequence == 1 else .4)
                     for name, spec in specs.items()}
        now = 10. + sequence * .05
        assert collector.ingest(dynamic(
            specs, now=now, sequence=sequence, positions=positions), now=now)
    collector.freeze(now=10.1)
    for entry in collector.arm_entries().values():
        assert entry['homing_offset'] == pytest.approx(4.)
    for name, entry in collector.gripper_entries().items():
        assert entry == gripper_entry(specs[name].can_id, specs[name].direction)


@pytest.mark.parametrize('span', [3.79, 4.23])
def test_range_rejects_incomplete_or_excessive_sweeps(span):
    specs = specs_for(ARM_JOINTS)
    collector = CalibrationCollector(specs, 'range')
    collector.begin(10.)
    for sequence, position in ((1, 0.), (2, span)):
        now = 10. + sequence * .05
        assert collector.ingest(dynamic(
            specs, now=now, sequence=sequence,
            positions={name: position for name in specs}), now=now)
    collector.freeze(now=10.1)
    with pytest.raises(ValueError, match='sweep'):
        collector.arm_entries()


def test_freeze_prevents_later_callbacks_changing_saved_capture():
    collector = CalibrationCollector(specs_for(), 'ii_pose')
    capture_reference(collector)
    before = collector.arm_entries()
    assert collector.ingest(dynamic(
        collector.specs, now=11.05, sequence=21,
        positions={name: 100. for name in collector.specs}), now=11.05)
    assert collector.arm_entries() == before
    assert collector.count == 20


def test_range_gripper_infers_open_end_from_closed_endpoint_and_nominal_span():
    specs = specs_for()
    collector = CalibrationCollector(specs, 'range')
    collector.begin(10.)
    # The legacy backend closes at the high sample; only the closed end is measured.
    for sequence, position in ((1, .20), (2, .21), (3, .19)):
        now = 10. + sequence * .05
        assert collector.ingest(dynamic(
            specs, now=now, sequence=sequence,
            positions={name: position for name in specs}), now=now)
    collector.freeze(now=10.1)
    for name, entry in collector.gripper_entries().items():
        spec = specs[name]
        expected_closed = .21
        assert entry['closed_position'] == pytest.approx(expected_closed)
        assert entry['open_position'] == pytest.approx(
            expected_closed - math.radians(calibration.GRIPPER_OPEN_SPAN_DEG))
        assert entry['interface_type'] == 'gripper_opening'
        calibration.validate_for_spec(spec, entry)


def test_quick_gripper_needs_a_stable_closed_endpoint_and_uses_the_median():
    specs = specs_for()
    collector = CalibrationCollector(specs, 'ii_pose')
    collector.begin(10.)
    for index in range(1, 21):
        now = 10. + index * .05
        positions = {name: .2 if specs[name].is_gripper else (1. + specs[name].direction * .3)
                     for name in specs}
        assert collector.ingest(
            dynamic(specs, now=now, sequence=index, positions=positions), now=now)
    collector.freeze(now=11.)
    entries = collector.gripper_entries(stable=True)
    for name, entry in entries.items():
        assert entry['closed_position'] == pytest.approx(.2)
        assert entry['open_position'] == pytest.approx(
            .2 - math.radians(calibration.GRIPPER_OPEN_SPAN_DEG))
        calibration.validate_for_spec(specs[name], entry)


def test_quick_gripper_rejects_a_moving_closed_endpoint():
    specs = specs_for()
    collector = CalibrationCollector(specs, 'ii_pose')
    collector.begin(10.)
    for index in range(1, 21):
        now = 10. + index * .05
        positions = {name: (.2 if index < 20 else .3) if specs[name].is_gripper
                     else (.3 if specs[name].direction > 0 else -.3)
                     for name in specs}
        assert collector.ingest(
            dynamic(specs, now=now, sequence=index, positions=positions), now=now)
    collector.freeze(now=11.)
    with pytest.raises(ValueError, match='闭合端'):
        collector.gripper_entries(stable=True)


def test_load_missing_file_and_valid_complete_partial_entries(tmp_path):
    path = tmp_path / 'calibration.yaml'
    assert load_existing(path) == {}
    expected = {'left_shoulder_pitch': arm_entry(), 'left_gripper': gripper_entry()}
    path.write_text(yaml.safe_dump(expected))
    assert load_existing(path) == expected


@pytest.mark.parametrize('text', [
    '', '[]', 'null', 'left_gripper: 1',
    'left_shoulder_pitch: {id: 11, direction: -1, homing_offset: 0, homing_offset: 1}',
    'left_shoulder_pitch: {id: 11, direction: -1, homing_offset: 0}\n'
    'left_shoulder_pitch: {id: 11, direction: -1, homing_offset: 1}',
    '1: {id: 11, direction: -1, homing_offset: 0}',
    'left_shoulder_pitch: {id: 11, direction: -1, homing_offset: .nan}',
    'left_shoulder_pitch: {id: 11, direction: -1, homing_offset: true}',
    'left_shoulder_pitch: {id: 128, direction: -1, homing_offset: 0}',
    'left_shoulder_pitch: {id: 11, direction: 1.5, homing_offset: 0}',
    'left_gripper: {id: 18, direction: -1, homing_offset: 0, '
    'interface_type: gripper_opening, closed_position: 0, open_position: 0.049}',
])
def test_existing_yaml_must_be_strict_and_finite(tmp_path, text):
    path = tmp_path / 'calibration.yaml'
    path.write_text(text)
    with pytest.raises((ValueError, yaml.YAMLError)):
        load_existing(path)


@pytest.mark.parametrize('change', ['id', 'direction', 'interface', 'span', 'order', 'nonfinite'])
def test_existing_gripper_can_only_be_reused_with_matching_valid_configuration(change):
    spec = specs_for()['left_gripper']
    entry = gripper_entry(spec.can_id, spec.direction)
    assert matching_gripper(spec, entry)
    if change == 'id':
        entry['id'] += 1
    elif change == 'direction':
        entry['direction'] *= -1
    elif change == 'interface':
        entry.pop('interface_type')
    elif change == 'span':
        entry['open_position'] = entry['closed_position']
    elif change == 'order':
        entry['closed_position'], entry['open_position'] = (
            entry['open_position'], entry['closed_position'])
    else:
        entry['closed_position'] = float('nan')
    assert not matching_gripper(spec, entry)
    assert not matching_gripper(spec, None)


@pytest.mark.parametrize('closed,opened', [(0., 0.), (.02, 0.), (0., .8)])
def test_only_explicit_matching_gripper_repair_can_load_invalid_endpoint_spans(
        tmp_path, closed, opened):
    specs = specs_for()
    entry = gripper_entry(specs['left_gripper'].can_id, specs['left_gripper'].direction)
    entry.update(closed_position=closed, open_position=opened)
    path = tmp_path / 'calibration.yaml'
    path.write_text(yaml.safe_dump({'left_gripper': entry}))
    with pytest.raises(ValueError, match='span'):
        load_existing(path)
    assert load_existing(path, repair_grippers=specs) == {'left_gripper': entry}
    assert not matching_gripper(specs['left_gripper'], entry)


@pytest.mark.parametrize('defect', [
    'wrong-id', 'wrong-direction', 'nonfinite', 'missing-endpoint',
    'missing-offset', 'missing-interface', 'boolean-offset', 'nonmapping',
])
def test_repair_rejects_unmatched_hardware_and_incomplete_or_nonfinite_entries(tmp_path, defect):
    specs = specs_for()
    entry = gripper_entry(specs['left_gripper'].can_id, specs['left_gripper'].direction)
    entry.update(closed_position=0., open_position=0.)
    if defect == 'wrong-id':
        entry['id'] += 1
    elif defect == 'wrong-direction':
        entry['direction'] *= -1
    elif defect == 'nonfinite':
        entry['open_position'] = float('nan')
    elif defect == 'missing-endpoint':
        entry.pop('open_position')
    elif defect == 'missing-offset':
        entry.pop('homing_offset')
    elif defect == 'missing-interface':
        entry.pop('interface_type')
    elif defect == 'boolean-offset':
        entry['homing_offset'] = True
    else:
        entry = 'damaged gripper entry'
    path = tmp_path / 'calibration.yaml'
    path.write_text(yaml.safe_dump({'left_gripper': entry}))
    with pytest.raises(ValueError):
        load_existing(path, repair_grippers=specs)


def test_saving_arms_preserves_invalid_unselected_gripper_without_claiming_validity(tmp_path):
    specs = specs_for()
    entry = gripper_entry(specs['left_gripper'].can_id, specs['left_gripper'].direction)
    entry.update(closed_position=0., open_position=.8)
    path = tmp_path / 'calibration.yaml'
    path.write_text(yaml.safe_dump({'left_shoulder_pitch': arm_entry(), 'left_gripper': entry}))
    before = path.read_bytes()
    existing = load_existing(path, preserve_invalid_spans=True)
    backup = save_calibration(path, {'left_shoulder_pitch': arm_entry(offset=1.25)}, existing)
    assert backup.read_bytes() == before
    assert yaml.safe_load(path.read_text())['left_gripper'] == entry
    assert yaml.safe_load(path.read_text())['left_shoulder_pitch']['homing_offset'] == 1.25
    # A partial arm save does not promote old gripper data to a valid calibration.
    with pytest.raises(ValueError, match='span'):
        load_existing(path)
    assert not matching_gripper(specs['left_gripper'], entry)


@pytest.mark.parametrize('field,value', [
    ('open_position', float('nan')), ('closed_position', None), ('homing_offset', True)])
def test_partial_arm_save_still_refuses_structurally_damaged_grippers(tmp_path, field, value):
    entry = dict(gripper_entry(), **{field: value})
    path = tmp_path / 'calibration.yaml'
    path.write_text(yaml.safe_dump({'left_gripper': entry}))
    before = path.read_bytes()
    with pytest.raises(ValueError):
        load_existing(path, preserve_invalid_spans=True)
    assert path.read_bytes() == before
    assert not list(tmp_path.glob('*.bak-*'))


@pytest.mark.parametrize('closed,opened', [(1e308, -1e308), (.0042, 0.), (0., 1.)])
def test_selected_gripper_save_rejects_bad_span_even_when_old_data_is_preserved(
        tmp_path, closed, opened):
    entry = dict(gripper_entry(), closed_position=closed, open_position=opened)
    path = tmp_path / 'calibration.yaml'
    with pytest.raises(ValueError, match='span'):
        save_calibration(path, {'left_gripper': entry}, {})
    assert not path.exists()


def test_saving_repaired_gripper_preserves_arms_and_produces_a_strictly_valid_file(tmp_path):
    specs = specs_for()
    valid = gripper_entry(specs['left_gripper'].can_id, specs['left_gripper'].direction)
    invalid = dict(valid, closed_position=0., open_position=.8)
    original = {'left_shoulder_pitch': arm_entry(), 'left_gripper': invalid}
    path = tmp_path / 'calibration.yaml'
    path.write_text(yaml.safe_dump(original))
    before = path.read_bytes()
    backup = save_calibration(
        path, {'left_gripper': valid}, load_existing(path, repair_grippers=specs))
    assert backup.read_bytes() == before
    assert load_existing(path) == dict(original, left_gripper=valid)


def test_capture_report_lists_each_arm_with_its_measured_and_theoretical_span():
    specs = specs_for(ARM_JOINTS)
    collector = CalibrationCollector(specs, 'range')
    collector.begin(10.)
    for sequence, endpoint in ((1, 'lower'), (2, 'upper')):
        now = 10. + sequence * .05
        assert collector.ingest(dynamic(
            specs, now=now, sequence=sequence,
            positions={name: getattr(spec, endpoint) for name, spec in specs.items()}), now=now)
    collector.freeze(now=10.1)
    report = calibration.capture_report(collector)
    for name in ARM_JOINTS:
        row = next(line for line in report.splitlines() if name + ':' in line)
        assert '4.0000' in row
        assert '100.0%' in row
        assert '[合格]' in row


def test_partial_save_preserves_unselected_entries_and_backups_original_bytes(tmp_path):
    path = tmp_path / 'calibration.yaml'
    original = {'left_shoulder_pitch': arm_entry(), 'left_gripper': gripper_entry()}
    text = '# operator note\n' + yaml.safe_dump(original)
    path.write_text(text)
    updated = {'left_shoulder_pitch': arm_entry(offset=1.25)}
    backup = save_calibration(path, updated, load_existing(path))
    assert backup is not None
    assert backup.read_text() == text
    assert load_existing(path) == dict(original, **updated)
    assert not list(tmp_path.glob('.calibration.yaml*'))


def test_first_save_creates_parent_and_needs_no_backup(tmp_path):
    path = tmp_path / 'new' / 'calibration.yaml'
    entries = {'left_shoulder_pitch': arm_entry()}
    assert save_calibration(path, entries, {}) is None
    assert load_existing(path) == entries


@pytest.mark.parametrize('change', ['whitespace', 'delete', 'external-create'])
def test_fingerprint_detects_external_changes_even_when_values_match(tmp_path, change):
    path = tmp_path / 'calibration.yaml'
    original = {'left_shoulder_pitch': arm_entry()}
    if change != 'external-create':
        path.write_text(yaml.safe_dump(original))
    existing = load_existing(path)
    if change == 'whitespace':
        path.write_text(path.read_text() + '\n# externally edited\n')
    elif change == 'delete':
        path.unlink()
    else:
        path.write_text('{}\n')
    external_bytes = path.read_bytes() if path.exists() else None
    with pytest.raises(ValueError, match='changed during capture'):
        save_calibration(path, {'left_shoulder_pitch': arm_entry(offset=1.25)}, existing)
    assert (path.read_bytes() if path.exists() else None) == external_bytes
    assert not list(tmp_path.glob('*.bak-*'))


def test_fingerprint_is_rechecked_after_temporary_file_write(tmp_path, monkeypatch):
    path = tmp_path / 'calibration.yaml'
    path.write_text(yaml.safe_dump({'left_shoulder_pitch': arm_entry()}))
    existing = load_existing(path)
    original_dump = calibration.yaml.safe_dump
    external_bytes = path.read_bytes() + b'\n# another writer\n'

    def dump_then_external_edit(*args, **kwargs):
        result = original_dump(*args, **kwargs)
        path.write_bytes(external_bytes)
        return result

    monkeypatch.setattr(calibration.yaml, 'safe_dump', dump_then_external_edit)
    with pytest.raises(ValueError, match='changed during capture'):
        save_calibration(path, {'left_shoulder_pitch': arm_entry(offset=1.25)}, existing)
    assert path.read_bytes() == external_bytes
    assert not list(tmp_path.glob('.calibration.yaml*'))


def test_cancel_during_final_consistency_check_prevents_atomic_replace(tmp_path, monkeypatch):
    path = tmp_path / 'calibration.yaml'
    path.write_text(yaml.safe_dump({'left_shoulder_pitch': arm_entry()}))
    before = path.read_bytes()
    existing = load_existing(path)
    fingerprint = calibration._fingerprint
    checks, cancelled = 0, False

    def final_check_cancels(selected):
        nonlocal checks, cancelled
        checks += 1
        result = fingerprint(selected)
        if checks == 2:
            cancelled = True
        return result

    monkeypatch.setattr(calibration, '_fingerprint', final_check_cancels)
    with pytest.raises(InterruptedError, match='no file written'):
        save_calibration(path, {'left_shoulder_pitch': arm_entry(offset=1.25)}, existing,
                         cancelled=lambda: cancelled)
    assert checks == 2
    assert path.read_bytes() == before
    assert not list(tmp_path.glob('.calibration.yaml*'))


@pytest.mark.parametrize('failure', [
    'empty-selection', 'invalid-entry', 'changed-file', 'cancel-before', 'cancel-after', 'replace',
])
def test_unsuccessful_save_never_changes_original_file(tmp_path, monkeypatch, failure):
    path = tmp_path / 'calibration.yaml'
    original = {'left_shoulder_pitch': arm_entry()}
    path.write_text(yaml.safe_dump(original))
    before = path.read_bytes()
    existing = load_existing(path)
    entries = {'left_shoulder_pitch': arm_entry(offset=1.25)}
    replies = iter((False, True))

    def cancelled():
        if failure == 'cancel-before':
            return True
        if failure == 'cancel-after':
            return next(replies)
        return False

    if failure == 'empty-selection':
        entries = {}
    elif failure == 'invalid-entry':
        entries['left_shoulder_pitch']['homing_offset'] = float('nan')
    elif failure == 'changed-file':
        existing = {}
    elif failure == 'replace':
        def replace_fails(_source, _target):
            raise OSError('simulated replacement failure')
        monkeypatch.setattr(calibration.os, 'replace', replace_fails)
    with pytest.raises((ValueError, OSError)):
        save_calibration(path, entries, existing, cancelled=cancelled)
    assert path.read_bytes() == before
    assert not list(tmp_path.glob('.calibration.yaml*'))


def test_mc_calibration_uses_signed_raw_radians_and_preserves_ordinary_feedback():
    from dataclasses import replace
    from bar_teleop_vr.calibration import validate_mc_entry

    name = 'left_gripper'
    spec = replace(specs_for([name])[name], direction=-1, motor_controller=True)
    collector = CalibrationCollector({name: spec}, 'range')
    collector.begin(1.)
    for sequence, raw in enumerate((.2, .201), 1):
        message = dynamic({name: spec}, now=1.01 + sequence * .01, sequence=sequence)
        item = message.interface_values[0]
        item.values[0] = .047
        item.interface_names.append('signed_raw_position')
        item.values.append(raw)
        assert collector.ingest(message, now=1.01 + sequence * .01)
        assert item.values[0] == .047
    entry = collector.gripper_entries()[name]
    assert entry['closed_position'] == pytest.approx(.2)
    assert entry['open_position'] == pytest.approx(.2 + math.radians(330))
    validate_mc_entry(spec, entry)
    for invalid in (dict(entry, direction=1), dict(entry, open_position=.3),
                    dict(entry, open_position=.2 + math.radians(337))):
        with pytest.raises(ValueError):
            validate_mc_entry(spec, invalid)


def mc_specs_for(names=JOINTS):
    from dataclasses import replace
    return {name: replace(spec, motor_controller=True, direction=-1)
            for name, spec in specs_for(names).items()}


def mc_gripper_entry(spec, closed=.2):
    return {'id': spec.can_id, 'direction': spec.direction, 'homing_offset': 0.,
            'interface_type': 'gripper_opening', 'closed_position': closed,
            'open_position': closed + math.radians(calibration.GRIPPER_OPEN_SPAN_DEG)}


def test_matching_gripper_requires_model_id_direction_and_330_degree_travel():
    specs = mc_specs_for()
    spec = specs['left_gripper']
    entry = mc_gripper_entry(spec)
    assert matching_gripper(spec, entry)
    # The reported regression: direction=1 and a 321-degree legacy span.
    assert not matching_gripper(spec, dict(entry, direction=1))
    assert not matching_gripper(
        spec, dict(entry, open_position=entry['closed_position'] + math.radians(321)))
    assert not matching_gripper(spec, dict(entry, open_position=entry['closed_position']))
    assert not matching_gripper(spec, None)


def test_validate_for_spec_keeps_the_legacy_backend_sign_convention():
    legacy = specs_for()['left_gripper']
    entry = gripper_entry(legacy.can_id, legacy.direction)
    calibration.validate_for_spec(legacy, entry)
    with pytest.raises(ValueError, match='ID/方向'):
        calibration.validate_for_spec(legacy, dict(entry, direction=legacy.direction * -1))
    with pytest.raises(ValueError, match='行程'):
        calibration.validate_for_spec(
            legacy, dict(entry, open_position=entry['closed_position'] - .4))
    for reversed_entry in (dict(entry, open_position=entry['closed_position']),
                           dict(entry, closed_position=entry['open_position'],
                                open_position=entry['closed_position'])):
        with pytest.raises(ValueError, match='闭合端'):
            calibration.validate_for_spec(legacy, reversed_entry)


def test_axis_report_marks_ok_failed_and_preserved_axes():
    specs = specs_for(['left_shoulder_pitch', 'left_gripper'])
    arm = arm_entry(specs['left_shoulder_pitch'].can_id,
                    specs['left_shoulder_pitch'].direction)
    gripper = gripper_entry(specs['left_gripper'].can_id,
                            specs['left_gripper'].direction)
    rows = calibration.axis_report(specs, {'left_shoulder_pitch': arm,
                                           'left_gripper': gripper})
    assert [row['state'] for row in rows] == ['ok', 'ok']
    assert all(row['id'] and row['direction'] for row in rows)
    bad = dict(gripper, direction=1)
    rows = calibration.axis_report(specs, {'left_shoulder_pitch': arm,
                                           'left_gripper': bad})
    assert [row['state'] for row in rows] == ['ok', 'failed']
    assert 'ID/方向' in rows[1]['detail']
    rows = calibration.axis_report(specs, {'left_shoulder_pitch': arm},
                                   selected=['left_shoulder_pitch'])
    assert [row['state'] for row in rows] == ['ok', 'preserved-missing']
    rows = calibration.axis_report(specs, {'left_shoulder_pitch': arm})
    assert [row['state'] for row in rows] == ['ok', 'missing']


def write_hardware(tmp_path, left_serial='AAA', right_serial='BBB',
                   left_bus='can0', right_bus='can1'):
    path = tmp_path / 'hardware.yaml'
    buses = {'can_interface_left': left_bus, 'can_interface_right': right_bus}
    if left_serial is not None:
        buses['left_can_serial'] = left_serial
    if right_serial is not None:
        buses['right_can_serial'] = right_serial
    path.write_text(yaml.safe_dump({'buses': buses, 'joints': {}}))
    return path


def test_verify_can_binding_accepts_the_recorded_adapter_serial_pair(tmp_path):
    path = write_hardware(tmp_path)
    report = calibration.verify_can_binding(
        path, ports={'can0': 'AAA', 'can1': 'BBB', 'can2': ''})
    assert report['bound'] is True
    assert report['left'] == {'serial': 'AAA', 'bus': 'can0'}
    assert report['right'] == {'serial': 'BBB', 'bus': 'can1'}
    assert 'AAA' in calibration.describe_can_binding(report)
    assert 'can1' in calibration.describe_can_binding(report)


def test_verify_can_binding_rejects_renumbering_and_missing_adapters(tmp_path):
    path = write_hardware(tmp_path)
    with pytest.raises(ValueError, match='重新记录端口'):
        calibration.verify_can_binding(
            path, ports={'can0': 'BBB', 'can1': 'AAA'})
    with pytest.raises(ValueError, match='对应 0 个 CAN 接口'):
        calibration.verify_can_binding(path, ports={'can0': 'AAA'})
    half = write_hardware(tmp_path, right_serial=None)
    with pytest.raises(ValueError, match='不同且非空'):
        calibration.verify_can_binding(half, ports={'can0': 'AAA'})
    unbound = write_hardware(tmp_path, left_serial=None, right_serial=None)
    report = calibration.verify_can_binding(unbound, ports={})
    assert report['bound'] is False
    assert '未绑定' in calibration.describe_can_binding(report)


def test_verify_can_binding_reads_sysfs_inventory_when_ports_are_not_given(
        tmp_path, monkeypatch):
    path = write_hardware(tmp_path)
    monkeypatch.setattr(calibration, 'can_port_inventory',
                        lambda root=None: {'can0': 'AAA', 'can1': 'BBB'})
    assert calibration.verify_can_binding(path)['bound'] is True


def test_progress_and_result_markers_are_single_line_json(capsys):
    calibration.progress_marker('sample', '16 路释放反馈已就绪。')
    calibration._marker(calibration.RESULT_PREFIX,
                        {'ok': True, 'message': '16 轴标定和序列号已核对。', 'axis': []})
    lines = capsys.readouterr().out.splitlines()
    progress = next(line for line in lines if line.startswith(calibration.PROGRESS_PREFIX))
    result = next(line for line in lines if line.startswith(calibration.RESULT_PREFIX))
    payload = json.loads(progress[len(calibration.PROGRESS_PREFIX):])
    assert payload == {'stage': 'sample', 'label': '标定采样', 'detail':
                       '16 路释放反馈已就绪。', 'step': 3, 'total': 5}
    assert json.loads(result[len(calibration.RESULT_PREFIX):])['ok'] is True

def test_incident_legacy_gripper_is_rejected_and_the_closed_end_replaces_it():
    """Regression for the real-machine block: direction=1, 321-degree legacy span."""
    from dataclasses import replace
    specs = {name: replace(spec, motor_controller=True, direction=-1)
             for name, spec in specs_for(JOINTS).items()}
    spec = specs['left_gripper']
    legacy = {'id': 18, 'direction': 1, 'homing_offset': 0.0,
              'interface_type': 'gripper_opening',
              'closed_position': 0.17066057079958055,
              'open_position': -5.435059796340776}
    assert not matching_gripper(spec, legacy)
    collector = CalibrationCollector({'left_gripper': spec}, 'range')
    collector.begin(1.)
    for sequence, raw in enumerate((.35, .351), 1):
        message = dynamic({'left_gripper': spec}, now=1. + sequence * .05,
                          sequence=sequence)
        item = message.interface_values[0]
        item.interface_names.append('signed_raw_position')
        item.values.append(raw)
        assert collector.ingest(message, now=1. + sequence * .05)
    collector.freeze(now=1.2)
    entry = collector.gripper_entries()['left_gripper']
    assert entry['id'] == 18 and entry['direction'] == -1
    assert entry['closed_position'] == pytest.approx(.35)
    assert entry['open_position'] == pytest.approx(
        .35 + math.radians(calibration.GRIPPER_OPEN_SPAN_DEG))
    calibration.validate_for_spec(spec, entry)
    # The current startup validation accepts the replacement entry unchanged.
    calibration.validate_mc_entry(spec, entry)
