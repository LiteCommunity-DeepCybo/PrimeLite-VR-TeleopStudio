"""Real MoveIt/FCL geometry: safe endpoints do not prove a safe return path."""

from pathlib import Path
import struct
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from bar_teleop_ik._collision_backend import NativeCollision
from bar_teleop_ik.collision import collision_model, FullBodyCollision
from bar_teleop_ik.model import ARM_JOINTS, JOINTS
from bar_teleop_ik.startup_recovery import START_MEASUREMENT_TOLERANCE, start_recovery_targets
import numpy as np
import pytest
from scipy.spatial import ConvexHull
import xacro


@pytest.fixture(scope='module')
def xml():
    path = Path(get_package_share_directory('lite_urdf')) / 'urdf/lite.urdf.xacro'
    return xacro.process_file(str(path)).toxml()


@pytest.fixture(scope='module')
def guard(xml):
    return FullBodyCollision(xml)


HOME = np.r_[0., -np.deg2rad(80), np.zeros(5), 0., np.deg2rad(80), np.zeros(7)]
READY = np.array([.3, -1., 0., -1.7, -.7, 0., .3,
                  .3, 1., 0., 1.7, .7, 0., -.3, .02, .02])
CROSS_NEAR = np.array([
    -.48049331, -1.14611802, .04875716, -2.23842536, 1.10956906, -.68215504, -.51933882,
    -1.30725483, .51833471, .43993788, 2.28230220, -.65641972, .12947239, -.23722782,
    .02167474, .02803203])
PATH_START = np.array([
    -3.04757479, 1.86926963, .78217581, -1.10610068, 1.07462042, -.30480298, -.57099891,
    -1.96620876, -1.63980843, -.77912769, 2.05244690, -1.56187919, -.69481868, -.10059508,
    .03460343, .00576544])


def test_home_ready_and_closed_or_open_grippers_are_clear(guard):
    for posture in (HOME, READY):
        for grip in (0., .047):
            q = posture.copy()
            q[14:] = grip
            assert guard.check(q).safe


def test_opposite_arm_clearance_is_enforced_without_disabling_any_cross_pair(guard):
    assert not any(first.startswith('left_') and second.startswith('right_')
                   for first, second in guard.allowed_pairs)
    result = guard.check(CROSS_NEAR)
    assert not result.safe and .002 < result.distance < .02
    assert 'left_' in result.reason and 'right_' in result.reason


def test_legal_joint_angles_can_still_put_left_forearm_into_torso(guard):
    # A joint-limit-only VR follower accepts this configuration. The complete
    # body model must reject it, even though the right arm stays in READY.
    colliding = READY.copy()
    colliding[:4] = [-.077503, -1.57, .047875, -2.35]
    assert guard.check(READY).safe
    hit = guard.check(colliding)
    assert not hit.safe and 'world_root' in hit.reason
    assert 'left_wrist_yaw_motor_link' in hit.reason
    assert not guard.check_path(READY, colliding).safe


def test_moving_left_path_keeps_all_left_torso_collision_pairs(guard):
    colliding = READY.copy()
    colliding[:4] = [-.077503, -1.57, .047875, -2.35]
    # A path sample may omit right-right pairs only because the right arm is
    # unchanged and the starting full-body state has already been checked.
    for fraction in np.linspace(0., 1., 17):
        sample = READY + fraction * (colliding - READY)
        full = guard.check(sample)
        moving_left = guard._query(sample.tolist(), (True, False))
        assert moving_left.safe == full.safe


def test_moving_right_path_matches_full_body_checks(guard):
    end = READY.copy()
    end[7:14] += [.02, -.04, .03, -.04, .02, .03, -.02]
    for fraction in np.linspace(0., 1., 9):
        sample = READY + fraction * (end - READY)
        assert guard._query(sample.tolist(), (False, True)).safe == guard.check(sample).safe


def test_torso_shell_closes_a_forearm_collision_gap_in_source_primitives(xml, guard):
    colliding = READY.copy()
    colliding[:4] = [-.192217, -1.57, -.568094, -2.35]
    hit = guard.check(colliding)
    assert not hit.safe and 'left_wrist_yaw_motor_link' in hit.reason
    assert 'world_root' in hit.reason
    # Without the three mesh-derived keep-out volumes, the source URDF's two
    # root primitives report this visibly overlapping forearm as clear.
    model, allowed, _ = collision_model(xml)
    robot = ET.fromstring(model)
    body = robot.find("link[@name='world_root']")
    for collision in body.findall('collision')[-3:]:
        body.remove(collision)
    old = NativeCollision(ET.tostring(robot, encoding='unicode'), list(JOINTS), allowed, 0.)
    same_arm, _, _ = old.distance(colliding.tolist(), .002, False)
    cross_arm, _, _ = old.distance(colliding.tolist(), .02, True)
    assert same_arm >= .002 and cross_arm >= .02


def test_clear_endpoints_with_interior_cross_arm_collision_are_rejected(guard):
    end = PATH_START.copy()
    end[:7] = HOME[:7]
    assert guard.check(PATH_START).safe and guard.check(end).safe
    result = guard.check_path(PATH_START, end)
    assert not result.safe
    assert 'left_' in result.reason and 'right_' in result.reason


def test_moving_other_arm_changes_the_same_single_arm_route(guard):
    end = PATH_START.copy()
    end[:7] = HOME[:7]
    assert not guard.check_path(PATH_START, end).safe
    # Each world configuration is re-evaluated; no cached per-arm safety result.
    displaced = end.copy()
    displaced[7:14] = HOME[7:14]
    assert guard.check(displaced).safe


def test_caller_order_is_preserved(xml, guard):
    reversed_guard = FullBodyCollision(xml, tuple(reversed(JOINTS)))
    for q in (READY, CROSS_NEAR):
        assert reversed_guard.check(q[::-1]).safe == guard.check(q).safe


def test_start_incident_path_checks_actual_negative_elbow_and_recovers_to_inside_limit(xml, guard):
    actual = HOME.copy()
    actual[JOINTS.index('right_elbow_pitch')] = -.0763
    robot = ET.fromstring(xml)
    limits = {
        name: tuple(float(robot.find(f"joint[@name='{name}']/limit").get(key))
                    for key in ('lower', 'upper')) for name in JOINTS}
    target, offsets = start_recovery_targets(JOINTS, actual, limits)
    assert offsets == {'right_elbow_pitch': -.0763}
    assert not guard.check(actual).safe
    measured = FullBodyCollision(xml, measurement_tolerance=START_MEASUREMENT_TOLERANCE)
    assert measured.check(actual).safe
    assert measured.check_path(actual, target).safe
    assert guard.check(target).safe
    # The strict guard and the real source model retain their original bounds.
    assert not guard.check(actual).safe
    assert float(robot.find("joint[@name='right_elbow_pitch']/limit").get('lower')) == 0.


def test_start_measurement_tolerance_does_not_bypass_cross_arm_collision(xml):
    measured = FullBodyCollision(xml, measurement_tolerance=START_MEASUREMENT_TOLERANCE)
    assert not measured.check(CROSS_NEAR).safe
    end = PATH_START.copy()
    end[:7] = HOME[:7]
    assert not measured.check_path(PATH_START, end).safe


@pytest.mark.parametrize('index,value', [
    (10, -START_MEASUREMENT_TOLERANCE - 1e-6), (14, -.00001), (15, .04701),
])
def test_start_measurement_band_rejects_large_arm_offset_and_any_gripper_offset(xml, index, value):
    measured = FullBodyCollision(xml, measurement_tolerance=START_MEASUREMENT_TOLERANCE)
    q = HOME.copy()
    q[index] = value
    assert not measured.check(q).safe


@pytest.mark.parametrize('tolerance', [
    -.1, START_MEASUREMENT_TOLERANCE + 1e-8, float('nan'), float('inf'), True])
def test_invalid_start_measurement_tolerance_is_rejected(xml, tolerance):
    with pytest.raises(ValueError, match='measurement tolerance'):
        FullBodyCollision(xml, measurement_tolerance=tolerance)


@pytest.mark.parametrize('tolerance', [
    -.1, START_MEASUREMENT_TOLERANCE + 1e-8, float('nan'), float('inf')])
def test_native_direct_call_cannot_bypass_measurement_tolerance_cap(tolerance):
    with pytest.raises(ValueError, match='Measurement tolerance'):
        NativeCollision('<robot name="r"><link name="base"/></robot>', [], [], tolerance)


class CountingNative:
    def __init__(self, native):
        self.native = native
        self.calls = 0
        self.failure = None

    def distance(self, *args):
        self.calls += 1
        if self.failure is not None:
            failure, self.failure = self.failure, None
            raise failure
        return self.native.distance(*args)


def counting_guard(xml, names=JOINTS):
    guard = FullBodyCollision(xml, names)
    native = CountingNative(guard._native)
    guard._native = native
    return guard, native


@pytest.mark.parametrize('posture', [READY, CROSS_NEAR], ids=['safe', 'unsafe'])
@pytest.mark.parametrize('reverse', [False, True], ids=['canonical', 'reversed'])
def test_exact_cached_results_match_cold_native_checks(xml, posture, reverse):
    names, q = (tuple(reversed(JOINTS)), posture[::-1]) if reverse else (JOINTS, posture)
    guard, native = counting_guard(xml, names)
    cold = guard.check(q)
    calls = native.calls
    assert calls > 0
    assert guard.check(q.copy()) == cold
    assert native.calls == calls
    guard._cache.clear()
    assert guard.check(q) == cold
    assert native.calls > calls


@pytest.mark.parametrize('joint_index', [7, 14], ids=['opposite-arm', 'gripper'])
def test_one_ulp_joint_change_cannot_reuse_a_cached_state(xml, joint_index):
    guard, native = counting_guard(xml)
    assert guard.check(READY).safe
    calls = native.calls
    changed = READY.copy()
    changed[joint_index] = np.nextafter(changed[joint_index], np.inf)
    result = guard.check(changed)
    assert native.calls > calls
    guard._cache.clear()
    assert guard.check(changed) == result


def test_clearance_change_cannot_reuse_an_old_collision_result(xml):
    guard, native = counting_guard(xml)
    guard.check(CROSS_NEAR)
    calls = native.calls
    guard.clearance = .03
    result = guard.check(CROSS_NEAR)
    assert native.calls > calls
    guard._cache.clear()
    assert guard.check(CROSS_NEAR) == result


def test_collision_cache_is_lru_bounded_to_sixty_four_exact_states(xml):
    guard, native = counting_guard(xml)
    states = []
    for number in range(65):
        q = READY.copy()
        q[0] += number * 1e-6
        states.append(q)
    for q in states[:64]:
        assert guard.check(q).safe
        assert len(guard._cache) <= 64
    calls = native.calls
    guard.check(states[0])  # Keep the oldest state alive by accessing it.
    assert native.calls == calls
    guard.check(states[64])
    assert len(guard._cache) == 64
    calls = native.calls
    guard.check(states[0])
    assert native.calls == calls
    guard.check(states[1])  # The least recently used state was evicted.
    assert native.calls > calls
    assert len(guard._cache) == 64


@pytest.mark.parametrize('error', [
    RuntimeError('transient native failure'),
    ValueError('transient native failure'),
])
def test_native_exceptions_are_not_cached_and_the_next_query_retries(xml, error):
    guard, native = counting_guard(xml)
    native.failure = error
    assert not guard.check(READY).safe
    assert not guard._cache
    calls = native.calls
    assert guard.check(READY).safe
    assert native.calls > calls
    calls = native.calls
    assert guard.check(READY).safe
    assert native.calls == calls


@pytest.mark.parametrize('distance', [np.nan, np.inf, -np.inf])
def test_nonfinite_native_results_are_not_cached(xml, monkeypatch, distance):
    guard, native = counting_guard(xml)
    with monkeypatch.context() as patch:
        patch.setattr(native, 'distance', lambda *_args: (distance, 'left', 'right'))
        assert not guard.check(READY).safe
        assert not guard._cache
    assert guard.check(READY).safe
    assert native.calls > 0


def test_path_checks_original_endpoint_values_for_exact_cache_reuse(xml):
    guard, native = counting_guard(xml)
    end = READY.copy()
    end[0] = .05
    # Reconstructing the endpoint through subtraction changes its last bit.
    assert not np.array_equal(READY + (end - READY), end)
    assert guard.check_path(READY, end).safe
    calls = native.calls
    assert guard.check(end).safe
    assert native.calls == calls


@pytest.mark.parametrize('q', [[0.] * 15, [float('nan')] * 16, [10.] * 16])
def test_invalid_collision_state_fails_closed(guard, q):
    assert not guard.check(q).safe


def test_missing_arm_geometry_cannot_silently_disable_collision_checks(xml):
    robot = ET.fromstring(xml)
    link = robot.find("link[@name='left_elbow_pitch_link']")
    link.remove(link.find('visual'))
    with pytest.raises(ValueError, match='Missing collision geometry'):
        FullBodyCollision(ET.tostring(robot, encoding='unicode'))


def test_generated_model_retains_body_and_supplements_both_elbows(xml):
    model, _, added = collision_model(xml)
    assert set(added) == {'left_elbow_pitch_link', 'right_elbow_pitch_link'}
    robot = ET.fromstring(model)
    # Two source primitives plus front/back torso shells and the lower post.
    assert len(robot.find("link[@name='world_root']").findall('collision')) == 5
    for side in ('left', 'right'):
        link = robot.find(f"link[@name='{side}_elbow_pitch_link']")
        assert link.find('collision/geometry/mesh') is not None


def test_changed_torso_mesh_requires_remeasuring_keepout_geometry(xml):
    robot = ET.fromstring(xml)
    mesh = robot.find("link[@name='world_root']/visual/geometry/mesh")
    mesh.set('filename', 'package://lite_urdf/meshes/left_shoulder_pitch_link_visual.stl')
    with pytest.raises(ValueError, match='world_root visual mesh changed'):
        collision_model(ET.tostring(robot, encoding='unicode'))


@pytest.mark.parametrize('missing', ['link', 'geometry', 'mimic'])
def test_passive_finger_cannot_disappear_from_collision_model(xml, missing):
    robot = ET.fromstring(xml)
    link = robot.find("link[@name='left_gripper_finger_right_link']")
    joint = robot.find("joint[@name='left_gripper_passive_joint']")
    if missing == 'link':
        robot.remove(link)
        robot.remove(joint)
    elif missing == 'geometry':
        for item in link.findall('collision') + link.findall('visual'):
            link.remove(item)
    else:
        joint.remove(joint.find('mimic'))
    with pytest.raises(ValueError):
        FullBodyCollision(ET.tostring(robot, encoding='unicode'))


def test_unobserved_extra_moving_joint_is_rejected(xml):
    robot = ET.fromstring(xml)
    joint = robot.find("joint[@name='head_camera_joint']")
    joint.set('type', 'revolute')
    ET.SubElement(joint, 'axis', xyz='0 0 1')
    ET.SubElement(joint, 'limit', lower='-1', upper='1', effort='1', velocity='1')
    with pytest.raises(ValueError, match='Unobserved moving'):
        FullBodyCollision(ET.tostring(robot, encoding='unicode'))


def test_native_partial_mesh_load_is_not_mistaken_for_complete_geometry():
    xml = """<robot name="broken"><link name="base">
      <collision><geometry><box size="1 1 1"/></geometry></collision>
      <collision><geometry><mesh filename="file:///tmp/nonexistent_lite_mesh.stl"/>
      </geometry></collision></link></robot>"""
    with pytest.raises(ValueError, match='Cannot load collision geometry'):
        NativeCollision(xml, [], [])


def test_arms_only_model_encloses_unobserved_full_gripper_stroke(xml):
    observed = ET.fromstring(collision_model(xml)[0])
    unobserved = ET.fromstring(collision_model(xml, unobserved_grippers=True)[0])
    for side in ('left', 'right'):
        for finger in ('left', 'right'):
            query = f"link[@name='{side}_gripper_finger_{finger}_link']/collision/geometry/box"
            size = np.fromstring(observed.find(query).get('size'), sep=' ')
            envelope = np.fromstring(unobserved.find(query).get('size'), sep=' ')
            assert np.all(envelope >= size)
            assert np.sum(envelope - size) == pytest.approx(.047)
    assert FullBodyCollision(xml, ARM_JOINTS).check(READY[:14]).safe


def test_unobserved_gripper_reference_cannot_shift_the_stroke_envelope(xml):
    robot = ET.fromstring(xml)
    robot.find("joint[@name='left_gripper']/limit").set('lower', '.01')
    with pytest.raises(ValueError, match='stroke must be'):
        FullBodyCollision(ET.tostring(robot, encoding='unicode'), ARM_JOINTS)


@pytest.mark.parametrize('damage', ['nan_scale', 'zero_box', 'bad_origin', 'unknown_shape'])
def test_malformed_geometry_is_rejected_before_urdf_can_discard_it(xml, damage):
    robot = ET.fromstring(xml)
    finger = robot.find("link[@name='left_gripper_finger_right_link']/collision")
    if damage == 'nan_scale':
        finger.find('geometry/mesh').set('scale', 'nan 1 1')
    elif damage == 'zero_box':
        robot.find("link[@name='world_root']/collision/geometry/box").set('size', '0 0 0')
    elif damage == 'bad_origin':
        finger.find('origin').set('xyz', '0 inf 0')
    else:
        finger.find('geometry/mesh').tag = 'unrecognised'
    with pytest.raises(ValueError, match='collision'):
        FullBodyCollision(ET.tostring(robot, encoding='unicode'))


def vertices(path):
    data = path.read_bytes()
    count = struct.unpack_from('<I', data, 80)[0]
    triangles = np.ndarray((count,), dtype=np.dtype([
        ('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attr', '<u2')]),
        buffer=data, offset=84)
    return np.unique(triangles['vertices'].reshape(-1, 3), axis=0).astype(float)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_elbow_outer_hull_contains_every_original_mesh_triangle(side):
    visual = vertices(Path(get_package_share_directory('lite_urdf'))
                      / f'meshes/{side}_elbow_pitch_link_visual.stl')
    convex = vertices(Path(get_package_share_directory('bar_teleop_ik'))
                      / f'meshes/{side}_elbow_convex.stl')
    planes = ConvexHull(convex).equations
    # All triangle vertices inside a convex body implies all complete triangles inside.
    for block in np.array_split(visual, 20):
        assert np.max(block @ planes[:, :3].T + planes[:, 3]) <= 1e-8
