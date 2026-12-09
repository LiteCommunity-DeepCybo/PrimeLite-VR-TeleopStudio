"""Full Lite collision geometry and sampled, clearance-checked joint paths.

This is a model-based self-collision guard, not an environment or contact sensor.
Only mechanically connected assemblies are exempt; opposite arms never are.
"""

from collections import OrderedDict
from copy import deepcopy
from dataclasses import dataclass
import hashlib
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET
from urllib.parse import unquote

from ament_index_python.packages import get_package_share_directory
from bar_teleop_ik._collision_backend import NativeCollision
from bar_teleop_ik.model import ARM_JOINTS, JOINTS
from bar_teleop_ik.startup_recovery import START_MEASUREMENT_TOLERANCE
import numpy as np
from scipy.spatial.transform import Rotation


ELBOW_SOURCE_HASHES = {
    'left': '96d9d9b0b99d826fad6d27113ccc265716458215a215b4ca60553fb9d543b2ac',
    'right': '2d85ab378bf6153e38ab574ffcc7cb5c9537df45f1b41f072e56da7752a396f5',
}
WORLD_ROOT_SOURCE_HASH = '930a809256cfd3344f5a2da9c749535c24849a32dfbaccb10a7aee027c6d995a'


@dataclass(frozen=True)
class CollisionResult:
    safe: bool
    distance: float
    reason: str = ''


def _triple(text, context, *, positive=False):
    try:
        values = np.array([float(value) for value in text.split()])
    except (ValueError, AttributeError) as exc:
        raise ValueError(f'Invalid collision {context}') from exc
    if (values.shape != (3,) or not np.isfinite(values).all()
            or (positive and np.any(values <= 0))):
        raise ValueError(f'Invalid collision {context}')
    return values


def _validate_geometry(element):
    """URDF may discard malformed shapes with only a log: validate before parsing."""
    origin = element.find('origin')
    if origin is not None:
        _triple(origin.get('xyz', '0 0 0'), 'origin xyz')
        _triple(origin.get('rpy', '0 0 0'), 'origin rpy')
    geometry = element.find('geometry')
    if len(element.findall('geometry')) != 1 or geometry is None or len(geometry) != 1:
        raise ValueError('Collision must contain exactly one geometry')
    shape = geometry[0]
    if shape.tag == 'box':
        _triple(shape.get('size'), 'box size', positive=True)
    elif shape.tag in ('sphere', 'cylinder'):
        for name in ('radius', 'length') if shape.tag == 'cylinder' else ('radius',):
            value = float(shape.get(name, 'nan'))
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'Invalid collision {shape.tag} {name}')
    elif shape.tag == 'mesh':
        _triple(shape.get('scale', '1 1 1'), 'mesh scale', positive=True)
        if not shape.get('filename'):
            raise ValueError('Collision mesh needs a filename')
    else:
        raise ValueError(f'Unsupported collision geometry: {shape.tag}')


def _mesh_file(url):
    if url.startswith('package://'):
        package, relative = url[len('package://'):].split('/', 1)
        return Path(get_package_share_directory(package)) / unquote(relative)
    return Path(unquote(url.removeprefix('file://')))


def _mesh_box(visual):
    """Conservative AABB of the actual binary STL, in the visual's local frame."""
    mesh = visual.find('geometry/mesh')
    data = _mesh_file(mesh.get('filename')).read_bytes()
    if len(data) < 84:
        raise ValueError('Collision supplement requires a valid binary STL')
    count = struct.unpack_from('<I', data, 80)[0]
    if count == 0 or len(data) != 84 + count * 50:
        raise ValueError('Collision supplement requires a valid binary STL')
    triangles = np.ndarray((count,), dtype=np.dtype([
        ('normal', '<f4', (3,)), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')]),
        buffer=data, offset=84)
    vertices = triangles['vertices'].reshape(-1, 3).astype(float)
    scale = _triple(mesh.get('scale', '1 1 1'), 'mesh scale', positive=True)
    if not np.isfinite(vertices).all():
        raise ValueError('Invalid mesh coordinates or scale')
    vertices *= scale
    if not np.isfinite(vertices).all():
        raise ValueError('Nonfinite scaled collision mesh')
    lower, upper = vertices.min(axis=0), vertices.max(axis=0)
    if np.any(upper <= lower):
        raise ValueError('Degenerate collision supplement')
    collision = ET.Element('collision')
    origin = visual.find('origin')
    xyz = _triple(origin.get('xyz', '0 0 0') if origin is not None else '0 0 0', 'origin xyz')
    rpy = _triple(origin.get('rpy', '0 0 0') if origin is not None else '0 0 0', 'origin rpy')
    center = xyz + Rotation.from_euler('xyz', rpy).apply((lower + upper) * .5)
    ET.SubElement(collision, 'origin', xyz=' '.join(map(str, center)),
                  rpy=' '.join(map(str, rpy)))
    ET.SubElement(ET.SubElement(collision, 'geometry'), 'box',
                  size=' '.join(map(str, upper - lower)))
    return collision


def collision_model(urdf_xml, *, unobserved_grippers=False):
    robot = ET.fromstring(urdf_xml)
    links = {link.get('name'): link for link in robot.findall('link')}
    allowed = set()
    for joint in robot.findall('joint'):
        parent, child = joint.find('parent').get('link'), joint.find('child').get('link')
        if ((parent.startswith('left_') and child.startswith('right_'))
                or (parent.startswith('right_') and child.startswith('left_'))):
            raise ValueError('A mechanical adjacency cannot exempt opposite arms')
        allowed.add(tuple(sorted((parent, child))))
    supplements = []
    for name, link in links.items():
        for collision in link.findall('collision'):
            _validate_geometry(collision)
        if not link.findall('collision') and link.findall('visual'):
            for visual in link.findall('visual'):
                _validate_geometry(visual)
                if name in ('left_elbow_pitch_link', 'right_elbow_pitch_link'):
                    side = name.split('_')[0]
                    source = visual.find('geometry/mesh')
                    if (source is None or hashlib.sha256(_mesh_file(
                            source.get('filename')).read_bytes()).hexdigest()
                            != ELBOW_SOURCE_HASHES[side]):
                        raise ValueError(f'{side} elbow mesh changed; regenerate collision hull')
                    collision = deepcopy(visual)
                    collision.tag = 'collision'
                    mesh = collision.find('geometry/mesh')
                    mesh.set('filename', 'package://bar_teleop_ik/meshes/'
                             + side + '_elbow_convex.stl')
                    link.append(collision)
                elif visual.find('geometry/mesh') is not None:
                    link.append(_mesh_box(visual))
                else:
                    collision = deepcopy(visual)
                    collision.tag = 'collision'
                    link.append(collision)
            supplements.append(name)
        for mesh in link.findall('collision/geometry/mesh'):
            path = _mesh_file(mesh.get('filename'))
            if not path.is_file():
                raise ValueError(f'Missing collision mesh: {path}')
            mesh.set('filename', path.resolve().as_uri())
        # Enclose the detailed finger meshes in conservative boxes. FCL mesh
        # distance on four 5000-face fingers would exceed the control budget;
        # the enclosing primitive can only reject extra paths, not shrink a
        # collision body. The physical and visualization URDFs stay untouched.
        for collision in list(link.findall('collision')):
            if (collision.find('geometry/mesh') is not None
                    and name not in ('left_elbow_pitch_link', 'right_elbow_pitch_link')):
                box = _mesh_box(collision)
                link.remove(collision)
                link.append(box)
    # The two fingers share a wrist carrier and intentionally meet when closed.
    # No cross-arm pair, elbow/upper-arm pair or body/forearm pair is exempted.
    for side in ('left', 'right'):
        fingers = (f'{side}_gripper_finger_left_link', f'{side}_gripper_finger_right_link')
        if all(name in links for name in fingers):
            allowed.add(tuple(sorted(fingers)))
    joints = {joint.get('name'): joint for joint in robot.findall('joint')}
    for name, joint in joints.items():
        if (joint.get('type') != 'fixed' and joint.find('mimic') is None
                and name not in JOINTS):
            raise ValueError(f'Unobserved moving collision joint: {name}')
    for side in ('left', 'right'):
        for suffix, finger in (('gripper', 'left'), ('gripper_passive_joint', 'right')):
            name = f'{side}_{suffix}'
            joint = joints.get(name)
            child = f'{side}_gripper_finger_{finger}_link'
            if (joint is None or joint.get('type') != 'prismatic' or child not in links
                    or joint.find('child').get('link') != child
                    or not links[child].findall('collision')):
                raise ValueError(f'Missing gripper collision geometry or joint: {name}')
            limit = joint.find('limit')
            if (limit is None or float(limit.get('lower', 'nan')) != 0.
                    or abs(float(limit.get('upper', 'nan')) - .047) > 1e-9
                    or not math.isfinite(float(limit.get('upper', 'nan')))):
                raise ValueError(f'Gripper collision stroke must be [0, 0.047]: {name}')
            mimic = joint.find('mimic')
            if finger == 'right' and (
                    mimic is None or mimic.get('joint') != f'{side}_gripper'
                    or float(mimic.get('multiplier', '1')) != 1.
                    or float(mimic.get('offset', '0')) != 0.):
                raise ValueError(f'Invalid gripper mimic collision joint: {name}')
            if finger == 'left' and mimic is not None:
                raise ValueError(f'Active gripper cannot be a mimic: {name}')
    if unobserved_grippers:
        # Arms-only hardware supplies no finger encoders. Enclose the complete
        # possible stroke instead of silently assuming physically closed fingers.
        for name, joint in joints.items():
            if 'gripper' not in name or joint.get('type') != 'prismatic':
                continue
            limit, axis = joint.find('limit'), joint.find('axis')
            lower, upper = float(limit.get('lower')), float(limit.get('upper'))
            direction = np.fromstring(axis.get('xyz'), sep=' ')
            direction /= np.linalg.norm(direction)
            child = links[joint.find('child').get('link')]
            for collision in child.findall('collision'):
                box, origin = collision.find('geometry/box'), collision.find('origin')
                if box is None or origin is None:
                    raise ValueError('Unobserved grippers require bounded collision boxes')
                xyz = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
                rotation = Rotation.from_euler(
                    'xyz', np.fromstring(origin.get('rpy', '0 0 0'), sep=' '))
                size = np.fromstring(box.get('size'), sep=' ')
                size += np.abs(rotation.inv().apply(direction)) * (upper - lower)
                xyz += direction * ((upper + lower) / 2.)
                origin.set('xyz', ' '.join(map(str, xyz)))
                box.set('size', ' '.join(map(str, size)))
    for name in ARM_JOINTS:
        if name not in joints:
            raise ValueError(f'Missing collision joint: {name}')
        child = joints[name].find('child').get('link')
        if joints[name].get('type') != 'revolute' or joints[name].find('mimic') is not None:
            raise ValueError(f'Invalid arm collision joint: {name}')
        if not links[child].findall('collision'):
            raise ValueError(f'Missing collision geometry: {child}')
    if 'world_root' not in links or not links['world_root'].findall('collision'):
        raise ValueError('Missing collision geometry: world_root')
    # The stock collision cylinders leave the torso's front/back shell and
    # lower support post uncovered. These conservative primitives are bounded
    # from vertical slices of the checked-in world_root_visual mesh. Refuse an
    # updated mesh until its envelope has been remeasured, rather than quietly
    # using stale keep-out geometry for a different robot body.
    root_visual = links['world_root'].find('visual/geometry/mesh')
    if (root_visual is None or hashlib.sha256(
            _mesh_file(root_visual.get('filename')).read_bytes()).hexdigest()
            != WORLD_ROOT_SOURCE_HASH):
        raise ValueError('world_root visual mesh changed; regenerate collision envelope')
    for center, size in (
            ((0., .058, .755), (.125, .055, .22)),
            ((0., -.070, .755), (.125, .045, .22)),
            ((-.003, .048, .375), (.060, .060, .16))):
        collision = ET.SubElement(links['world_root'], 'collision')
        ET.SubElement(collision, 'origin', xyz=' '.join(map(str, center)), rpy='0 0 0')
        ET.SubElement(ET.SubElement(collision, 'geometry'), 'box',
                      size=' '.join(map(str, size)))
    for link in links.values():
        for collision in link.findall('collision'):
            _validate_geometry(collision)
    return ET.tostring(robot, encoding='unicode'), sorted(allowed), tuple(supplements)


class FullBodyCollision:
    """FCL checks every interpolated state, including both endpoints and grippers.

    Cross-arm 20 mm clearance and dense interpolation reduce the gap
    between discrete samples. They do not constitute continuous swept-volume
    certification or cover unmodelled tools, obstacles or calibration errors.
    """

    def __init__(self, urdf_xml, names=JOINTS, clearance=.02, *, measurement_tolerance=0.):
        self.names = tuple(names)
        if len(set(self.names)) != len(self.names) or set(self.names) not in (
                set(ARM_JOINTS), set(JOINTS)):
            raise ValueError('Collision guard requires the complete Lite joint inventory')
        self.clearance = float(clearance)
        if not math.isfinite(self.clearance) or not .005 <= self.clearance <= .05:
            raise ValueError('collision clearance must be between 5 and 50 mm')
        if (isinstance(measurement_tolerance, bool)
                or not math.isfinite(measurement_tolerance)
                or not 0. <= measurement_tolerance <= START_MEASUREMENT_TOLERANCE):
            raise ValueError('measurement tolerance must be between zero and 10 degrees')
        xml, self.allowed_pairs, self.supplemented_links = collision_model(
            urdf_xml, unobserved_grippers=set(self.names) == set(ARM_JOINTS))
        # This only permits geometric evaluation of a real near-limit starting
        # measurement. Native FK uses q unchanged; neither the model limits nor
        # any physical, IK or command model is expanded.
        self._native = NativeCollision(
            xml, list(self.names), self.allowed_pairs, float(measurement_tolerance))
        self._angular = np.array([not name.endswith('_gripper') for name in self.names])
        # The model is immutable for this guard's lifetime. Adjacent sampled
        # edges share exact endpoints, so reuse only those identical full states.
        self._cache = OrderedDict()

    def _vector(self, q):
        q = np.asarray(q, dtype=float)
        if q.shape != (len(self.names),) or not np.isfinite(q).all():
            raise ValueError('Collision check requires a complete finite joint state')
        return q

    def check(self, q):
        try:
            q = self._vector(q)
            clearance = self.clearance
            key = (clearance, q.tobytes())
            cached = self._cache.get(key)
            if cached is not None:
                self._cache.move_to_end(key)
                return cached
            nearest = self._query(q.tolist())
            if not math.isfinite(nearest.distance):
                return nearest
            self._cache[key] = nearest
            if len(self._cache) > 64:
                self._cache.popitem(last=False)
            return nearest
        except (ValueError, RuntimeError) as exc:
            return CollisionResult(False, -math.inf, str(exc))

    def _query(self, values, active=()):
        # Same-arm mechanical gaps are small by design (2.7 mm near the
        # straight elbow). Keep all non-adjacent pairs checked with 2 mm,
        # and require the larger operator margin between the two arms.
        if active and hasattr(self._native, 'distance_policy'):
            safe, distance, first, second = self._native.distance_policy(
                values, self.clearance, *active)
            if safe and (math.isfinite(distance) or distance == math.inf):
                return CollisionResult(True, distance)
            return CollisionResult(
                False, distance,
                f'collision: {first} / {second}' if distance <= 0 else
                f'{first} / {second}: {distance:.4f} m clearance')
        nearest = CollisionResult(True, math.inf)
        for threshold, cross_only in ((.002, False), (self.clearance, True)):
            distance, first, second = self._native.distance(values, threshold, cross_only)
            if not math.isfinite(distance) or distance < threshold:
                return CollisionResult(
                    False, distance,
                    f'collision: {first} / {second}' if distance <= 0 else
                    f'{first} / {second}: {distance:.4f} m clearance')
            if distance < nearest.distance:
                nearest = CollisionResult(True, distance)
        return nearest

    def check_path(self, start, end):
        start, end = self._vector(start), self._vector(end)
        delta = np.abs(end - start)
        # Use total joint travel, not only the largest joint: seven small
        # rotations together can sweep a much greater volume than one alone.
        count = max(1, int(math.ceil(np.sum(delta[self._angular]) / .004)),
                    int(math.ceil(np.sum(delta[~self._angular]) / .0005)))
        nearest = CollisionResult(True, math.inf)
        active = (any(delta[index] > 0 for index, name in enumerate(self.names)
                      if name.startswith('left_')),
                  any(delta[index] > 0 for index, name in enumerate(self.names)
                      if name.startswith('right_')))
        for part in range(count + 1):
            sample = (start if part == 0 else end if part == count else
                      start + (part / count) * (end - start))
            if part == 0 or part == count:
                result = self.check(sample)
            else:
                try:
                    result = self._query(sample.tolist(), active)
                except (ValueError, RuntimeError) as exc:
                    return CollisionResult(False, -math.inf, str(exc))
            if not result.safe:
                return result
            if result.distance < nearest.distance:
                nearest = result
        return nearest
