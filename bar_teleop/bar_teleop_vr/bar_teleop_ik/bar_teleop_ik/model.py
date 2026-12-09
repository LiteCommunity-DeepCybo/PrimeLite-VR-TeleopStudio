"""Canonical Lite joint inventory shared by ROS IK and VR teleoperation."""

from pathlib import Path

ARM_SUFFIXES = (
    'shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow_pitch',
    'wrist_yaw', 'wrist_roll', 'wrist_pitch',
)
SIDES = ('left', 'right')
ARM_JOINTS = tuple(f'{side}_{suffix}' for side in SIDES for suffix in ARM_SUFFIXES)
JOINTS = ARM_JOINTS + ('left_gripper', 'right_gripper')


def canonical_model_path():
    """Locate the active ROS model, with a source fallback for offline tests."""
    try:
        from ament_index_python.packages import get_package_share_directory
        installed = Path(get_package_share_directory('lite_urdf')) / 'urdf/lite.urdf.xacro'
        if installed.is_file():
            return installed
    except (ImportError, LookupError):
        pass
    for ancestor in Path(__file__).resolve().parents:
        for folder in ('dependencies/lite_urdf', 'lite_urdf'):
            source = ancestor / folder / 'urdf/lite.urdf.xacro'
            if source.is_file():
                return source
    raise FileNotFoundError('lite_urdf is neither installed nor present in the source bundle')
