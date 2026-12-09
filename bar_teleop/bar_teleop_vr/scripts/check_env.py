#!/usr/bin/env python3
"""Check the VR environment without initializing ROS, SDK or ADB clients."""

import argparse
import hashlib
import importlib
import os
from pathlib import Path
import sys


PACKAGES = (
    'bar_msgs', 'lite_urdf', 'lite_description', 'lite_bridge', 'lite_bringup',
    'lite_driver', 'lite_controller', 'lite_calibration', 'robstride_msgs',
    'bar_teleop_ik', 'bar_teleop_vr', 'bar_teleop_pico', 'bar_teleop_quest',
)


def _ros_source():
    """Report where the active ROS comes from: conda 还是系统 /opt/ros。"""
    distro = os.environ.get('ROS_DISTRO', '')
    conda_prefix = os.environ.get('CONDA_PREFIX', '')
    if conda_prefix and (Path(conda_prefix) / 'share' / distro).is_dir():
        return f'conda 环境 {Path(conda_prefix).name}'
    if conda_prefix:
        return f'conda 环境 {Path(conda_prefix).name}（未在其中找到 share/{distro}）'
    return f'系统 /opt/ros/{distro}'


def _venv_interpreter(path, venv):
    """Do not resolve the executable symlink back to /usr/bin/python3."""
    candidate = Path(path)
    return (
        candidate.is_absolute() and candidate.is_file()
        and candidate.parent.resolve() == (venv / 'bin').resolve()
        and candidate.name in ('python', 'python3', 'python3.12')
    )


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='只读检查 VR 专用环境；不初始化 ROS、SDK 或 ADB 客户端。')
    parser.add_argument(
        '--device', choices=('pico', 'quest', 'both'), default='both',
        help='选择要检查的设备 SDK 和输入入口；默认 both，基础 ROS 包始终检查')
    parser.add_argument('--headless', action='store_true', help='终端遥操无需检查 Tk 界面')
    args = parser.parse_args(argv)
    sys.dont_write_bytecode = True
    root = Path(__file__).resolve().parents[3]
    venv = root / '.venv-vr'
    install = root / 'install-vr'
    failures = []

    def report(ok, label, detail):
        print(f'{"PASS" if ok else "FAIL"} {label}：{detail}')
        if not ok:
            failures.append(label)

    def load(name, attribute=None):
        label = name if attribute is None else name + '.' + attribute
        try:
            module = importlib.import_module(name)
            if attribute is not None:
                getattr(module, attribute)
            version = getattr(module, '__version__', '')
            origin = getattr(module, '__file__', '')
            report(True, label, ' '.join(str(value) for value in (version, origin) if value))
            return module
        except Exception as exc:
            report(False, label, str(exc).splitlines()[0] or type(exc).__name__)
            return None

    python_ok = sys.version_info[:2] == (3, 12)
    report(python_ok, 'Python 版本', sys.version.split()[0]
           + ('' if python_ok else '；需要 3.12，请删除 .venv-vr 后重新运行 ./install_vr.sh'))
    distro = os.environ.get('ROS_DISTRO')
    report(bool(distro), 'ROS 版本',
           f'{distro}（{_ros_source()}）' if distro else
           '未 source ROS；先 source bar_teleop/bar_teleop_vr/scripts/env.sh，'
           '或直接用 ./start_vr.sh 启动（会自动加载环境）')
    if distro and distro != 'jazzy':
        print(f'WARN ROS 版本：当前是 {distro}；整套流程只在 jazzy 上验证过，'
              '其他版本仅供试用，遇到缺包请按 README 的“安装”一节处理。')
    report(Path(sys.prefix).resolve() == venv.resolve(), 'Python 环境',
           f'{sys.prefix}；预期 {venv}')
    report(_venv_interpreter(sys.executable, venv), '实际解释器', sys.executable)
    for name in ('rclpy', 'numpy', 'scipy'):
        load(name)
    if not args.headless:
        load('tkinter', 'Tk')
    load('yaml', 'safe_load')
    load('vr_profile', 'SessionOptions')
    load('robstride_msgs.msg', 'MotionCommand')
    load('robstride_msgs.srv', 'SetMode')
    load('controller_manager_msgs.srv', 'ListControllers')
    load('control_msgs.msg', 'DynamicJointState')
    load('tf2_ros', 'TransformBroadcaster')
    load('tf2_ros', 'Buffer')
    load('bar_teleop_vr.tracking_tf', 'TrackingTFBroadcaster')
    load('bar_teleop_vr.follow_target_tf', 'follow_target_transforms')
    load('bar_teleop_vr.abc_pose_source', 'VrFollowPoseSource')
    load('integrations.lite_move_controller', 'MoveControllerSink')
    messages = load('bar_msgs.msg', 'VRState')
    if messages is not None:
        expected_head_fields = {
            'head_header': 'std_msgs/Header',
            'head_pose': 'geometry_msgs/Pose',
            'head_valid': 'boolean',
        }
        fields = messages.VRState.get_fields_and_field_types()
        missing = [name for name, field_type in expected_head_fields.items()
                   if fields.get(name) != field_type]
        report(not missing, 'VRState 头显接口',
               'head_header / head_pose / head_valid 已生成' if not missing else
               '缺少或类型不匹配：' + ', '.join(missing)
               + '；停止旧节点，在独立目录运行 ./build_vr.sh 全量重建，'
               '然后重新 source bar_teleop/bar_teleop_vr/scripts/env.sh')
    native = load('bar_teleop_ik._moveit_backend', 'NativeChain')
    if native is not None:
        methods = ('forward', 'jacobian', 'solve', 'track', 'track_lite')
        complete = callable(native.NativeChain) and all(
            callable(getattr(native.NativeChain, method, None)) for method in methods)
        report(complete, 'MoveIt 原生接口',
               'FK / Jacobian / IK / KDL 与 Lite 微分连续跟随' if complete else
               '原生扩展接口不完整，请重新构建 bar_teleop_ik')
        posture_api = getattr(native, 'TRACKING_POSTURE_API_VERSION', 0)
        posture_supported = isinstance(posture_api, int) and posture_api >= 1
        report(posture_supported,
               'MoveIt 姿态偏好接口', f'API={posture_api}；'
               + ('已支持' if posture_supported else '原生扩展过旧，请重新构建 bar_teleop_ik'))
        goal_api = getattr(native, 'TRACKING_GOAL_API_VERSION', 0)
        goal_supported = isinstance(goal_api, int) and goal_api >= 1
        report(goal_supported, 'MoveIt 连续目标接口', f'API={goal_api}；'
               + ('已支持' if goal_supported else '原生扩展过旧，请重新构建 bar_teleop_ik'))
    load('bar_teleop_ik.kinematics', 'KinematicChain')
    load('bar_teleop_ik._collision_backend', 'NativeCollision')
    load('bar_teleop_ik.collision', 'FullBodyCollision')

    index = load('ament_index_python.packages', 'get_package_prefix')
    prefixes = {}
    if index is not None:
        for package in PACKAGES:
            try:
                prefix = Path(index.get_package_prefix(package))
                prefixes[package] = prefix
                allowed = (install.resolve(), (install / package).resolve())
                report(prefix.resolve() in allowed, f'ROS 包 {package}', str(prefix))
            except Exception as exc:
                report(False, f'ROS 包 {package}', str(exc).splitlines()[0])
        for package, relative in (
                ('lite_bringup', 'share/lite_bringup/launch/lite_bringup.launch.py'),
                ('lite_driver', 'lib/lite_driver/robstride_discover'),
                ('lite_bringup', 'lib/lite_bringup/setup_can_lite.sh')):
            if package in prefixes:
                path = prefixes[package] / relative
                report(path.is_file(), path.name, str(path))
        if 'bar_teleop_ik' in prefixes:
            mesh_dir = prefixes['bar_teleop_ik'] / 'share/bar_teleop_ik/meshes'
            for side in ('left', 'right'):
                mesh = mesh_dir / f'{side}_elbow_convex.stl'
                report(mesh.is_file(), f'{side} 回零碰撞模型', str(mesh))

    entries = [('bar_teleop_vr', 'vr_teleop'), ('bar_teleop_vr', 'calibrate_vr'),
               ('bar_teleop_vr', 'vr_policy_source')]
    if args.device in ('pico', 'both'):
        entries.append(('bar_teleop_pico', 'pico_input'))
        sdk = load('xrobotoolkit_sdk')
        if sdk is not None:
            version = getattr(sdk, 'SNAPSHOT_API_VERSION', 0)
            report(isinstance(version, int) and version >= 1
                   and callable(getattr(sdk, 'get_snapshot', None)),
                   'PICO 增强快照接口', f'SNAPSHOT_API_VERSION={version}；未调用 init')
    if args.device in ('quest', 'both'):
        entries.append(('bar_teleop_quest', 'quest_input'))
        load('ppadb.client', 'Client')
        session = load('vr_session', 'APK_FILES')
        if session is not None:
            name, expected_digest = session.APK_FILES['quest']
            apk = root / 'dependencies/device_installers' / name
            try:
                with apk.open('rb') as stream:
                    digest = hashlib.file_digest(stream, 'sha256').hexdigest()
                report(digest == expected_digest, 'Quest 头显坐标 APK',
                       f'{apk}；SHA-256={digest}'
                       + ('' if digest == expected_digest else '；文件校验不符，请恢复交付版 APK'))
            except OSError as exc:
                report(False, 'Quest 头显坐标 APK', str(exc).splitlines()[0])

    for package, executable in entries:
        prefix = prefixes.get(package)
        path = prefix / 'lib' / package / executable if prefix else None
        try:
            if path is None:
                raise FileNotFoundError('ROS 包未发现，无法检查入口')
            with path.open(encoding='utf-8') as stream:
                first = stream.readline().strip()
            shebang = first[2:].strip().split() if first.startswith('#!') else []
            # setuptools may add the legitimate Python -x option when a
            # generated console script has a shell-compatible header.
            valid_options = shebang[1:] in ([], ['-x']) if shebang else False
            interpreter = shebang[0] if shebang else ''
            report(valid_options and _venv_interpreter(interpreter, venv), f'入口 {executable}',
                   f'{path} → {first or "缺少 shebang"}')
        except (OSError, UnicodeError) as exc:
            report(False, f'入口 {executable}', str(exc).splitlines()[0])

    print(f'检查完成：{len(failures)} 项失败；未连接设备或启动 ROS 节点。')
    if failures:
        print('排错：先在仓库根目录运行 ./install_vr.sh（会自动补装缺失依赖并重建）；'
              f'仍失败请看 {Path(__file__).resolve().parents[1] / "README.md"} 的“排错”一节。')
    return 1 if failures else 0


if __name__ == '__main__':
    raise SystemExit(main())
