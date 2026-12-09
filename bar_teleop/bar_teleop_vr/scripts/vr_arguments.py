"""Shared argument parsing also works before the ROS or Python environment exists."""

import argparse
import json
from pathlib import Path
import sys

from vr_devices import device_family, MODEL_LABELS
from vr_paths import default_hardware_config


def session_arguments(argv):
    parser = argparse.ArgumentParser(
        prog='./start_vr.sh',
        description='Lite VR 遥操控制台。空参打开网页控制台，gui 打开 Tk 界面。',
        epilog='运行 ./start_vr.sh hardware --help 查看 CAN 与标定工具。')
    parser.add_argument('device', nargs='?', choices=(*MODEL_LABELS, 'pico', 'quest'),
                        help='具体头显型号或兼容的设备系列')
    parser.add_argument('--mode', choices=('simulation', 'hardware'))
    parser.add_argument('--connection', choices=('usb', 'wifi'))
    parser.add_argument('--serial', help='USB 序列号或已授权头显的无线 ADB 地址（IP:端口）')
    parser.add_argument('--profile', type=Path, help='显式读取 GUI 导出的配置 JSON')
    parser.add_argument('--hardware-config', help='硬件与 CAN 总线配置 YAML')
    parser.add_argument('--calibration-file', help='机器人标定 YAML')
    parser.add_argument('--ik-backend', choices=('lite_differential', 'moveit'))
    parser.add_argument('--robot-mode', choices=('arms', 'arms_grippers'))
    parser.add_argument('--no-rviz', action='store_false', dest='rviz', default=None,
                        help='关闭 RViz 窗口')
    parser.add_argument('--check', action='store_true', help='只读验证环境与配置')
    return parser.parse_args(argv)


def web_arguments(argv):
    parser = argparse.ArgumentParser(
        prog='./start_vr.sh web',
        description='Lite VR 网页控制台。仅监听 127.0.0.1，用浏览器操作同一会话。')
    parser.add_argument('--port', type=int, default=8766,
                        help='监听端口，默认 8766')
    parser.add_argument('--no-browser', action='store_true', help='不自动打开浏览器')
    return parser.parse_args(argv)


def hardware_arguments(argv):
    parser = argparse.ArgumentParser(prog='./start_vr.sh hardware', description='Lite 真机 CAN 与标定工具')
    commands = parser.add_subparsers(dest='action', required=True)
    commands.add_parser('ports', help='列出 SocketCAN 接口和 USB 适配器序列号')
    bind = commands.add_parser('bind', help='记录左右 CAN 适配器')
    bind.add_argument('--hardware-config', type=Path, default=default_hardware_config())
    bind.add_argument('--left', required=True)
    bind.add_argument('--right', required=True)
    bind.add_argument('--output', type=Path, required=True)
    for action in ('can-up', 'scan', 'calibrate'):
        sub = commands.add_parser(action)
        sub.add_argument('--hardware-config', type=Path, default=default_hardware_config())
        sub.add_argument('--robot-mode', choices=('arms', 'arms_grippers'), default='arms_grippers')
        if action == 'calibrate':
            sub.add_argument('--method', choices=('ii_pose', 'range'), required=True)
            sub.add_argument('--joint-group', choices=('all', 'arms', 'grippers'), default='all')
            sub.add_argument('--output', type=Path, required=True)
    return parser.parse_args(argv)


def bootstrap_route(argv):
    if argv[:1] == ['gui']:
        session_arguments(argv[1:])
        return 'gui'
    if argv[:1] == ['web']:
        web_arguments(argv[1:])
        return 'web'
    if argv[:1] == ['hardware']:
        hardware_arguments(argv[1:])
        return 'common'
    args = session_arguments(argv)
    if args.check:
        return 'check'
    if args.profile:
        with args.profile.expanduser().open(encoding='utf-8') as stream:
            profile = json.load(stream)
        if (not isinstance(profile, dict) or profile.get('format') != 'lite_ros2_vr_gui'
                or profile.get('version') != 1):
            raise ValueError('请选择 ROS GUI 导出的配置 JSON')
        model = device_family(args.device or profile.get('device', 'pico'))
        if not model:
            raise ValueError('配置 JSON 中无法识别头显型号')
        return model
    if args.device:
        return device_family(args.device)
    return 'web' if all(getattr(args, key) is None for key in vars(args)
                        if key not in ('serial', 'check')) else 'pico'


if __name__ == '__main__':
    try:
        print(bootstrap_route(sys.argv[1:]))
    except (ValueError, OSError) as exc:
        sys.exit(f'配置错误：{exc}')
