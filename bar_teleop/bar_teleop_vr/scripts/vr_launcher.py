#!/usr/bin/env python3
"""Graphical and terminal entry points for a shared VR session."""

from dataclasses import replace
import select
import signal
import sys
import threading

from vr_arguments import session_arguments
from vr_devices import device_family
from vr_paths import default_hardware_config, ROOT
from vr_profile import load_profile, SessionOptions, validate_options


def terminal(options):
    from vr_session import Session

    motion_ready = threading.Event()
    interactive = sys.stdin is not None and sys.stdin.isatty()
    hardware = options.mode == 'hardware'

    def emit(kind, value):
        if kind == 'motion_ready':
            if value is True:
                if interactive and not motion_ready.is_set():
                    print('真机准备就绪，可输入 START 并回车。', flush=True)
                motion_ready.set()
            else:
                motion_ready.clear()
            return
        if kind == 'rviz_pid':
            return
        print(value, file=sys.stderr if kind == 'error' else sys.stdout, flush=True)

    session = Session(emit=emit)
    ok = False

    def run():
        nonlocal ok
        try:
            ok = session.run(options.device, serial=options.serial, options=options)
        except Exception as exc:
            emit('error', f'会话失败：{exc}')

    def stop(signum, frame):
        session.stop(f'收到退出信号 {signal.Signals(signum).name}')

    commands = 'START、damp、stop' if hardware else 'pause、resume、reset、stop'

    def handle_command(line):
        action = line.strip()
        if action == 'stop':
            session.stop('操作员在终端输入 stop')
        elif hardware and action == 'START':
            if motion_ready.is_set():
                motion_ready.clear()
                session.control('start')
            else:
                emit('status', '真机尚未就绪，请等待准备完成后再输入 START。')
        elif hardware and action == 'damp':
            motion_ready.clear()
            session.control('damp')
        elif not hardware and action in ('pause', 'resume', 'reset'):
            session.control(action)
        elif action:
            emit('status', '可用命令：' + commands)

    if interactive:
        emit('status', '终端操作：输入 ' + commands + ' 并回车，Ctrl-C 结束会话。')
    elif hardware:
        emit('status', '非交互终端将保持真机待机；交互终端可输入 START。')
    previous = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    worker = threading.Thread(target=run, name='vr-session', daemon=False)
    try:
        worker.start()
        while worker.is_alive():
            if not interactive:
                worker.join(timeout=0.1)
                continue
            if select.select([sys.stdin], [], [], 0.1)[0]:
                line = sys.stdin.readline()
                if not line:
                    session.stop('交互终端输入已关闭')
                    interactive = False
                else:
                    handle_command(line)
    finally:
        session.stop('终端主循环退出')
        if worker.is_alive():
            worker.join()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    return 0 if ok else 1


def graphical(serial):
    try:
        from vr_gui import graphical as console
    except ImportError as exc:
        print(f'无法加载遥操 GUI：{exc}\n'
              '可用 sudo apt install python3-tk 安装 Tk。',
              file=sys.stderr)
        return 2
    return console(serial)


def web_graphical(argv):
    """Serve the same session through the loopback web console."""
    try:
        from vr_web_server import main as serve
    except ImportError as exc:
        print(f'无法加载网页控制台：{exc}', file=sys.stderr)
        return 2
    return serve(argv)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] == ['gui']:
        return graphical('')
    if argv[:1] == ['web']:
        return web_graphical(argv[1:])
    if argv[:1] == ['hardware']:
        from vr_hardware import main as hardware
        return hardware(argv[1:])

    args = session_arguments(argv)
    overrides = {key: value for key, value in vars(args).items()
                 if key not in ('profile', 'check') and value is not None}
    if not args.check and args.profile is None and set(overrides) <= {'serial'}:
        return web_graphical([])
    try:
        options = SessionOptions()
        if args.profile is not None:
            path = args.profile.expanduser()
            if not path.is_file():
                raise ValueError(f'找不到指定的配置文件：{path}')
            options = SessionOptions(**load_profile(path))
        options = replace(options, **overrides)
        options = replace(
            options,
            hardware_config=options.hardware_config or str(default_hardware_config()),
            calibration_file=options.calibration_file or str(ROOT / 'lite_config/calibration.yaml'))
        if args.check:
            from check_env import main as check
            family = device_family(options.device) if args.profile or args.device else 'both'
            validate_options(options, ROOT)
            return check(['--device', family, '--headless'])
    except (ValueError, OSError) as exc:
        print(f'配置错误：{exc}', file=sys.stderr)
        return 2
    return terminal(options)


if __name__ == '__main__':
    raise SystemExit(main())
