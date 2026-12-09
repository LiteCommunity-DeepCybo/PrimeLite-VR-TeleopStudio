"""Terminal entry point for the GUI's Lite CAN and calibration sessions."""

import select
import signal
import sys
import threading

from vr_arguments import hardware_arguments
from vr_can import bind_can_ports, list_can_ports
from vr_paths import ROOT
from vr_profile import SessionOptions
from vr_robot_tools import CalibrationSession, CanSession, ScanSession
from vr_session import SetupError


def main(argv=None):
    args = hardware_arguments(argv)
    if args.action == 'ports':
        for port in list_can_ports():
            print(port['name'], port['serial'] or '（无 USB 序列号）', sep='\t')
        return 0
    if args.action == 'bind':
        print(bind_can_ports(args.hardware_config, args.left, args.right, args.output))
        return 0

    options = SessionOptions(mode='hardware', hardware_config=str(args.hardware_config),
                             robot_mode=args.robot_mode,
                             calibration_file=str(getattr(args, 'output', '')),
                             calibration_method=getattr(args, 'method', 'ii_pose'))
    prompt = threading.Event()

    def display(kind, text):
        if kind == 'calibration_prompt':
            if text not in ('waiting', 'closed'):
                prompt.set()
        elif kind in ('stage', 'error', 'done', 'scan_result', 'console'):
            print(text, end='' if kind == 'console' else '\n', flush=True)

    session_type = {'can-up': CanSession, 'scan': ScanSession, 'calibrate': CalibrationSession}
    session = session_type[args.action](root=ROOT, emit=display)
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda value, _frame: session.stop(f'终端信号 {value}'))
    if args.action != 'calibrate':
        return 0 if session.run(options) else 1

    # Keep signals and terminal input on the main thread. Never wait for
    # operator input after the controller or calibration process has failed.
    result = []
    worker = threading.Thread(target=lambda: result.append(
        session.run(options, joint_group=args.joint_group)))
    worker.start()
    try:
        while worker.is_alive():
            if not prompt.wait(.1) or not select.select([sys.stdin], [], [], .1)[0]:
                continue
            line = sys.stdin.readline()
            if not line:
                prompt.clear()
                session.stop('终端标定输入已关闭')
            else:
                prompt.clear()
                if not session.control(line.rstrip('\n')):
                    print('请输入当前提示的选项。', flush=True)
                    prompt.set()
    finally:
        if worker.is_alive():
            session.stop('终端标定输入已结束')
        worker.join()
    return 0 if result and result[0] else 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, SetupError) as exc:
        sys.exit(str(exc))
