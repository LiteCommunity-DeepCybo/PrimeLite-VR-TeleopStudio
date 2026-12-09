"""Loopback web console for the VR teleop session.

The HTTP process uses only the standard library, binds to ``127.0.0.1`` and
guards every ``/api`` request with a token file, so other local projects can
drive the same session as the browser page. Front-end assets live in
``vr_web_ui/`` and are served without any build step.
"""

import argparse
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os
from pathlib import Path
import secrets
import shutil
import signal
import subprocess
import sys
import threading
import traceback
from urllib.parse import parse_qs, urlsplit
import webbrowser

from vr_web_console import ConsoleBusy, ConsoleClosed, ROOT, WebConsole, VERSION


SCRIPT_DIR = Path(__file__).resolve().parent
UI_DIR = SCRIPT_DIR / 'vr_web_ui'
ASSET_DIR = SCRIPT_DIR.parent / 'assets'
MANUAL_PATH = SCRIPT_DIR.parent / 'README.md'
TOKEN_PATH = ROOT / 'lite_config/web_token'
DEFAULT_PORT = 8766
MAX_BODY = 1 << 20
STATIC_TYPES = {
    '.html': 'text/html; charset=utf-8',
    '.css': 'text/css; charset=utf-8',
    '.js': 'text/javascript; charset=utf-8',
    '.json': 'application/json; charset=utf-8',
    '.svg': 'image/svg+xml',
    '.png': 'image/png',
    '.webp': 'image/webp',
    '.ico': 'image/x-icon',
    '.woff2': 'font/woff2',
}
FILE_TITLES = {
    'hardware': '选择硬件配置 YAML',
    'calibration': '选择标定结果 YAML',
    'profile': '导入 ROS GUI 参数档',
    'export': '另存 GUI 参数档',
}
_TK_DIALOG = '''
import sys
import tkinter as tk
from tkinter import filedialog

kind = sys.argv[1]
root = tk.Tk()
root.withdraw()
root.attributes('-topmost', True)
if kind == 'export':
    path = filedialog.asksaveasfilename(
        title='另存 GUI 参数档', defaultextension='.json',
        filetypes=[('JSON', '*.json')])
else:
    types = ([('YAML', '*.yaml *.yml')] if kind in ('hardware', 'calibration')
             else [('JSON', '*.json')])
    path = filedialog.askopenfilename(title='选择文件', filetypes=types)
print(path)
root.destroy()
'''


def load_token(path=TOKEN_PATH):
    """Return the shared control token, creating a private one on first use.

    The token lives in the per-machine ``lite_config`` directory so another
    local project can read it and call the API instead of scraping the page.
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        token = path.read_text('utf-8').strip()
    except FileNotFoundError:
        token = ''
    if len(token) >= 20:
        return token
    token = secrets.token_urlsafe(32)
    descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(descriptor, 'w', encoding='utf-8') as stream:
        stream.write(token + '\n')
    os.chmod(path, 0o600)
    return token


def pick_path(kind):
    """Ask the operator for a file with the desktop's own dialog."""
    if kind not in FILE_TITLES:
        raise ValueError(f'未知文件类型：{kind}')
    title = FILE_TITLES[kind]
    zenity = shutil.which('zenity')
    if zenity:
        argv = [zenity, '--file-selection', f'--title={title}']
        if kind == 'export':
            argv += ['--save', '--confirm-overwrite',
                     f'--filename={Path.home() / "vr_gui.json"}',
                     '--file-filter=JSON | *.json']
        else:
            filters = ('YAML | *.yaml *.yml' if kind in ('hardware', 'calibration')
                       else 'JSON | *.json')
            argv.append(f'--file-filter={filters}')
        result = subprocess.run(argv, stdin=subprocess.DEVNULL, capture_output=True,
                                text=True, timeout=300)
        if result.returncode:
            if result.returncode == 1 and not result.stdout.strip():
                return None
            raise RuntimeError('桌面文件选择框未能打开，请检查图形会话与桌面环境。')
        value = result.stdout.strip()
        return Path(value) if value else None
    result = subprocess.run([sys.executable, '-c', _TK_DIALOG, kind],
                            stdin=subprocess.DEVNULL, capture_output=True,
                            text=True, timeout=300)
    if result.returncode:
        raise RuntimeError('桌面文件选择框未能打开，请检查图形会话与桌面环境。')
    value = result.stdout.strip()
    return Path(value) if value else None


class ConsoleHandler(BaseHTTPRequestHandler):
    server_version = 'VRLiteWebConsole/' + VERSION.lstrip('v')
    protocol_version = 'HTTP/1.1'

    # ---------------------------------------------------------------- replies
    def log_message(self, fmt, *args):
        """Keep successful polling quiet; the launcher terminal stays readable."""
        return

    def _send(self, status, body, content_type, extra=None):
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        for name, value in (extra or {}).items():
            self.send_header(name, value)
        self.end_headers()
        if body:
            self.wfile.write(body)

    def _json(self, status, payload):
        body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        self._send(status, body, 'application/json; charset=utf-8',
                   {'Cache-Control': 'no-store'})

    def _error(self, status, message):
        self._json(status, {'ok': False, 'error': message})

    # ---------------------------------------------------------------- guards
    def _host_allowed(self):
        host = (self.headers.get('Host') or '').strip().lower()
        port = self.server.server_port
        allowed = {f'127.0.0.1:{port}', f'localhost:{port}', f'[::1]:{port}'}
        return host in allowed

    def _authorized(self):
        token = self.headers.get('X-VR-Console-Token', '')
        if not token:
            authorization = self.headers.get('Authorization', '')
            if authorization.startswith('Bearer '):
                token = authorization[len('Bearer '):].strip()
        return bool(token) and secrets.compare_digest(token, self.server.token)

    def _body(self):
        try:
            length = int(self.headers.get('Content-Length') or 0)
        except ValueError as exc:
            raise ValueError('Content-Length 无效') from exc
        if length < 0 or length > MAX_BODY:
            raise ValueError('请求体过大')
        raw = self.rfile.read(length) if length else b''
        if not raw.strip():
            return {}
        try:
            payload = json.loads(raw.decode('utf-8'))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise ValueError('请求体不是合法 JSON') from exc
        if not isinstance(payload, dict):
            raise ValueError('请求体必须是 JSON 对象')
        return payload

    # ----------------------------------------------------------------- static
    def _file(self, target, *, inject_token=False):
        suffix = target.suffix.lower()
        if suffix not in STATIC_TYPES:
            return self._error(404, '资源类型不支持')
        try:
            content = target.read_bytes()
        except OSError:
            return self._error(404, '资源不存在')
        if inject_token:
            content = content.replace(b'__VR_TOKEN__', self.server.token.encode())
        self._send(200, content, STATIC_TYPES[suffix], {'Cache-Control': 'no-store'})

    def _ui_file(self, name):
        if not name or '/' in name or '\\' in name or name.startswith('.'):
            return self._error(404, '资源不存在')
        target = (UI_DIR / name).resolve()
        if not target.is_relative_to(UI_DIR.resolve()) or not target.is_file():
            return self._error(404, '资源不存在')
        return self._file(target, inject_token=target.name == 'index.html')

    def _asset(self, name):
        if not name or '/' in name or '\\' in name or name.startswith('.'):
            return self._error(404, '资源不存在')
        target = (ASSET_DIR / name).resolve()
        if not target.is_relative_to(ASSET_DIR.resolve()) or not target.is_file():
            return self._error(404, '资源不存在')
        return self._file(target)

    def _manual(self):
        try:
            content = MANUAL_PATH.read_text('utf-8')
        except OSError as exc:
            return self._error(404, f'操作手册读取失败：{exc}')
        self._send(200, content.encode('utf-8'), 'text/plain; charset=utf-8',
                   {'Cache-Control': 'no-store'})

    # -------------------------------------------------------------------- GET
    def do_GET(self):
        if not self._host_allowed():
            return self._error(403, '只允许本机访问')
        path = urlsplit(self.path).path
        if path in ('/', '/index.html'):
            return self._ui_file('index.html')
        if path == '/favicon.ico':
            return self._send(204, b'', 'image/x-icon')
        if path.startswith('/assets/'):
            return self._asset(path[len('/assets/'):])
        if path in ('/manual', '/manual/'):
            return self._manual()
        if path.startswith('/api/'):
            if not self._authorized():
                return self._error(401, '未授权：缺少或错误的控制台 token')
            try:
                if path == '/api/constants':
                    return self._json(200, self.server.console.constants())
                if path == '/api/status':
                    return self._json(200, self._status())
                if path == '/api/health':
                    return self._json(200, self.server.console.health())
                if path == '/api/manual':
                    return self._manual()
            except (ConsoleBusy, ConsoleClosed) as exc:
                return self._error(409, str(exc))
            except ValueError as exc:
                return self._error(400, str(exc))
            except Exception as exc:  # noqa: BLE001 - reported to the operator
                traceback.print_exc()
                return self._error(500, f'内部错误：{exc}')
            return self._error(404, '未知接口')
        return self._ui_file(path.lstrip('/'))

    def _status(self):
        query = parse_qs(urlsplit(self.path).query)

        def cursor(name):
            values = query.get(name)
            if not values or not values[0].strip():
                return None
            try:
                return int(values[0])
            except ValueError as exc:
                raise ValueError(f'{name} 必须是整数') from exc

        return self.server.console.snapshot(cursor('events_after'), cursor('log_after'))

    # ------------------------------------------------------------------- POST
    def do_POST(self):
        if not self._host_allowed():
            return self._error(403, '只允许本机访问')
        path = urlsplit(self.path).path
        if not path.startswith('/api/'):
            return self._error(404, '未知接口')
        if not self._authorized():
            return self._error(401, '未授权：缺少或错误的控制台 token')
        try:
            payload = self._body()
            result = self._dispatch(path, payload)
        except ConsoleBusy as exc:
            return self._error(409, str(exc))
        except ConsoleClosed as exc:
            return self._error(503, str(exc))
        except ValueError as exc:
            return self._error(400, str(exc))
        except Exception as exc:  # noqa: BLE001 - keep the console alive
            traceback.print_exc()
            return self._error(500, f'内部错误：{exc}')
        if result is None:
            result = {}
        result.setdefault('ok', True)
        return self._json(200, result)

    def _dispatch(self, path, payload):
        console = self.server.console
        if path == '/api/options':
            return {'ok': console.set_options(payload)}
        if path == '/api/headset/connect':
            console.connect_headset()
            return {'ok': True}
        if path == '/api/headset/disconnect':
            return {'ok': console.disconnect_headset(
                str(payload.get('reason') or '网页控制台断开头显'))}
        if path == '/api/devices/scan':
            return console.scan_devices()
        if path == '/api/session/start':
            return {'ok': console.start()}
        if path == '/api/session/control':
            action = str(payload.get('action') or '').strip()
            if not action:
                raise ValueError('缺少 action')
            return {'ok': console.control(action)}
        if path == '/api/session/stop':
            console.stop(str(payload.get('reason') or '网页控制台停止全部'))
            return {'ok': True}
        if path == '/api/session/rviz':
            return {'ok': console.show_rviz()}
        if path == '/api/calibration/start':
            # New contract: {method: "full"|"quick"}; legacy {group} still works.
            method = payload.get('method')
            group = str(payload.get('group') or 'all')
            return {'ok': console.start_calibration(group, method=method)}
        if path == '/api/calibration/input':
            return {'ok': console.send_calibration(str(payload.get('text') or ''))}
        if path == '/api/can/ports':
            return console.refresh_ports()
        if path == '/api/can/bind':
            left = str(payload.get('left') or '').strip()
            right = str(payload.get('right') or '').strip()
            if not left or not right:
                raise ValueError('请选择左右 CAN 端口')
            return console.bind_ports(left, right)
        if path == '/api/can/up':
            return {'ok': console.start_can()}
        if path == '/api/motors/scan':
            return {'ok': console.scan_motors()}
        if path == '/api/parameters/action':
            action = str(payload.get('action') or '').strip()
            actions = {
                'save': console.save_parameters,
                'defaults': console.defaults,
                'simulation_defaults': console.fast_simulation,
                'match_hardware': console.match_hardware_follow,
            }
            if action not in actions:
                raise ValueError(f'未知参数动作：{action}')
            return {'ok': actions[action]()}
        if path == '/api/profile':
            action = str(payload.get('action') or '').strip()
            raw_path = payload.get('path')
            if action == 'load':
                if not raw_path:
                    raise ValueError('缺少参数档路径')
                return {'ok': console.import_profile(Path(str(raw_path)))}
            if action == 'export':
                if not raw_path:
                    raise ValueError('缺少参数档路径')
                return {'ok': console.export_profile(Path(str(raw_path)))}
            if action == 'save':
                return {'ok': console.save_parameters()}
            raise ValueError(f'未知参数档动作：{action}')
        if path == '/api/files/pick':
            kind = str(payload.get('kind') or '').strip()
            if kind not in FILE_TITLES:
                raise ValueError(f'未知文件类型：{kind}')
            chosen = pick_path(kind)
            if chosen is None:
                return {'ok': True, 'path': None, 'cancelled': True}
            return {'ok': console.choose_path(kind, chosen), 'path': str(chosen)}
        raise ValueError('未知接口')


class ConsoleServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, console, token):
        self.console = console
        self.token = token
        super().__init__(address, ConsoleHandler)


def create_server(console=None, token=None, port=0):
    """Build a bound server for tests or the launcher; port 0 picks a free one."""
    console = console if console is not None else WebConsole()
    token = token or load_token()
    server = ConsoleServer(('127.0.0.1', port), console, token)
    console.set_port(server.server_port)
    return server


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog='./start_vr.sh web', description='VR 网页控制台（仅本机，浏览器访问）。')
    parser.add_argument('--port', type=int, default=DEFAULT_PORT,
                        help=f'监听端口，默认 {DEFAULT_PORT}')
    parser.add_argument('--no-browser', action='store_true', help='不自动打开浏览器')
    args = parser.parse_args(list(argv) if argv is not None else None)
    if not (UI_DIR / 'index.html').is_file():
        print(f'网页资源缺失：{UI_DIR / "index.html"}', file=sys.stderr)
        return 2
    token = load_token()
    console = WebConsole()
    try:
        server = ConsoleServer(('127.0.0.1', args.port), console, token)
    except OSError as exc:
        console.close('网页控制台端口不可用')
        console.join()
        print(f'网页控制台端口不可用：{args.port}（{exc}）。'
              f'可用 ./start_vr.sh web --port {args.port + 1} 改端口。', file=sys.stderr)
        return 2
    console.set_port(server.server_port)
    url = f'http://127.0.0.1:{server.server_port}/'
    print(f'VR 网页控制台：{url}')
    print(f'本机 API：{url}api/status（token 文件 {TOKEN_PATH}，'
          '请求头 X-VR-Console-Token）')

    def stop(signum, frame):
        console.close(f'收到退出信号 {signal.Signals(signum).name}')
        threading.Thread(target=server.shutdown, daemon=True).start()

    previous = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    if not args.no_browser:
        threading.Timer(0.3, webbrowser.open, args=(url,)).start()
    try:
        server.serve_forever(poll_interval=0.2)
    finally:
        console.close('网页服务退出')
        console.wait_closed(10.0)
        console.join()
        server.server_close()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
