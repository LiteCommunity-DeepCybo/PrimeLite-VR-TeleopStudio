"""Exercise the loopback web console over a real HTTP server."""

import http.client
import json
from pathlib import Path
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
from unittest.mock import Mock, patch

import vr_web_server as web
from vr_web_console import WebConsole


TOKEN = 'test-web-console-token-' + 'x' * 24


class ServerTest(unittest.TestCase):
    """Serve one console on an ephemeral loopback port and clean it up."""

    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.console = self.make_console()
        self.server = web.create_server(console=self.console, token=TOKEN, port=0)
        self.port = self.server.server_port
        self.thread = threading.Thread(target=self.server.serve_forever,
                                       kwargs={'poll_interval': 0.02}, daemon=True)
        self.thread.start()
        self.addCleanup(self.shutdown)

    def make_console(self):
        return WebConsole(root=self.root, start_threads=False)

    def shutdown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(2.0)

    def request(self, path, method='GET', payload=None, raw=None, headers=None,
                authorized=True):
        body = raw
        if payload is not None:
            body = json.dumps(payload).encode('utf-8')
        request_headers = dict(headers or {})
        if authorized:
            request_headers.setdefault('X-VR-Console-Token', TOKEN)
        if body is not None:
            request_headers.setdefault('Content-Type', 'application/json')
        request = urllib.request.Request(
            f'http://127.0.0.1:{self.port}{path}', data=body,
            headers=request_headers, method=method)
        try:
            with urllib.request.urlopen(request, timeout=5.0) as response:
                return response.status, dict(response.headers), response.read()
        except urllib.error.HTTPError as error:
            return error.code, dict(error.headers), error.read()

    def call(self, path, method='GET', payload=None, **kwargs):
        status, headers, body = self.request(path, method, payload, **kwargs)
        return status, headers, json.loads(body.decode('utf-8'))

    def raw_get(self, path, headers=None):
        connection = http.client.HTTPConnection('127.0.0.1', self.port, timeout=5.0)
        request_headers = {'Connection': 'close'}
        request_headers.update(headers or {})
        try:
            connection.request('GET', path, headers=request_headers)
            response = connection.getresponse()
            return response.status, response.read()
        finally:
            connection.close()


class AuthTest(ServerTest):
    def test_missing_and_wrong_tokens_are_rejected(self):
        status, _, body = self.request('/api/status', authorized=False)
        self.assertEqual(status, 401)
        self.assertEqual(json.loads(body),
                         {'ok': False, 'error': '未授权：缺少或错误的控制台 token'})
        status, _, _ = self.request('/api/status',
                                    headers={'X-VR-Console-Token': 'wrong'})
        self.assertEqual(status, 401)
        status, _, _ = self.request('/api/health', authorized=False,
                                    headers={'Authorization': 'Bearer ' + TOKEN})
        self.assertEqual(status, 200)
        status, _, _ = self.request('/api/health', authorized=False,
                                    headers={'Authorization': 'Bearer wrong'})
        self.assertEqual(status, 401)
        status, _, _ = self.request('/api/health')
        self.assertEqual(status, 200)

    def test_foreign_host_header_is_forbidden(self):
        status, _, body = self.request('/api/health', headers={'Host': 'evil.example'})
        self.assertEqual(status, 403)
        payload = json.loads(body)
        self.assertFalse(payload['ok'])
        self.assertIn('本机', payload['error'])
        status, _ = self.raw_get('/', headers={'Host': 'evil.example'})
        self.assertEqual(status, 403)


class StatusApiTest(ServerTest):
    def test_constants_carry_parameter_fields_and_prompts(self):
        status, _, payload = self.call('/api/constants')
        self.assertEqual(status, 200)
        self.assertEqual(payload['product']['version'], 'v2.2.0')
        self.assertEqual(len(payload['parameter_fields']), 41)
        self.assertEqual(payload['fields'], payload['parameter_fields'])
        self.assertEqual(len(payload['groups']), 5)
        self.assertEqual({item['key'] for item in payload['modes']},
                         {'simulation', 'hardware'})
        self.assertEqual(set(payload['prompts']),
                         {'pose_ready', 'waiting', 'gripper_sampling', 'sampling',
                          'menu', 'can_ids'})
        self.assertEqual(set(payload['parameter_fields'][0]),
                         {'key', 'label', 'default', 'minimum', 'maximum', 'unit',
                          'group'})

    def test_status_snapshot_structure(self):
        self.assertEqual(self.console.port, self.port)
        status, _, payload = self.call('/api/status')
        self.assertEqual(status, 200)
        self.assertTrue(payload['ok'])
        for key in ('options', 'headset', 'session', 'calibration', 'scan', 'can',
                    'parameters', 'capabilities', 'cursor', 'events', 'log'):
            self.assertIn(key, payload)
        self.assertEqual(set(payload['cursor']), {'events', 'log'})
        self.assertIn('start_label', payload['session'])
        self.assertIn('viewer', payload['session'])
        self.assertEqual(len(payload['parameters']['values']), 41)
        controls = payload['capabilities']['calibration_controls']
        self.assertEqual(set(controls), {
            'pose_ready', 'sampling', 'gripper_sampling', 'menu', 'can_ids',
            'input', 'start'})
        self.assertIn('calibrate', payload['capabilities'])
        self.assertIn('calibrate_arms', payload['capabilities'])
        self.assertNotIn('calibrate_grippers', payload['capabilities'])
        self.assertIn('start_session', payload['capabilities'])
        self.assertNotIn('start_simulation', payload['capabilities'])
        calibration = payload['calibration']
        self.assertEqual(calibration['prompt'], 'closed')
        self.assertEqual(calibration['prompt_text'], '未在标定')
        self.assertEqual(calibration['method'], 'full')
        self.assertEqual(calibration['method_key'], 'range')
        self.assertEqual(calibration['status'], 'idle')
        self.assertIsNone(calibration['progress'])
        self.assertIsNone(calibration['result'])
        self.assertEqual(calibration['gripper_mode'], None)
        self.assertEqual(calibration['prompt_choices'], [])
        self.assertFalse(calibration['cancel_requested'])
        self.assertEqual(set(calibration['labels']),
                         {'start', 'start_label', 'pose_ready', 'sampling',
                          'gripper_sampling'})
        scan = payload['scan']
        self.assertEqual(scan['report_state'], 'none')
        self.assertFalse(scan['attempted'])
        self.assertIsNone(scan['report_url'])
        self.assertEqual(scan['buses'], [])
        self.assertEqual(scan['expected_total'], 16)
        self.assertIn('binding_ready', scan)
        self.assertIn('binding_message', scan)
        self.assertIn('calibration_message', scan)
        classes = payload['constants'] if 'constants' in payload else None
        self.assertIsNone(classes)
        self.assertIsInstance(payload['events'], list)
        self.assertEqual(payload['log']['chunk'], '')
        self.assertEqual(payload['log']['offset'], 0)

    def test_status_cursor_query_is_incremental(self):
        _, _, first = self.call('/api/status')
        events_cursor = first['cursor']['events']
        log_cursor = first['cursor']['log']
        self.console._log('新增日志\n')
        self.console._record_event('新增事件')
        status, _, second = self.call(
            f'/api/status?events_after={events_cursor}&log_after={log_cursor}')
        self.assertEqual(status, 200)
        self.assertEqual(second['log']['chunk'], '新增日志\n')
        self.assertEqual([event['text'] for event in second['events']], ['新增事件'])
        status, _, payload = self.call('/api/status?events_after=nope')
        self.assertEqual(status, 400)
        self.assertIn('events_after', payload['error'])

    def test_health_reports_activity(self):
        status, _, payload = self.call('/api/health')
        self.assertEqual(status, 200)
        self.assertTrue(payload['ok'])
        self.assertFalse(payload['active'])
        self.assertEqual(payload['task'], '')
        self.assertFalse(payload['motion_ready'])
        self.assertIn('mode', payload)


class CommandApiTest(ServerTest):
    def test_options_update_and_validation(self):
        status, _, payload = self.call(
            '/api/options', 'POST', {'mode': 'simulation', 'robot_mode': 'arms'})
        self.assertEqual(status, 200)
        self.assertTrue(payload['ok'])
        _, _, snapshot = self.call('/api/status')
        self.assertEqual(snapshot['options']['robot_mode'], 'arms')
        status, _, payload = self.call('/api/options', 'POST', {'mode': 'preview'})
        self.assertEqual(status, 400)
        self.assertFalse(payload['ok'])
        self.assertIn('未知运行模式', payload['error'])

    def test_session_control_without_a_session_is_a_conflict(self):
        status, _, payload = self.call(
            '/api/session/control', 'POST', {'action': 'pause'})
        self.assertEqual(status, 409)
        self.assertFalse(payload['ok'])
        status, _, payload = self.call('/api/session/control', 'POST', {})
        self.assertEqual(status, 400)
        self.assertIn('action', payload['error'])

    def test_session_stop_without_a_session_is_ok(self):
        status, _, payload = self.call(
            '/api/session/stop', 'POST', {'reason': '测试停止'})
        self.assertEqual(status, 200)
        self.assertEqual(payload, {'ok': True})


class MockConsoleTest(ServerTest):
    def make_console(self):
        console = Mock()
        for attribute in ('save_parameters', 'defaults', 'fast_simulation',
                          'match_hardware_follow', 'choose_path', 'set_options'):
            getattr(console, attribute).return_value = True
        return console

    def test_parameter_actions_call_console_methods(self):
        actions = (
            ('save', 'save_parameters'),
            ('defaults', 'defaults'),
            ('simulation_defaults', 'fast_simulation'),
            ('match_hardware', 'match_hardware_follow'),
        )
        for action, attribute in actions:
            with self.subTest(action=action):
                status, _, payload = self.call(
                    '/api/parameters/action', 'POST', {'action': action})
                self.assertEqual(status, 200)
                self.assertTrue(payload['ok'])
                getattr(self.console, attribute).assert_called_once()
        status, _, payload = self.call(
            '/api/parameters/action', 'POST', {'action': 'nope'})
        self.assertEqual(status, 400)
        self.assertIn('未知参数动作', payload['error'])

    def test_calibration_start_accepts_method_and_legacy_group(self):
        self.console.start_calibration.return_value = True
        status, _, payload = self.call(
            '/api/calibration/start', 'POST', {'method': 'quick'})
        self.assertEqual(status, 200)
        self.assertTrue(payload['ok'])
        self.console.start_calibration.assert_called_once_with('all', method='quick')
        self.console.start_calibration.reset_mock()
        status, _, payload = self.call(
            '/api/calibration/start', 'POST', {'group': 'grippers'})
        self.assertEqual(status, 200)
        self.console.start_calibration.assert_called_once_with(
            'grippers', method=None)

    def test_file_picker_returns_path_or_cancellation(self):
        chosen = Path('/tmp/hardware.yaml')
        with patch.object(web, 'pick_path', return_value=chosen) as picker:
            status, _, payload = self.call(
                '/api/files/pick', 'POST', {'kind': 'hardware'})
        self.assertEqual(status, 200)
        self.assertEqual(payload, {'ok': True, 'path': str(chosen)})
        picker.assert_called_once_with('hardware')
        self.console.choose_path.assert_called_once_with('hardware', chosen)
        self.console.choose_path.reset_mock()
        with patch.object(web, 'pick_path', return_value=None):
            status, _, payload = self.call(
                '/api/files/pick', 'POST', {'kind': 'profile'})
        self.assertEqual(status, 200)
        self.assertTrue(payload['cancelled'])
        self.assertIsNone(payload['path'])
        self.console.choose_path.assert_not_called()
        status, _, payload = self.call('/api/files/pick', 'POST', {'kind': 'nope'})
        self.assertEqual(status, 400)
        self.assertIn('未知文件类型', payload['error'])


class BodyTest(ServerTest):
    def test_invalid_json_is_a_bad_request(self):
        status, _, body = self.request('/api/options', 'POST', raw=b'{not json')
        self.assertEqual(status, 400)
        self.assertIn('JSON', json.loads(body)['error'])
        status, _, body = self.request('/api/options', 'POST', raw=b'[]')
        self.assertEqual(status, 400)
        self.assertIn('对象', json.loads(body)['error'])

    def test_oversized_body_is_rejected_before_reading_it(self):
        connection = http.client.HTTPConnection('127.0.0.1', self.port, timeout=5.0)
        try:
            connection.putrequest('POST', '/api/session/stop')
            connection.putheader('X-VR-Console-Token', TOKEN)
            connection.putheader('Content-Length', str(web.MAX_BODY + 1))
            connection.putheader('Connection', 'close')
            connection.endheaders()
            response = connection.getresponse()
            self.assertEqual(response.status, 400)
            self.assertIn('过大', json.loads(response.read())['error'])
        finally:
            connection.close()


class StaticTest(ServerTest):
    def setUp(self):
        super().setUp()
        self.ui = self.root / 'ui'
        self.ui.mkdir()
        (self.ui / 'index.html').write_text(
            '<!doctype html><meta name="vr-console-token" content="__VR_TOKEN__">'
            '<link rel="stylesheet" href="/style.css">', encoding='utf-8')
        (self.ui / 'style.css').write_text('body {}', encoding='utf-8')
        (self.ui / 'notes.txt').write_text('plain', encoding='utf-8')
        self.assets = self.root / 'assets'
        self.assets.mkdir()
        (self.assets / 'deepcybo.png').write_bytes(b'\x89PNG\r\n\x1a\nmarker')
        (self.root / 'secret.txt').write_text('TOP SECRET', encoding='utf-8')
        static_patch = patch.multiple(
            web, UI_DIR=self.ui, ASSET_DIR=self.assets)
        static_patch.start()
        self.addCleanup(static_patch.stop)

    def test_index_replaces_the_token_and_serves_typed_assets(self):
        status, headers, body = self.request('/')
        self.assertEqual(status, 200)
        self.assertEqual(headers['Content-Type'], 'text/html; charset=utf-8')
        self.assertEqual(headers['Cache-Control'], 'no-store')
        text = body.decode('utf-8')
        self.assertIn(TOKEN, text)
        self.assertNotIn('__VR_TOKEN__', text)
        status, headers, body = self.request('/style.css')
        self.assertEqual(status, 200)
        self.assertEqual(headers['Content-Type'], 'text/css; charset=utf-8')
        status, headers, body = self.request('/assets/deepcybo.png')
        self.assertEqual(status, 200)
        self.assertEqual(headers['Content-Type'], 'image/png')
        self.assertEqual(body, b'\x89PNG\r\n\x1a\nmarker')

    def test_static_paths_reject_traversal_and_unknown_types(self):
        for path in ('/../secret.txt', '/assets/../secret.txt',
                     '/%2e%2e/secret.txt', '/assets/%2e%2e/secret.txt',
                     '/../index.html', '/assets/..%2fsecret.txt'):
            with self.subTest(path=path):
                status, body = self.raw_get(path)
                self.assertEqual(status, 404)
                self.assertNotIn(b'TOP SECRET', body)
                self.assertNotIn(b'marker', body)
        status, _, _ = self.request('/notes.txt')
        self.assertEqual(status, 404)
        status, _, _ = self.request('/missing.js')
        self.assertEqual(status, 404)


if __name__ == '__main__':
    unittest.main()
