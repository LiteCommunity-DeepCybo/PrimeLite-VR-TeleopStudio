"""Exercise the hardware page with real Tk geometry on a private X display."""

from _tkinter import DONT_WAIT
import select
import shutil
import subprocess
import time
import tkinter as tk
from unittest.mock import Mock

import pytest

import vr_gui

# Capture the checkout assets before any test patches vr_gui.ROOT.
PROJECT_ROOT = vr_gui.ROOT


@pytest.fixture(scope='module')
def display():
    if not shutil.which('Xvfb'):
        pytest.skip('Xvfb is required for the isolated Tk layout test')
    with subprocess.Popen(
        ['Xvfb', '-displayfd', '1', '-screen', '0', '1600x1000x24', '-dpi', '96', '-nolisten', 'tcp'],
        stdout=subprocess.PIPE, text=True,
    ) as server:
        try:
            assert select.select([server.stdout], [], [], 5)[0], 'Xvfb did not start'
            number = server.stdout.readline().strip()
            assert number.isdecimal(), 'Xvfb did not allocate a display'
            yield f':{number}'
        finally:
            server.terminate()


@pytest.fixture(scope='module')
def display_hidpi_short():
    if not shutil.which('Xvfb'):
        pytest.skip('Xvfb is required for the isolated Tk layout test')
    with subprocess.Popen(
        ['Xvfb', '-displayfd', '1', '-screen', '0', '1600x1000x24', '-dpi', '192',
         '-nolisten', 'tcp'],
        stdout=subprocess.PIPE, text=True,
    ) as server:
        try:
            assert select.select([server.stdout], [], [], 5)[0], 'Xvfb did not start'
            number = server.stdout.readline().strip()
            assert number.isdecimal(), 'Xvfb did not allocate a display'
            yield f':{number}'
        finally:
            server.terminate()


@pytest.fixture(scope='module')
def display_hidpi():
    """A 4K-sized root at 200% desktop scaling."""
    if not shutil.which('Xvfb'):
        pytest.skip('Xvfb is required for the isolated Tk layout test')
    with subprocess.Popen(
        ['Xvfb', '-displayfd', '1', '-screen', '0', '3200x2000x24', '-dpi', '192',
         '-nolisten', 'tcp'],
        stdout=subprocess.PIPE, text=True,
    ) as server:
        try:
            assert select.select([server.stdout], [], [], 5)[0], 'Xvfb did not start'
            number = server.stdout.readline().strip()
            assert number.isdecimal(), 'Xvfb did not allocate a display'
            yield f':{number}'
        finally:
            server.terminate()


def settle(root):
    deadline = time.monotonic() + 4
    while root.tk.dooneevent(DONT_WAIT):
        assert time.monotonic() < deadline, 'window layout did not settle'


def assert_fully_visible(root, widget):
    label = str(widget.cget('text')) if 'text' in widget.keys() else str(widget)
    assert widget.winfo_ismapped(), f'{label} is hidden'
    x, y = widget.winfo_rootx(), widget.winfo_rooty()
    w, h = widget.winfo_width(), widget.winfo_height()
    assert min(w, h) > 4, f'{label} collapsed to {w}×{h}'
    if 'text' in widget.keys():
        assert w >= widget.winfo_reqwidth(), f'{label} has insufficient space for its text'
    # Corners catch controls clipped by a parent or covered by a sticky bar.
    for dx, dy in ((1, 1), (w - 2, 1), (1, h - 2), (w - 2, h - 2), (w // 2, h // 2)):
        hit = root.winfo_containing(x + dx, y + dy)
        assert hit is widget, f'{label} at ({x + dx}, {y + dy}) is covered by {hit}'


def reveal(root, app, widget):
    """Scroll the access page until widget is inside the visible viewport."""
    canvas = widget
    while canvas is not None and not isinstance(canvas, tk.Canvas):
        canvas = canvas.master
    if canvas is None or not app.device_scrollbar_visible:
        return
    form = app.hero.master
    viewport = canvas.winfo_height()
    content = form.winfo_reqheight()
    if content <= viewport:
        return
    top = widget.winfo_rooty() - form.winfo_rooty()
    fraction = (top - 6) / (content - viewport)
    canvas.yview_moveto(max(0.0, min(1.0, fraction)))
    settle(root)


def build_app(monkeypatch, tmp_path, display, name='tk'):
    """Create a console with the shipped assets and an empty user profile."""
    root_dir = tmp_path / name
    root_dir.mkdir(parents=True)
    asset_root = tmp_path / f'{name}-assets'
    asset_root.mkdir()
    assets = PROJECT_ROOT / 'bar_teleop/bar_teleop_vr/assets'
    local_assets = asset_root / 'bar_teleop/bar_teleop_vr/assets'
    local_assets.parent.mkdir(parents=True)
    local_assets.symlink_to(assets, target_is_directory=True)
    monkeypatch.setenv('DISPLAY', display)
    monkeypatch.setenv('HOME', str(root_dir))
    monkeypatch.delenv('XAUTHORITY', raising=False)
    monkeypatch.setattr(vr_gui, 'ROOT', asset_root)
    monkeypatch.setattr(vr_gui, 'default_hardware_config',
                        lambda: root_dir / 'hardware.yaml')
    monkeypatch.setattr(vr_gui.TeleopGui, '_scan_usb', lambda *args, **kwargs: None)
    root = tk.Tk()
    errors = []
    root.report_callback_exception = lambda kind, value, tb: errors.append(value)
    app = vr_gui.TeleopGui(root)
    return root, app, errors


def hardware_mode(root, app):
    app.mode_buttons['真机遥操（ROS）'].invoke()
    settle(root)


SCAN_BUSES = [
    {'name': 'can0', 'bus': 'can0', 'side': 'left', 'role': '左臂',
     'serial': '3A7F21C4', 'method': '查询电机型号和 ID',
     'expected': [11, 12, 13, 14, 15, 16, 17, 18],
     'found': [11, 12, 13, 14, 15, 16, 17, 18],
     'missing': [], 'extra': [], 'scan_state': 'complete', 'ok': True,
     'scan_error': ''},
    {'name': 'can1', 'bus': 'can1', 'side': 'right', 'role': '右臂',
     'serial': '5B9C0D12', 'method': '查询电机型号和 ID',
     'expected': [21, 22, 23, 24, 25, 26, 27, 28],
     'found': [21, 22, 23, 24, 25, 26, 27],
     'missing': [28], 'extra': [29], 'scan_state': 'complete', 'ok': False,
     'scan_error': ''},
]
SCAN_RESULT = {
    'run': 'scan-20261209-160000-abcd', 'attempted': True, 'hardware_ok': False,
    'expected_total': 16, 'confirmed_total': 15, 'buses': SCAN_BUSES, 'summary': [],
}
CAL_PROGRESS = {
    'stage': 'sample', 'label': '标定采样',
    'detail': '16 路释放反馈已就绪。完整标定需要逐轴轻扫两端，'
              '两个夹爪分别从微张轻合至闭合端。',
    'step': 3, 'total': 5,
}


def inject_scan(root, app):
    app.worker = Mock()
    app.worker.is_alive.return_value = True
    app.task = 'scan'
    app._emit(app.generation, 'scan_result', SCAN_RESULT)
    app.poll()
    settle(root)


def inject_calibration_progress(root, app):
    app.task = 'calibration'
    app.calibration_status = 'running'
    app._emit(app.generation, 'calibration_progress', CAL_PROGRESS)
    app._emit(app.generation, 'calibration_grippers', {
        'mode': 'mixed', 'grippers': [
            {'name': 'left_gripper', 'source': 'reused'},
            {'name': 'right_gripper', 'source': 'captured'}]})
    app.poll()
    settle(root)


def inject_calibration_failure(root, app):
    app._emit(app.generation, 'calibration_result', {
        'ok': False, 'message': '逐轴校验未通过，本次未写入文件',
        'axis': [{'name': 'right_gripper', 'state': 'failed',
                  'detail': '标定 ID/方向与当前电机模型不一致'}],
        'gripper_mode': 'mixed', 'grippers': []})
    app._emit(app.generation, 'error', 'right_gripper 校验失败')
    app._emit(app.generation, 'done', '本次未确认新标定保存。')
    app.poll()
    app.worker.is_alive.return_value = False
    app.poll()
    settle(root)


def test_hardware_actions_fit_without_scrolling(display, tmp_path, monkeypatch):
    root, app, errors = build_app(monkeypatch, tmp_path, display)
    try:
        common = (*app.mode_buttons.values(), app.serial_combo, app.usb_refresh, app.connect_button,
                  app.can_button, app.scan_motors_button, app.calibration_method_combo,
                  app.calibrate_button, app.start_button,
                  *(app.buttons[key] for key in ('show_rviz', 'start', 'damp', 'stop')))
        menu = ('all', 'arms', 'grippers', 'ids', 'retry', 'discard')
        for width, height in ((1440, 900), (800, 480), (720, 480), (600, 400)):
            root.geometry(f'{width}x{height}+0+0')
            settle(root)
            assert (root.winfo_width(), root.winfo_height()) == (width, height)
            if width == 600:
                app.connection.set('Wi-Fi')
            hardware_mode(root, app)
            settle(root)
            assert app.device_scrolls
            if width == 600:
                # The minimum window scrolls instead of clipping the lower cards.
                assert app.device_scrollbar_visible
            else:
                assert not app.device_scrollbar_visible
            # The read-only scan pane collapses on the shortest windows; the
            # 800×480 and 720×480 layouts still fit its one-line/compact form.
            if width == 600:
                assert not app.scan_section.winfo_ismapped()
            else:
                assert app.scan_section.winfo_ismapped()
            for phase, extra in (
                # The default full-sweep method shows the sampling confirmation;
                # all phase buttons share one grid cell.
                ('closed', [app.calibration_buttons['sampling']]),
                ('menu', [app.calibration_buttons[k] for k in menu]),
                ('can_ids', [app.calibration_entry, app.calibration_send]),
            ):
                if phase != 'closed':
                    app.worker = Mock()
                    app.task = 'calibration'
                    app._emit(app.generation, 'calibration_prompt', phase)
                    app.poll()
                settle(root)
                for widget in (*common, *extra):
                    reveal(root, app, widget)
                    assert_fully_visible(root, widget)
            app.worker = None
            app.task, app.prompt = '', 'closed'
            app._refresh_controls()
            app.mode_buttons['RViz 仿真（不连接机器人）'].invoke()
            settle(root)
            assert app.device_scrolls and app.simulation_controls.winfo_ismapped()
        assert not errors
    finally:
        root.destroy()


def test_scan_and_calibration_details_visible_at_100_percent(display, tmp_path, monkeypatch):
    for geometry, scan_mode in (('1440x900', 'full'), ('1280x800', 'compact'),
                                ('1152x768', 'compact')):
        root, app, errors = build_app(
            monkeypatch, tmp_path, display, name=geometry.replace('x', '-'))
        try:
            root.geometry(f'{geometry}+0+0')
            settle(root)
            hardware_mode(root, app)
            assert app._scan_display_mode == scan_mode
            inject_scan(root, app)
            assert_fully_visible(root, app.scan_text)
            report = app.scan_text.get('1.0', 'end')
            assert '预期回包 15 / 16' in report
            for token in ('左臂 can0', '右臂 can1', '通过', 'ID 不匹配'):
                assert token in report
            if scan_mode == 'full':
                assert '电机扫描结果' in report
                for token in ('已发现', '缺失 28', '多余 29', '预期 CAN ID'):
                    assert token in report
            else:
                assert '预期 CAN ID' not in report and '已发现' not in report
                assert '缺失 28' in report
            inject_calibration_progress(root, app)
            for widget in (app.calibration_stage_label, app.calibration_progress_bar,
                           app.calibration_detail_label, app.calibration_gripper_label):
                assert_fully_visible(root, widget)
            assert app.calibration_stage_text.get() == '阶段 3/5 · 标定采样'
            assert app.calibration_progress_bar['value'] == 3
            assert '闭合端' in app.calibration_gripper_text.get()
            inject_calibration_failure(root, app)
            assert not app.calibration_stage_frame.winfo_ismapped()
            assert not app.calibration_progress_bar.winfo_ismapped()
            assert_fully_visible(root, app.calibration_outcome_label)
            outcome = app.calibration_outcome_text.get().replace('\n', '')
            assert '标定未通过' in outcome and 'right_gripper' in outcome
            assert app.calibration_outcome_label.cget('style') == 'OutcomeFault.TLabel'
            assert not errors
        finally:
            root.destroy()


def test_scan_and_calibration_details_visible_at_200_percent(
        display_hidpi, tmp_path, monkeypatch):
    root, app, errors = build_app(monkeypatch, tmp_path, display_hidpi, name='hidpi')
    try:
        settle(root)
        assert app.ui_scale > 1.9, f'expected 200% scaling, got {app.ui_scale}'
        assert (app.hero_photo.width(), app.hero_photo.height()) == (450, 300)
        root.geometry('3200x2000+0+0')
        settle(root)
        hardware_mode(root, app)
        for button in app.mode_buttons.values():
            logical_height = button.winfo_height() / app.ui_scale
            assert 40 <= logical_height <= 52, logical_height
        assert app._scan_display_mode == 'full'
        inject_scan(root, app)
        assert_fully_visible(root, app.scan_text)
        report = app.scan_text.get('1.0', 'end')
        assert '预期 CAN ID 11 12 13 14 15 16 17 18' in report
        inject_calibration_progress(root, app)
        for widget in (app.calibration_stage_label, app.calibration_progress_bar,
                       app.calibration_detail_label, app.calibration_gripper_label):
            assert_fully_visible(root, widget)
        inject_calibration_failure(root, app)
        assert_fully_visible(root, app.calibration_outcome_label)
        assert not app.calibration_stage_frame.winfo_ismapped()
        assert not app.calibration_progress_bar.winfo_ismapped()
        assert not errors
    finally:
        root.destroy()


def test_compact_summary_on_hidpi_short_screen(
        display_hidpi_short, tmp_path, monkeypatch):
    # 200% on a 1600x1000 screen gives a short logical page: the scan pane keeps
    # a one-line-per-CAN summary and the stage line stays visible without its bar.
    root, app, errors = build_app(monkeypatch, tmp_path, display_hidpi_short,
                                  name='short-hidpi')
    try:
        settle(root)
        hardware_mode(root, app)
        assert app._scan_display_mode == 'compact'
        inject_scan(root, app)
        assert app.scan_section.winfo_ismapped()
        assert_fully_visible(root, app.scan_text)
        compact = app.scan_text.get('1.0', 'end')
        assert '预期回包 15 / 16' in compact
        assert '左臂 can0' in compact and '右臂 can1' in compact
        assert '预期 CAN ID' not in compact
        inject_calibration_progress(root, app)
        assert app.calibration_stage_frame.winfo_ismapped()
        assert not app.calibration_progress_bar.winfo_ismapped()
        assert_fully_visible(root, app.calibration_stage_label)
        for widget in (app.start_button, app.buttons['stop'],
                       app.scan_motors_button, app.calibrate_button):
            assert_fully_visible(root, widget)
        assert not errors
    finally:
        root.destroy()


def test_run_mode_row_is_standalone_and_enlarged(display, tmp_path, monkeypatch):
    root, app, errors = build_app(monkeypatch, tmp_path, display, name='mode-row')
    try:
        root.geometry('1440x900+0+0')
        settle(root)
        assert app.mode_panel.winfo_ismapped()
        assert app.mode_title.winfo_ismapped()
        assert app.mode_card.master is app.mode_panel
        assert app.mode_panel.master is app.hero.master
        assert app.mode_card not in app.step_headings['device'].winfo_children()
        simulation = app.mode_buttons['RViz 仿真（不连接机器人）']
        hardware = app.mode_buttons['真机遥操（ROS）']
        for button in (simulation, hardware):
            assert_fully_visible(root, button)
            logical_height = button.winfo_height() / app.ui_scale
            assert 40 <= logical_height <= 52, logical_height
        assert abs(simulation.winfo_width() - hardware.winfo_width()) <= 2
        assert simulation.cget('style') == 'Mode.Selected.TButton'
        assert hardware.cget('style') == 'Mode.TButton'
        hardware_mode(root, app)
        settle(root)
        assert not app.hero.winfo_ismapped()
        assert app.mode_panel.winfo_ismapped() and app.mode_title.winfo_ismapped()
        assert hardware.cget('style') == 'Mode.Selected.TButton'
        assert simulation.cget('style') == 'Mode.TButton'
        assert_fully_visible(root, hardware)
        assert not errors
    finally:
        root.destroy()


def test_hero_uses_high_resolution_art_without_zooming(display, tmp_path, monkeypatch):
    root, app, errors = build_app(monkeypatch, tmp_path, display, name='hero-image')
    try:
        root.geometry('1440x900+0+0')
        settle(root)
        # The 900x600 source is subsampled to about 300x200 physical pixels.
        assert (app.hero_photo.width(), app.hero_photo.height()) == (300, 200)
        assert app.hero_image.winfo_ismapped()
        assert app.hint_label.winfo_ismapped()
        assert app.workflow_title.winfo_ismapped()
        assert not hasattr(app, 'hero_toggle')
        # The compact layout keeps the picture out but never hides the notes.
        root.geometry('960x700+0+0')
        settle(root)
        assert not app.hero_image.winfo_ismapped()
        assert app.hint_label.winfo_ismapped()
        assert not app.workflow_title.winfo_ismapped()
        assert not hasattr(app, '_toggle_hero')
        assert not errors
    finally:
        root.destroy()


def test_access_page_fits_the_960x700_short_screen(display, tmp_path, monkeypatch):
    root, app, errors = build_app(monkeypatch, tmp_path, display, name='short-screen')
    try:
        root.geometry('960x700+0+0')
        settle(root)
        assert app.hint_label.winfo_ismapped()
        assert app.mode_panel.winfo_ismapped()
        hardware_mode(root, app)
        settle(root)
        page = app.pages['设备接入']
        form = app.hero.master
        assert not app.device_scrollbar_visible
        assert form.winfo_reqheight() <= page.winfo_height()
        for widget in (app.mode_buttons['RViz 仿真（不连接机器人）'],
                       app.mode_buttons['真机遥操（ROS）'], app.connect_button,
                       app.start_button, app.buttons['stop']):
            assert_fully_visible(root, widget)
        assert not errors
    finally:
        root.destroy()


def test_global_log_select_all_keeps_read_only(display, tmp_path, monkeypatch):
    root, app, errors = build_app(monkeypatch, tmp_path, display, name='log-select')
    try:
        app._select_page('全局日志')
        settle(root)
        app._log('第一行\n第二行\n第三行\n')
        assert app.log.cget('state') == 'disabled'
        app.log.focus_set()
        app.log.event_generate('<Control-a>')
        root.update()
        ranges = app.log.tag_ranges('sel')
        assert ranges, 'Control-a must select the whole log'
        selected = app.log.get(ranges[0], ranges[-1])
        assert '第一行' in selected and '第三行' in selected
        assert app.log.cget('state') == 'disabled'
        app.log.tag_remove('sel', '1.0', 'end')
        app.log_select_button.invoke()
        root.update()
        assert app.log.tag_ranges('sel')
        assert app.log.cget('state') == 'disabled'
        assert not errors
    finally:
        root.destroy()
