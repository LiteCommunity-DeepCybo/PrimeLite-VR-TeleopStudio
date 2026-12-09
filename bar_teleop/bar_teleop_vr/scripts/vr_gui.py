"""Unified PICO / Quest operator console; all motion goes through the ROS stack."""

from collections import deque
from dataclasses import asdict
from pathlib import Path
import queue
import signal
import threading
import time
import tkinter as tk
from tkinter import filedialog, font as tkfont, messagebox, ttk
from tkinter.scrolledtext import ScrolledText

from vr_devices import MODEL_LABELS, device_family
from vr_paths import default_hardware_config
from vr_profile import (
    dropped_legacy_gains, load_profile, PARAMETER_FIELDS, save_profile,
    SessionOptions, validate_options,
)
from vr_session import Cancelled, ROOT, Session
from vr_theme import (
    BACKGROUND, BORDER, DIGEST, FAULT_TEXT, INK, MUTED, SCAN_ATTENTION, SCAN_GOOD,
    SURFACE, configure_display_scale, configure_theme,
)


STUDIO_BRAND = '小卓Prime Lite'
STUDIO_ROLE = '具身智能教育机器人操作台'
STUDIO_TITLE = STUDIO_BRAND + STUDIO_ROLE
STUDIO_NAME = 'Prime Lite VR TeleopStudio 小卓VR遥操平台'
VERSION = 'v2.2.0'

MODE_LABELS = {'RViz 仿真（不连接机器人）': 'simulation', '真机遥操（ROS）': 'hardware'}
CONNECTION_LABELS = {'有线 · USB': 'usb', 'Wi-Fi': 'wifi'}


IK_LABELS = {'Lite 微分 IK': 'lite_differential', 'MoveIt / KDL': 'moveit'}


# The internal profile keys stay 'range'/'ii_pose' so old lite_config/vr_gui.json
# files keep working; the operator-facing labels follow the reference station.
CALIBRATION_METHOD_LABELS = {
    '上下极限全行程扫描': 'range',
    '自然下垂姿态快速标定': 'ii_pose',
}
CALIBRATION_NOTES = {
    'range': (
        '完整标定需要逐轴轻扫两端，两个夹爪分别从微张轻合至闭合端。\n'
        '逐关节手动缓慢覆盖两端机械限位，至少达到理论行程的 95%；'
        '不会自动驱动电机扫限位。\n'
        '一次采集自动完成左右双臂与双夹爪共 16 轴，保存前逐轴核对 '
        'ID/方向/行程和两路 CAN 适配器串号，任一项不通过则不写文件。'),
    'ii_pose': (
        '快速标定需要空载双臂自然下垂，双肘伸直，肩部旋转和手腕对齐实体中立标记。\n'
        '夹爪端点复用已通过 ID/方向/行程校验的旧标定；不合格时同场只采闭合端，'
        '全开端按名义 330° 行程推算。\n'
        '一次采集自动完成 16 轴并核对串号；不测量关节行程，'
        '不能把任意松弛姿态当作零位（并非所有 ROS 关节值为 0）。'),
}
PARAMETER_GROUPS = (
    ('仿真响应', '仅影响 RViz 仿真，独立于真机参数。'),
    ('真机跟随', '真机速度、平滑和电机增益。'),
    ('姿态偏好', '调整肩肘自然姿态，不改变手柄按键。'),
    ('分段回零', '仿真与真机独立限速，回零节奏按行程缩放。'),
    ('通用与夹爪', '位置倍率、夹爪速度与 ROS 输出频率。'),
)
# Quick calibration reuses or captures gripper endpoints; the note mirrors the
# reference station wording and is shown above the stage line.
GRIPPER_MODE_NOTES = {
    'reuse': '夹爪端点：沿用本机已通过校验的旧端点（本次不重新采爪）。',
    'capture': '夹爪端点：本次同场采集两个夹爪闭合端，并按名义 330° 行程推算全开端。',
    'mixed': '夹爪端点：部分沿用旧端点，其余本次采集闭合端。',
}
GRIPPER_NAMES = {'left_gripper': '左爪', 'right_gripper': '右爪'}
GRIPPER_SOURCES = {'reused': '沿用旧端点', 'captured': '本次采集闭合端'}
# Logical page heights (before DPI scaling) where the detailed panes fit.
# Short screens still show a one-line summary; the 600x400 minimum hides them.
# The summary threshold leaves room for the standalone run-mode row.
DETAIL_PRIMARY_HEIGHT = 640
DETAIL_SUMMARY_HEIGHT = 280


def parameter_group(key):
    if 'return' in key:
        return '分段回零'
    if key.startswith('simulation_'):
        return '仿真响应'
    if key == 'ik_posture_weight' or key.startswith('elbow_swivel_'):
        return '姿态偏好'
    if key.startswith(('arm_stiffness_', 'arm_damping_')):
        # Per-joint arm gains only affect the real robot.
        return '真机跟随'
    if key in ('max_joint_speed', 'filter_tau_s', 'max_translation_speed',
               'max_rotation_speed'):
        return '真机跟随'
    return '通用与夹爪'


def available_actions(mode, task, active, closing=False, *, motion_ready=False):
    """UI availability is advisory; the ROS backend validates each request again."""
    if not active or closing:
        return set()
    if task == 'teleop':
        if mode == 'simulation':
            return {'stop', 'pause', 'resume', 'reset'}
        return {'stop', 'damp'} | ({'start'} if motion_ready else set())
    return {'stop'}


def show_rviz_window(pid):
    """Bring this launch's RViz main window forward on an EWMH desktop."""
    try:
        import gi
        gi.require_version('Gdk', '3.0')
        gi.require_version('GdkX11', '3.0')
        gi.require_version('Wnck', '3.0')
        from gi.repository import Gdk, GdkX11, GLib, Wnck
    except (ImportError, ValueError) as exc:
        raise RuntimeError('缺少 Wnck/GdkX11 窗口组件，请用 Alt+Tab 或桌面概览选择 RViz。') from exc

    ready, _ = Gdk.init_check([])
    display = Gdk.Display.get_default()
    if not ready or not isinstance(display, GdkX11.X11Display):
        raise RuntimeError('当前桌面无法通过 X11 激活窗口。Wayland 下请用桌面概览选择 RViz。')
    screen = Wnck.Screen.get_default()
    if screen is None:
        raise RuntimeError('无法访问当前桌面的窗口列表，请用 Alt+Tab 选择 RViz。')
    # Tk runs its own event loop, so refresh the Wnck cache on each explicit click.
    display.sync()
    context = GLib.MainContext.default()
    for _ in range(64):
        if not context.iteration(False):
            break
    screen.force_update()
    window = next((w for w in screen.get_windows() if w.get_pid() == pid
                   and w.get_window_type() == Wnck.WindowType.NORMAL and not w.is_skip_tasklist()),
                  None)
    if window is None:
        raise RuntimeError('尚未找到本次 RViz 主窗口。请稍后重试，或在桌面概览中查看 RViz。')
    # Use a real X11 timestamp. Reading server time requires PropertyChangeMask.
    clock_window = display.get_default_group()
    clock_window.set_events(clock_window.get_events() | Gdk.EventMask.PROPERTY_CHANGE_MASK)
    timestamp = GdkX11.x11_get_server_time(clock_window)
    workspace = window.get_workspace()
    if workspace is not None and workspace != screen.get_active_workspace():
        workspace.activate(timestamp)
    if window.is_minimized():
        window.unminimize(timestamp)
    window.activate(timestamp)
    display.flush()


class TeleopGui:
    def __init__(self, root, serial=''):
        self.root = root
        self.events = queue.Queue(maxsize=3000)
        self.session = self.worker = None
        self.generation = 0
        self.rviz_pid = None
        self.closing = False
        self.stopping = False
        self.motion_ready = False
        self.motion_blocked = False
        self.last_error = ''
        self.task = ''
        self.active_mode = 'simulation'
        self.prompt = 'closed'
        self.calibration_group = 'all'
        self.calibration_auto_save = True
        self.calibration_status = 'idle'
        self.calibration_progress = None
        self.calibration_result = None
        self.calibration_grippers = None
        self.calibration_done_text = ''
        self.scan_result = None
        self.scan_section = None
        self.scan_text = None
        self.scan_scroll = None
        self._scan_display_mode = None
        self._scan_text_height = None
        self._scan_signature = None
        self._scan_visible = False
        self._detail_grid = {}
        self.calibration_stage_text = tk.StringVar(value='')
        self.calibration_detail_text = tk.StringVar(value='')
        self.calibration_gripper_text = tk.StringVar(value='')
        self.calibration_outcome_text = tk.StringVar(value='')
        self.editors = []
        self.buttons = {}
        self.profile_path = ROOT / 'lite_config/vr_gui.json'
        self.device = tk.StringVar(value=MODEL_LABELS['pico5'])
        self.auto_family = 'pico'
        self.last_transport = None
        # serial is the operator's override. The field can also display the
        # current automatic choice, which must not pin a future session to it.
        self.serial = tk.StringVar(value=serial)
        self.serial_display = tk.StringVar(value=serial)
        self.usb_note = tk.StringVar()
        self.syncing_serial = False
        self.editing_serial = False
        self.usb_devices = None
        self.usb_scan = None
        self.usb_error = ''
        self.usb_visible = False
        self.headset_owner = None
        self.headset_target = None
        self.headset_phase = ''
        self.connected_serial = ''
        self.headset_status = tk.StringVar(value='头显尚未连接')
        self.mode = tk.StringVar(value=next(iter(MODE_LABELS)))
        self.connection = tk.StringVar(value=next(iter(CONNECTION_LABELS)))
        self.robot_mode = tk.StringVar(value='arms_grippers')
        self.hardware = tk.StringVar(
            value=str(default_hardware_config()))
        self.calibration = tk.StringVar(value=str(ROOT / 'lite_config/calibration.yaml'))
        self.calibration_method = tk.StringVar(value=next(iter(CALIBRATION_METHOD_LABELS)))
        self.calibration_note = tk.StringVar()
        self.rviz = tk.BooleanVar(value=True)
        self.ik = tk.StringVar(value=next(iter(IK_LABELS)))
        self.port_left = tk.StringVar()
        self.port_right = tk.StringVar()
        self.port_info = tk.StringVar()
        self.parameters = {field.key: tk.StringVar(value=str(field.default))
                           for field in PARAMETER_FIELDS}
        self.status = tk.StringVar(value='等待连接｜选择头显和运行模式，然后开启遥操。')
        self.status_line = tk.StringVar(value=self.status.get())
        self.hint = tk.StringVar()
        self._compact_hint = False
        self.mode_note = tk.StringVar()
        self.calibration_input = tk.StringVar()
        self._build()
        if self.profile_path.exists():
            try:
                self._apply_profile(load_profile(self.profile_path))
                self._log(f'已读取参数：{self.profile_path}\n')
                self._record_event('已读取本机参数')
                dropped = dropped_legacy_gains(self.profile_path)
                if dropped:
                    self._log(
                        '旧参数档中的整臂增益 ' + '、'.join(dropped)
                        + ' 已弃用：关节增益改为按关节设置，本次使用原程序增益表。\n')
            except (ValueError, OSError, TypeError) as exc:
                self._log(f'参数档未读取，使用默认值：{exc}\n')
                self._record_event('参数档读取失败，已使用默认值')
        if serial:
            self.serial.set(serial)
        self.serial.trace_add('write', self._show_usb_devices)
        self.serial_display.trace_add('write', self._edit_serial)
        self.device.trace_add('write', self._model_changed)
        self.mode.trace_add('write', self._selection_changed)
        self.connection.trace_add('write', self._selection_changed)
        self.status.trace_add('write', self._status_changed)
        self.calibration_method.trace_add('write', self._calibration_method_changed)
        self.robot_mode.trace_add('write', lambda *_: self._refresh_controls())
        self._calibration_method_changed()
        self._selection_changed()
        self._refresh_controls()
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.root.after(80, self.poll)
        self.root.after(5000, self._idle_usb_scan)

    def _px(self, logical_pixels):
        return round(logical_pixels * self.ui_scale)

    def _build(self):
        self.ui_scale = configure_display_scale(self.root)
        screen_width = self.root.winfo_screenwidth()
        screen_height = self.root.winfo_screenheight()
        # Keep the operating panel on screen even when a small display uses 200% scaling.
        fit = min(screen_width / (600 + 16), screen_height / (460 + 50))
        if fit < self.ui_scale:
            self.ui_scale = fit
            self.root.tk.call('tk', 'scaling', fit * 96 / 72)
        self._density = 'normal'
        configure_theme(self.root, self._density)
        width = min(self._px(1360), screen_width - self._px(16))
        height = min(self._px(800), screen_height - self._px(50))
        self.root.geometry(f'{width}x{height}')
        self.root.minsize(min(width, self._px(600)), min(height, self._px(400)))
        self._assets = ROOT / 'bar_teleop/bar_teleop_vr/assets'
        self.header = ttk.Frame(self.root, style='Header.TFrame', height=86)
        self.header.pack(fill='x')
        self.header.columnconfigure(1, weight=1)
        self.header.rowconfigure(0, minsize=self._px(90))
        self.brand = brand = ttk.Frame(self.header, style='Header.TFrame')
        brand.grid(row=0, column=0, sticky='nsew')
        logo_path = self._assets / 'deepcybo.png'
        if logo_path.is_file():
            self.logo = tk.PhotoImage(master=self.root, file=str(logo_path)).subsample(
                max(1, round(17 / self.ui_scale)))
            ttk.Label(brand, image=self.logo, style='Header.TLabel', anchor='center').pack(
                fill='both', expand=True)
        self.brand_divider = ttk.Frame(self.header, width=1, style='Divider.TFrame')
        self.brand_divider.grid(row=0, column=0, sticky='nse')
        self.heading = ttk.Frame(self.header, style='Header.TFrame')
        self.heading.grid(row=0, column=1, sticky='w')
        self.title_line = title = ttk.Frame(self.heading, style='Header.TFrame')
        title.pack(anchor='w')
        ttk.Label(title, text=STUDIO_BRAND, style='Title.TLabel').pack(side='left')
        ttk.Label(title, text=STUDIO_ROLE, style='Product.TLabel').pack(side='left', padx=(12, 0))
        self.subtitle_line = subtitle = ttk.Frame(self.heading, style='Header.TFrame')
        subtitle.pack(anchor='w', pady=(4, 0))
        self.subtitle_label = ttk.Label(subtitle, text=STUDIO_NAME, style='Subtitle.TLabel')
        self.subtitle_label.pack(side='left')
        version_border = ttk.Frame(subtitle, style='Version.TFrame', padding=1)
        version_border.pack(side='left', padx=(8, 0))
        self.version_label = ttk.Label(version_border, text=VERSION, style='Version.TLabel')
        self.version_label.pack()
        self.mode_badge = ttk.Label(self.header, text='仿真模式', style='SimBadge.TLabel')
        self.mode_badge.grid(row=0, column=2, sticky='e', padx=(0, 23))
        ttk.Frame(self.header, height=1, style='Divider.TFrame').grid(
            row=1, column=0, columnspan=3, sticky='ew')

        self.body = ttk.Frame(self.root, style='Shell.TFrame')
        self.body.pack(fill='both', expand=True)
        self.body.columnconfigure(1, weight=1)
        self.body.rowconfigure(1, weight=1)
        self.rail = ttk.Frame(self.body, style='Rail.TFrame', padding=(12, 22, 12, 16))
        self.rail.grid(row=0, column=0, rowspan=2, sticky='nsew')
        self.nav_buttons = {}
        page_names = ('设备接入', '运行参数', '文件与配置', '全局日志')
        self.nav_icons = self._load_nav_icons()
        for index, name in enumerate(page_names):
            button = ttk.Button(self.rail, text=name, style='Nav.TButton',
                                image=self.nav_icons[index], compound='left',
                                command=lambda page=name: self._select_page(page))
            button.pack(fill='x', pady=(0, 5))
            self.nav_buttons[name] = button
        self.manual_button = ttk.Button(self.rail, text='操作手册 ↗', image=self.nav_icons[-1],
                                        compound='left', style='Nav.TButton', command=self.open_manual)
        self.manual_button.pack(side='bottom', fill='x')
        self._horizontal_nav = None

        self.workspace = ttk.Frame(self.body, style='Shell.TFrame')
        self.workspace.grid(row=1, column=1, sticky='nsew')
        footer = ttk.Frame(self.workspace, style='Shell.TFrame')
        footer.pack(side='bottom', fill='x')
        self.copyright = ttk.Label(footer, text='© 深度机智 DeepCybo', style='Footer.TLabel')
        self.copyright.pack(side='left')
        self.inline_status = ttk.Label(footer, textvariable=self.status_line, width=1, anchor='w',
                                       style='Footer.TLabel')
        ttk.Button(footer, text='软件许可 ↗', style='Text.TButton',
                   command=self.open_license).pack(side='right')
        self.stop_panel = ttk.Frame(self.workspace, padding=(6, 3))
        self.stop_panel.pack(side='bottom', fill='x', pady=(5, 2))
        self.session_heading = ttk.Label(self.stop_panel, text='会话控制', style='CardTitle.TLabel')
        self.session_heading.grid(row=0, column=0, sticky='w', padx=(0, 8))
        for column in (1, 2, 3):
            self.stop_panel.columnconfigure(column, weight=1)
        self.buttons['damp'] = ttk.Button(
            self.stop_panel, text='停止跟随', command=lambda: self.control('damp'),
            style='Danger.TButton')
        self.buttons['damp'].grid(row=0, column=2, sticky='ew', padx=(4, 4))
        self.buttons['stop'] = ttk.Button(
            self.stop_panel, text='停止全部', command=self.stop, style='Danger.TButton')
        self.buttons['stop'].grid(row=0, column=3, sticky='ew')
        self.notebook = ttk.Notebook(self.workspace, style='Studio.TNotebook')
        self.notebook.pack(fill='both', expand=True)
        self.pages = {}
        for name in page_names:
            page = ttk.Frame(self.notebook, style='Shell.TFrame')
            self.pages[name] = page
            self.notebook.add(page, text=name)
        form = self._scrollable(self.pages['设备接入'], device_page=True)
        form.columnconfigure(0, weight=1)
        form.rowconfigure(3, weight=1)
        self._build_hero(form)
        self._build_mode_panel(form)
        self.workflow_title = ttk.Label(form, text='接入流程', style='WorkflowTitle.TLabel')
        self.workflow_title.grid(row=2, column=0, sticky='w', pady=(10, 6))
        workflow = ttk.Frame(form, style='Shell.TFrame')
        workflow.grid(row=3, column=0, sticky='nsew')
        self._build_run(workflow)
        self._build_parameters(self.pages['运行参数'])
        configuration = self._scrollable(self.pages['文件与配置'])
        configuration.columnconfigure(0, weight=1)
        ttk.Label(configuration, text='文件与配置', style='PageTitle.TLabel').grid(
            row=0, column=0, sticky='w', pady=(0, 12))
        files = ttk.Frame(configuration, style='Shell.TFrame')
        files.grid(row=1, column=0, sticky='ew')
        self._build_configuration(files)
        self._build_log_page(self.pages['全局日志'])
        self._build_digest()
        self.notebook.bind('<<NotebookTabChanged>>', self._page_changed)
        self._select_page('设备接入')
        self._page_changed()
        self._layout_size = (0, 0)
        self._layout_shell(width, height)
        self.root.bind('<Configure>', lambda e: self._layout_shell(e.width, e.height)
                       if e.widget is self.root else None, add='+')

    def _load_nav_icons(self):
        atlas_path = self._assets / 'navigation.png'
        if not atlas_path.is_file():
            return [''] * 5
        atlas = tk.PhotoImage(master=self.root, file=str(atlas_path))
        icons = []
        for i in range(5):
            icon = tk.PhotoImage(master=self.root, width=28, height=18)
            icon.tk.call(str(icon), 'copy', str(atlas), '-from', i * 18, 0, (i + 1) * 18, 18)
            icons.append(icon.zoom(max(1, round(self.ui_scale))))
        return icons

    def _build_hero(self, form):
        self.hero = hero = ttk.Frame(form, style='Hero.TFrame')
        hero.grid(row=0, column=0, sticky='ew')
        hero.columnconfigure(0, weight=1)
        photo_path = self._assets / 'prime-lite.png'
        self.hero_image = None
        self.hero_photo = None
        if photo_path.is_file():
            # The shipped art is 900 px wide. Subsample instead of zoom so it
            # stays crisp at any window scale while the hero row keeps its
            # compact logical width (about 300 px at 100%, 450 px at 200%).
            source = tk.PhotoImage(master=self.root, file=str(photo_path))
            target = max(1, self._px(265))
            factor = max(1, round(source.width() / target))
            self.hero_photo = source.subsample(factor)
            self.hero_image = ttk.Label(hero, image=self.hero_photo, style='HeroText.TLabel')
            self.hero_image.grid(row=0, column=1, sticky='e')
        self.hero_copy = copy = ttk.Frame(hero, style='Hero.TFrame')
        copy.grid(row=0, column=0, sticky='ew')
        copy.columnconfigure(0, weight=1)
        ttk.Label(copy, text='设备接入', style='HeroTitle.TLabel').grid(row=0, column=0, sticky='w')
        self.hint_label = ttk.Label(copy, textvariable=self.hint, style='HeroText.TLabel',
                                    justify='left', wraplength=self._px(360))
        self.hint_label.grid(row=1, column=0, columnspan=2, sticky='ew', pady=(self._px(4), 0))
        copy.bind('<Configure>', lambda e: self.hint_label.configure(
            wraplength=max(self._px(150), e.width - self._px(32))))
        self.hero_compact = False

    def _build_mode_panel(self, form):
        """The run-mode choice gets its own full-width row outside the 01 card."""
        self.mode_panel = panel = ttk.Frame(form, style='Divider.TFrame', padding=1)
        panel.grid(row=1, column=0, sticky='ew', pady=(self._px(4), self._px(6)))
        self.mode_card = card = ttk.Frame(panel, style='Mode.TFrame')
        card.pack(fill='x')
        card.columnconfigure(1, weight=1, uniform='mode')
        card.columnconfigure(2, weight=1, uniform='mode')
        self.mode_title = ttk.Label(card, text='运行模式', style='ModeTitle.TLabel')
        self.mode_title.grid(row=0, column=0, sticky='w',
                             padx=(self._px(12), self._px(10)))
        self.mode_buttons = {}
        for index, (name, mode) in enumerate(MODE_LABELS.items()):
            label = 'RViz 仿真' if mode == 'simulation' else '真机遥操'
            button = ttk.Button(card, text=label, style='Mode.TButton',
                                command=lambda key=name: self.mode.set(key))
            button.grid(row=0, column=index + 1, sticky='ew',
                        padx=(0, self._px(10)) if index == 0 else (0, self._px(12)))
            self.mode_buttons[name] = button
            self.editors.append((button, 'normal'))

    def _place_hero(self, compact):
        self.hero_compact = compact
        self.hero_copy.configure(padding=(self._px(16), 0 if compact else self._px(6)))
        if self.hero_image is not None:
            self.hero_image.grid_remove() if compact else self.hero_image.grid()
        self.workflow_title.grid_remove() if compact else self.workflow_title.grid()
        # The operating instructions are always readable; the fold control and
        # its collapsed state are gone.
        self.hint_label.grid()

    def _build_log_page(self, page):
        toolbar = ttk.Frame(page, style='Shell.TFrame')
        toolbar.pack(fill='x', pady=(0, 12))
        ttk.Label(toolbar, text='全局日志', style='PageTitle.TLabel').pack(side='left')
        ttk.Button(toolbar, text='清空显示', command=self.clear_log).pack(side='right')
        self.log_select_button = ttk.Button(toolbar, text='全选', command=self._select_all_log)
        self.log_select_button.pack(side='right', padx=(0, 8))
        current = ttk.Label(page, textvariable=self.status, style='Status.TLabel',
                            wraplength=self._px(450), justify='left')
        current.pack(fill='x', pady=(0, 4))
        page.bind('<Configure>', lambda e: current.configure(wraplength=max(1, e.width - 6)))
        self.log = ScrolledText(page, wrap='word', state='disabled', width=36, height=8,
                                font='TkFixedFont', background='#ffffff', foreground='#243f54',
                                selectbackground='#c6e0f5', relief='flat', borderwidth=0,
                                highlightthickness=1, highlightbackground=BORDER, padx=14, pady=10)
        self.log.pack(fill='both', expand=True)
        # A disabled Text still supports tag based selection: override Tk's
        # Unix Control-a (beginning of line) so the operator can copy the log.
        for event in ('<Control-a>', '<Control-A>'):
            self.log.bind(event, self._select_all_log)

    def _select_all_log(self, event=None):
        self.log.tag_add('sel', '1.0', 'end-1c')
        self.log.mark_set('insert', '1.0')
        self.log.see('1.0')
        return 'break'

    def _build_digest(self):
        self.digest_compact = False
        self.digest_expanded = False
        self.inspector = ttk.Frame(self.body, style='Digest.TFrame', padding=(14, 15))
        self.inspector.columnconfigure(0, weight=1)
        self.inspector.rowconfigure(1, weight=1)
        self.inspector.grid_propagate(False)
        heading = ttk.Frame(self.inspector, style='Digest.TFrame')
        heading.grid(row=0, column=0, sticky='ew')
        ttk.Label(heading, text='简易日志', style='DigestTitle.TLabel').pack(side='left')
        self.digest_toggle = ttk.Button(heading, text='展开', style='Console.TButton',
                                        command=self._toggle_digest)
        self.digest_toggle.pack(side='right')
        self.digest_body = ttk.Frame(self.inspector, style='Digest.TFrame')
        self.digest_body.grid(row=1, column=0, sticky='nsew', pady=(14, 0))
        self.digest_body.columnconfigure(0, weight=1)
        self.digest_body.rowconfigure(4, weight=1)
        ttk.Label(self.digest_body, text='会话状态', style='DigestMuted.TLabel').grid(
            row=0, column=0, sticky='w')
        self.status_label = ttk.Label(self.digest_body, textvariable=self.status, wraplength=170,
                                      justify='left', style='Status.TLabel')
        self.status_label.grid(row=1, column=0, sticky='ew', pady=(4, 10))
        ttk.Frame(self.digest_body, height=1, style='Divider.TFrame').grid(
            row=2, column=0, sticky='ew')
        events = ttk.Frame(self.digest_body, style='Digest.TFrame')
        events.grid(row=3, column=0, sticky='ew', pady=(10, 4))
        ttk.Label(events, text='最近事件', style='Digest.TLabel').pack(side='left')
        ttk.Button(events, text='全部日志 ›', style='Console.TButton',
                   command=lambda: self._select_page('全局日志')).pack(side='right')
        self.recent_events = deque(maxlen=10)
        entries = ttk.Frame(self.digest_body, style='Digest.TFrame')
        entries.grid(row=4, column=0, sticky='nsew')
        entries.columnconfigure(0, weight=1)
        entries.rowconfigure(0, weight=1)
        self.event_log = tk.Text(entries, width=12, height=3, wrap='word',
                                 state='disabled', relief='flat', borderwidth=0,
                                 highlightthickness=0, background=DIGEST,
                                 foreground='#344e60', font='TkDefaultFont', pady=4)
        self.event_log.grid(row=0, column=0, sticky='nsew')
        scrollbar = ttk.Scrollbar(entries, orient='vertical', command=self.event_log.yview)
        scrollbar.grid(row=0, column=1, sticky='ns')

        def update_scrollbar(first, last):
            scrollbar.set(first, last)
            if float(first) == 0 and float(last) == 1:
                scrollbar.grid_remove()
            else:
                scrollbar.grid()

        self.event_log.configure(yscrollcommand=update_scrollbar)
        self._render_events()

    def _record_event(self, message):
        message = str(message).strip()
        if message and (not self.recent_events or self.recent_events[0][1] != message):
            self.recent_events.appendleft((time.strftime('%H:%M:%S'), message))
            self._render_events()

    def _render_events(self):
        self.event_log.configure(state='normal')
        self.event_log.delete('1.0', 'end')
        summary = '\n\n'.join(f'{stamp}\n{message}' for stamp, message in self.recent_events)
        self.event_log.insert('1.0', summary or '暂无事件')
        self.event_log.configure(state='disabled')

    def _toggle_digest(self):
        self.digest_expanded = not self.digest_expanded
        self._place_digest()

    def _place_digest(self):
        if self.digest_compact:
            self.inspector.grid(row=1, column=0 if self._horizontal_nav else 1,
                                columnspan=3 if self._horizontal_nav else 1, rowspan=1, sticky='ew')
            self.inspector.configure(height=self._px(264 if self.digest_expanded else 54),
                                     padding=(self._px(14), self._px(4)))
            self.digest_toggle.pack(side='right')
            self.digest_toggle.configure(text='收起' if self.digest_expanded else '展开')
            if not self.digest_expanded:
                self.digest_body.grid_remove()
                return
        else:
            self.inspector.grid(row=0, column=2, columnspan=1, rowspan=3, sticky='nsew')
            self.inspector.configure(height=1, padding=(self._px(14), self._px(20)))
            self.digest_toggle.pack_forget()
        self.digest_body.grid()

    def _layout_shell(self, width, height=None, *, force=False):
        if height is None:
            height = self._layout_size[1]
        if width <= 1 or height <= 1 or (not force and self._layout_size == (width, height)):
            return
        self._layout_size = (width, height)
        w, h = width / self.ui_scale, height / self.ui_scale
        hardware = MODE_LABELS[self.mode.get()] == 'hardware'
        if h <= 650 or w <= 860:
            density = 'dense'
        elif h <= 800 or w <= 1150:
            density = 'compact'
        else:
            density = 'normal'
        if density != self._density:
            self._density = density
            configure_theme(self.root, density)
        compact_hint = h <= 520
        if compact_hint != self._compact_hint:
            self._compact_hint = compact_hint
            self._device_hint()
        horizontal = w < 1040
        narrow = w < 1250
        self.digest_compact = narrow
        rail = 0 if horizontal else self._px(152 if narrow else 174)
        gutter = self._px(6 if density == 'dense' else 12)
        self.heading.grid(padx=(gutter, self._px(5)))
        short = h <= 560
        single_line = hardware and h <= 500
        self.header.rowconfigure(0, minsize=self._px(27 if single_line else 46 if short else 64))
        if single_line:
            self.title_line.pack_forget()
            self.subtitle_line.pack(anchor='w', pady=0)
        else:
            self.title_line.pack(anchor='w', before=self.subtitle_line)
            self.subtitle_line.pack(anchor='w', pady=(4, 0))
        if single_line or w < 730:
            self.brand.grid_remove()
            self.brand_divider.grid_remove()
        else:
            self.brand.grid()
            self.brand_divider.grid()
        self.header.columnconfigure(0, minsize=rail)
        self.mode_badge.grid(padx=(0, gutter))
        self.workspace.configure(padding=(gutter, self._px(2 if short else 6), gutter, 0))
        self.stop_panel.configure(padding=(self._px(5), self._px(2)))
        if short or w < 730:
            self.session_heading.grid_remove()
        else:
            self.session_heading.grid()
        self._layout_navigation(horizontal)
        self.body.columnconfigure(0, minsize=rail)
        show_digest = not narrow
        digest_width = min(self._px(246), round(width * .16)) if show_digest else 0
        self.body.columnconfigure(2, minsize=digest_width)
        self.status_label.configure(wraplength=(width - rail if narrow else digest_width) - self._px(28))
        if hardware and narrow:
            self.inspector.grid_remove()
            self.copyright.pack_forget()
            self.inline_status.pack(side='left', expand=True, fill='x')
        else:
            self.inline_status.pack_forget()
            self.copyright.pack(side='left')
            self._place_digest()
        if hardware:
            self.hero.grid_remove()
            self.workflow_title.grid_remove()
        else:
            self.hero.grid()
            self._place_hero(narrow or h < 790)

    def _layout_navigation(self, horizontal):
        if self._horizontal_nav == horizontal:
            return
        self._horizontal_nav = horizontal
        buttons = (*self.nav_buttons.values(), self.manual_button)
        for button in buttons:
            button.pack_forget()
        if horizontal:
            self.rail.grid(row=0, column=0, columnspan=3, rowspan=1, sticky='ew')
            # The compact log strip, when visible, sits beneath navigation.
            self.workspace.grid(row=2, column=0, columnspan=3, sticky='nsew')
        else:
            self.rail.grid(row=0, column=0, columnspan=1, rowspan=3, sticky='nsew')
            self.workspace.grid(row=2, column=1, columnspan=1, sticky='nsew')
        self.body.rowconfigure(1, weight=0)
        self.body.rowconfigure(2, weight=1)
        self.rail.configure(padding=(self._px(5), self._px(2 if horizontal else 12)))
        for i, button in enumerate(buttons):
            button.configure(image='' if horizontal else self.nav_icons[i])
            if horizontal:
                button.pack(side='left', expand=True, fill='x', padx=1)
            else:
                button.pack(side='bottom' if button is self.manual_button else 'top',
                            fill='x', pady=(0, 4))

    def _select_page(self, name):
        self.notebook.select(self.pages[name])

    def _page_changed(self, *_):
        name = self.notebook.tab('current', 'text')
        self.root.title(f'{name} · {STUDIO_TITLE} · {STUDIO_NAME}')
        for key, button in self.nav_buttons.items():
            button.configure(style='Selected.Nav.TButton' if key == name else 'Nav.TButton')

    def open_license(self):
        self._open_text('软件许可', ROOT / 'LICENSE')

    def _status_changed(self, *_):
        self.status_line.set(' '.join(self.status.get().splitlines()))
        text = self.status.get().lower()
        style = 'Status.TLabel'
        if any(word in text for word in ('失败', '异常', 'fault', 'failed', 'timeout')):
            style = 'Fault.Status.TLabel'
        elif any(word in text for word in ('受限', '等待恢复', '回零暂停', 'limited:', 'recovering')):
            style = 'Limited.Status.TLabel'
        elif text.startswith(('已就绪', 'enabled;')):
            style = 'Ready.Status.TLabel'
        self.status_label.configure(style=style)

    def _scrollable(self, parent, *, device_page=False):
        canvas = tk.Canvas(parent, highlightthickness=0, width=440, height=280,
                           background=BACKGROUND)
        scroll = ttk.Scrollbar(parent, orient='vertical', command=canvas.yview)
        canvas.pack(side='left', fill='both', expand=True)
        form = ttk.Frame(canvas, style='Shell.TFrame')
        window = canvas.create_window((0, 0), window=form, anchor='nw')
        form.bind('<Configure>', lambda e: canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>', lambda e: canvas.itemconfigure(window, width=e.width)
                    if window is not None else None)
        if device_page:
            # The access page always lives in the canvas so the smallest
            # supported window scrolls instead of clipping the lower cards.
            self.device_scrolls = True
            self.device_scrollbar_visible = False

            def sync_scrollbar(first, last):
                scroll.set(first, last)
                visible = not (float(first) <= 0 and float(last) >= 1)
                if visible == self.device_scrollbar_visible:
                    return
                self.device_scrollbar_visible = visible
                if visible:
                    scroll.pack(side='right', fill='y')
                else:
                    scroll.pack_forget()

            canvas.configure(yscrollcommand=sync_scrollbar)
        else:
            canvas.configure(yscrollcommand=scroll.set)
            scroll.pack(side='right', fill='y')

        def scroll_wheel(event):
            if (not device_page or self.device_scrolls) and str(event.widget).startswith(str(parent) + '.'):
                direction = (-1 if getattr(event, 'num', 0) == 4 else 1
                             if getattr(event, 'num', 0) == 5 else -int(event.delta / 120))
                canvas.yview_scroll(direction, 'units')
                return 'break'
            return None

        for event_name in ('<MouseWheel>', '<Button-4>', '<Button-5>'):
            self.root.bind(event_name, scroll_wheel, add='+')
        return form

    def _entry(self, parent, variable, row, column, **kwargs):
        entry = ttk.Entry(parent, textvariable=variable, width=12)
        entry.grid(row=row, column=column, sticky='ew', padx=4, pady=3, **kwargs)
        self.editors.append((entry, 'normal'))
        return entry

    def _combo(self, parent, label, variable, values, row, column, width):
        ttk.Label(parent, text=label).grid(row=row, column=column, sticky='w', padx=(0, 4))
        combo = ttk.Combobox(parent, textvariable=variable, values=values,
                             state='readonly', width=width)
        combo.grid(row=row, column=column + 1, sticky='ew', padx=(0, 10))
        self.editors.append((combo, 'readonly'))
        return combo

    @staticmethod
    def _fit_pair(parent, first, second):
        """Keep related controls together; wrap the second group at its natural width."""
        parent.columnconfigure(0, weight=1)
        first.grid(row=0, column=0, columnspan=1, sticky='ew')
        second.grid(row=0, column=1, sticky='ew', padx=(8, 0))

        stacked = False

        def arrange(*_):
            nonlocal stacked
            natural_width = first.winfo_reqwidth() + second.winfo_reqwidth() + 8
            # Leave a little room before unstacking to avoid bouncing at the boundary.
            new_stacked = parent.winfo_width() < natural_width + (12 if stacked else 0)
            if new_stacked == stacked:
                return
            stacked = new_stacked
            first.grid(columnspan=2 if stacked else 1)
            second.grid(row=1 if stacked else 0, column=0 if stacked else 1,
                        columnspan=2 if stacked else 1, padx=0 if stacked else (8, 0),
                        pady=(6, 0) if stacked else 0)

        parent.bind('<Configure>', arrange)
        return arrange

    def _build_run(self, panel):
        self.run_panel = panel
        self._workflow_width = self._px(800)
        self._workflow_height = self._px(600)
        self._run_layout = None
        self.workflow_steps = {}
        self.step_headings = {}
        self.step_titles = {}

        def step(key, number, title, row, note=''):
            frame = ttk.LabelFrame(panel, style='WorkflowCard.TLabelframe',
                                   padding=(8, 3, 8, 5), labelanchor='nw')
            frame.grid(row=row, column=0, sticky='new', pady=(0, 3))
            frame.columnconfigure(0, weight=1)
            heading = ttk.Frame(frame, padding=(6, 1, 4, 0))
            badge = ttk.Label(heading, text=number, style='StepNumber.TLabel', anchor='center',
                              padding=(8, 2))
            badge.pack(side='left')
            label = ttk.Label(heading, text=title, style='CardTitle.TLabel')
            label.pack(side='left', padx=(9, 0))
            if note:
                ttk.Label(heading, text=note, style='Muted.TLabel').pack(side='left', padx=(12, 0))
            frame.configure(labelwidget=heading)
            self.step_headings[key] = heading
            self.step_titles[key] = label
            if key == 'viewer':
                self.viewer_number, self.viewer_title = badge, label
            self.workflow_steps[key] = frame
            return frame

        device = step('device', '01', '头显连接', 0)
        selectors = ttk.Frame(device)
        selectors.grid(row=0, column=0, sticky='ew')
        model = ttk.Frame(selectors)
        transport = ttk.Frame(selectors)
        for field in (model, transport):
            field.columnconfigure(1, weight=1)
        self._combo(model, 'VR 设备', self.device, tuple(MODEL_LABELS.values()), 0, 0, 27)
        self._combo(transport, '连接', self.connection, tuple(CONNECTION_LABELS), 0, 0, 12)
        self._fit_pair(selectors, model, transport)
        self.usb_panel = ttk.Frame(device)
        self.usb_panel.grid(row=1, column=0, sticky='ew', pady=(3, 0))
        serial = ttk.Frame(self.usb_panel)
        self.serial_label = ttk.Label(serial, text='ADB 序列号')
        self.serial_combo = ttk.Combobox(serial, textvariable=self.serial_display, width=20)
        arrange_serial = self._fit_pair(serial, self.serial_label, self.serial_combo)
        serial.columnconfigure(0, weight=0)
        serial.columnconfigure(1, weight=1)
        self.serial_combo.bind('<FocusIn>', lambda _: self._focus_serial(True))
        self.serial_combo.bind('<FocusOut>', lambda _: self._focus_serial(False))
        connection_actions = ttk.Frame(self.usb_panel)
        connection_actions.columnconfigure(1, weight=1)
        self.usb_refresh = ttk.Button(connection_actions, text='刷新', command=self._scan_usb)
        self.usb_refresh.grid(row=0, column=0)
        self.connect_button = ttk.Button(connection_actions, text='连接头显', command=self._toggle_headset)
        self.connect_button.grid(row=0, column=1, sticky='ew', padx=(8, 0))
        arrange_usb = self._fit_pair(self.usb_panel, serial, connection_actions)
        self.serial_label.bind('<Configure>', arrange_serial, add='+')
        self.serial_label.bind('<Configure>', arrange_usb, add='+')
        self.connection_details = details = ttk.Frame(device)
        details.grid(row=2, column=0, sticky='ew', pady=(1, 0))
        details.columnconfigure(0, weight=1)
        details.columnconfigure(1, weight=1)
        self.usb_summary = ttk.Label(details, textvariable=self.usb_note, width=1,
                                     anchor='w', style='Muted.TLabel')
        self.usb_summary.grid(row=0, column=0, sticky='ew')
        self.connection_summary = ttk.Label(details, textvariable=self.headset_status, width=1,
                                            anchor='w', style='Muted.TLabel')
        self.connection_summary.grid(row=0, column=1, sticky='ew', padx=(6, 4))
        ttk.Button(details, text='连接详情', style='Console.TButton',
                   command=self._show_connection_details).grid(row=0, column=2)
        self.editors.append((self.serial_combo, 'normal'))

        self.can_panel = step('can', '02', '准备 CAN 总线', 1)
        # Keep a body cell when the controls move into the title on short screens.
        ttk.Frame(self.can_panel, height=1, width=1).grid(row=1, column=0)
        self.bus_actions = ttk.Frame(self.can_panel)
        self.bus_actions.grid(row=0, column=0, sticky='ew')
        for col in (0, 1):
            self.bus_actions.columnconfigure(col, weight=1)
        self.can_button = ttk.Button(self.can_panel, text='CAN UP · 准备总线',
                                     command=self.start_can, style='Workflow.TButton')
        self.can_button.grid(in_=self.bus_actions, row=0, column=0, sticky='ew', padx=(0, 3))
        self.scan_motors_button = ttk.Button(self.can_panel, text='扫描电机',
                                              command=self.scan_motors)
        self.scan_motors_button.grid(in_=self.bus_actions, row=0, column=1, sticky='ew')
        self._build_scan_result(self.can_panel)
        self.calibration_panel = step('calibration', '03', '机器人标定', 2)
        self._build_calibration(self.calibration_panel)

        self.viewer_panel = step('viewer', '02', '开启 RViz 仿真', 3)
        self.viewer_actions = ttk.Frame(self.viewer_panel)
        self.viewer_actions.grid(row=0, column=0, sticky='ew')
        self.viewer_actions.columnconfigure(0, weight=1)
        self.start_button = ttk.Button(self.viewer_panel, text='连接并开启仿真',
                                       command=self.start, style='Workflow.Primary.TButton')
        self.start_button.grid(in_=self.viewer_actions, row=0, column=0, sticky='ew')
        self.buttons['show_rviz'] = ttk.Button(
            self.viewer_panel, text='显示 RViz', command=self._show_rviz)
        self.buttons['show_rviz'].grid(in_=self.viewer_actions, row=0, column=1, sticky='ew', padx=(3, 0))
        self.mode_note_label = ttk.Label(
            self.viewer_panel, textvariable=self.mode_note, justify='left', style='Muted.TLabel',
            width=1, anchor='w', wraplength=410)
        self.mode_note_label.grid(row=1, column=0, columnspan=2, sticky='ew', pady=(4, 0))

        self.hardware_controls = ttk.Frame(self.stop_panel)
        self.hardware_controls.grid(row=0, column=1, sticky='ew')
        self.hardware_controls.columnconfigure(0, weight=1)
        self.buttons['start'] = ttk.Button(
            self.hardware_controls, text='START 5秒缓慢接入VR',
            command=lambda: self.control('start'), style='Workflow.Primary.TButton')
        self.buttons['start'].grid(row=0, column=0, sticky='ew')

        self.simulation_controls = step('simulation', '03', '仿真控制', 4)
        for column, (action, label) in enumerate((
                ('pause', '暂停仿真'), ('resume', '继续仿真'), ('reset', '仿真复位'))):
            self.simulation_controls.columnconfigure(column, weight=1)
            button = ttk.Button(self.simulation_controls, text=label,
                                command=lambda a=action: self.control(a))
            button.grid(row=0, column=column, sticky='ew', padx=3)
            self.buttons[action] = button
        simulation_note = ttk.Label(
            self.simulation_controls, text='连接后自动就绪，按住左 X / 右 A 跟随，松开保持。',
            style='Muted.TLabel', width=1, anchor='w', wraplength=410)
        simulation_note.grid(row=1, column=0, columnspan=3, sticky='ew', pady=(6, 0))
        self.workflow_wrap_labels = (self.mode_note_label, self.calibration_prompt_label, simulation_note)
        # These labels stretch to the card. Their requested width stays independent
        # of line wrapping so text cannot repeatedly resize the two adjacent columns.
        def arrange_text(event, target):
            wrap = max(40, event.width - self._px(20))
            target.configure(wraplength=wrap)
            if target is self.calibration_prompt_label:
                for label in (self.calibration_detail_label,
                              self.calibration_gripper_label,
                              self.calibration_outcome_label):
                    label.configure(wraplength=wrap)
                self._place_calibration_stage()

        for card, label in ((self.viewer_panel, self.mode_note_label),
                            (self.calibration_panel, self.calibration_prompt_label),
                            (self.simulation_controls, simulation_note)):
            card.bind('<Configure>', lambda e, target=label: arrange_text(e, target))
        panel.bind('<Configure>', lambda e: self._resize_workflow(e.width, e.height))

    # ------------------------------------------------- structured result panes
    def _toggle_grid(self, widget, visible):
        """Map or unmap a detail row only when its state really changes."""
        key = id(widget)
        state = bool(visible)
        if self._detail_grid.get(key) == state:
            return
        self._detail_grid[key] = state
        widget.grid() if state else widget.grid_remove()

    def _build_scan_result(self, panel):
        """Read-only scan summary directly under the CAN controls."""
        self.scan_section = section = ttk.Frame(panel)
        section.grid(row=2, column=0, sticky='ew', pady=(self._px(3), 0))
        section.columnconfigure(0, weight=1)
        ttk.Frame(section, height=1, style='Divider.TFrame').grid(
            row=0, column=0, columnspan=2, sticky='ew', pady=(0, self._px(3)))
        self.scan_text = tk.Text(
            section, height=1, width=1, wrap='word', state='disabled',
            relief='flat', borderwidth=0, highlightthickness=0, padx=0, pady=0,
            background=SURFACE, foreground=INK, font='TkDefaultFont', cursor='arrow')
        self.scan_text.grid(row=1, column=0, sticky='nsew')
        for tag, colour in (('title', INK), ('muted', MUTED), ('good', SCAN_GOOD),
                            ('warn', SCAN_ATTENTION), ('fault', FAULT_TEXT)):
            self.scan_text.tag_configure(tag, foreground=colour)
        self.scan_scroll = ttk.Scrollbar(section, orient='vertical',
                                         command=self.scan_text.yview)
        self.scan_scroll.grid(row=1, column=1, sticky='ns')
        self.scan_text.configure(yscrollcommand=self._scan_scroll_changed)
        section.grid_remove()
        self._scan_visible = False
        self._detail_grid[id(section)] = False

    def _scan_scroll_changed(self, first, last):
        self.scan_scroll.set(first, last)
        if float(first) <= 0 and float(last) >= 1:
            self.scan_scroll.grid_remove()
        else:
            self.scan_scroll.grid()

    def _detail_height(self):
        """Logical page height left for the workflow, used to pick detail modes."""
        scale = self.ui_scale or 1.0
        if MODE_LABELS[self.mode.get()] == 'hardware':
            try:
                budget = self.pages['设备接入'].winfo_height() / scale
                if budget > 1:
                    # The run-mode row sits above the workflow on the page.
                    if self.mode_panel.winfo_ismapped():
                        budget -= self.mode_panel.winfo_height() / scale
                    return budget
            except (AttributeError, tk.TclError):
                pass
        return (self._workflow_height or 0) / scale

    def _layout_short(self):
        return bool(self._run_layout and self._run_layout[2])

    def _scan_display(self):
        height = self._detail_height()
        if self._layout_short():
            return 'compact' if height >= DETAIL_SUMMARY_HEIGHT else 'hidden'
        return 'full' if height >= DETAIL_PRIMARY_HEIGHT else 'compact'

    def _calibration_display(self):
        height = self._detail_height()
        if not self._layout_short():
            return 'full'
        return 'compact' if height >= DETAIL_SUMMARY_HEIGHT else 'minimal'

    def _place_scan_result(self):
        if self.scan_text is None:
            return
        mode = self._scan_display()
        self._scan_display_mode = mode
        visible = mode != 'hidden'
        if visible != self._scan_visible:
            self._scan_visible = visible
            self.scan_section.grid() if visible else self.scan_section.grid_remove()
        if not visible:
            return
        rows = self._scan_rows(mode)
        # Grow with the content up to the room reserved by the full layout, so
        # the empty state stays one line while a two-bus report (or one with a
        # wrapped scan error) fits without pushing the viewer off the page.
        limit = (12 if self._density == 'normal' else 10) if mode == 'full' else 3
        height = min(max(len(rows), 1), limit)
        if height != self._scan_text_height:
            self._scan_text_height = height
            self.scan_text.configure(height=height)
        self._render_scan_text(rows)

    def _render_scan_text(self, rows):
        signature = tuple(tuple(row) for row in rows)
        if signature == self._scan_signature:
            return
        self._scan_signature = signature
        text = self.scan_text
        text.configure(state='normal')
        text.delete('1.0', 'end')
        first = True
        for row in rows:
            if not first:
                text.insert('end', '\n')
            first = False
            for value, tag in row:
                if not value:
                    continue
                start = text.index('end-1c')
                text.insert('end', value)
                if tag:
                    text.tag_add(tag, start, 'end-1c')
        text.configure(state='disabled')
        text.yview_moveto(0)

    def _scan_rows(self, mode):
        payload = self.scan_result if isinstance(self.scan_result, dict) else None
        running = (self.worker is not None and self.task == 'scan'
                   and not self.closing)
        if mode == 'compact':
            return self._scan_compact_rows(payload, running)
        return self._scan_full_rows(payload, running)

    def _scan_full_rows(self, payload, running):
        if payload is None:
            return [[('正在扫描两路 CAN 与 16 个电机…' if running else '尚未扫描电机。',
                      'muted')]]
        rows = [[('电机扫描结果', 'title'), ('  ·  ', 'muted'),
                 (self._scan_summary(payload), 'muted')]]
        first_bus = True
        for record in payload.get('buses') or []:
            if not isinstance(record, dict):
                continue
            badge, tag = self._scan_badge(record)
            if not first_bus:
                rows.append([])
            first_bus = False
            rows.append([(f"{record.get('role') or 'CAN'} "
                          f"{record.get('bus') or '接口未确认'}", 'title'),
                         (f" · 串号 {record.get('serial') or '未登记'}", 'muted'),
                         ('  ', None), (badge, tag)])
            rows.append([('预期 CAN ID ', 'muted'),
                         (self._scan_expected(record), None)])
            rows.append([('已发现 ', 'muted'), (self._scan_found(record), None)])
            missing, extra = record.get('missing'), record.get('extra')
            rows.append([('缺失 ', 'muted'),
                         (self._scan_diff(missing), 'fault'
                          if isinstance(missing, list) and missing else None),
                         ('    多余 ', 'muted'),
                         (self._scan_diff(extra), 'fault'
                          if isinstance(extra, list) and extra else None)])
            error = str(record.get('scan_error') or '').strip()
            if error:
                rows.append([('扫描出错：', 'fault'), (error, 'fault')])
        return rows

    def _scan_compact_rows(self, payload, running):
        if payload is None:
            return [[('正在扫描两路 CAN 与 16 个电机…' if running else '尚未扫描电机。',
                      'muted')]]
        rows = [[(self._scan_summary(payload), 'muted')]]
        for record in payload.get('buses') or []:
            if not isinstance(record, dict):
                continue
            badge, tag = self._scan_badge(record)
            row = [(f"{record.get('role') or 'CAN'} "
                    f"{record.get('bus') or '接口未确认'}", 'title'),
                   (f" {self._scan_hits(record)}/{len(record.get('expected') or [])}"
                    f" · ", 'muted'), (badge, tag)]
            missing = record.get('missing')
            if isinstance(missing, list) and missing:
                row.append((f"（缺失 {self._scan_ids(missing)}）", 'warn'))
            rows.append(row)
            error = str(record.get('scan_error') or '').strip()
            if error:
                rows.append([('扫描出错：', 'fault'), (error, 'fault')])
        return rows

    @staticmethod
    def _scan_ids(values):
        if not isinstance(values, (list, tuple)):
            return '未登记'
        return ' '.join(str(value) for value in values) or '无'

    def _scan_expected(self, record):
        values = record.get('expected')
        if not isinstance(values, (list, tuple)):
            return '未登记'
        return ' '.join(str(value) for value in values) or '—'

    def _scan_found(self, record):
        state = record.get('scan_state')
        if state == 'error':
            return '未收到有效 ID'
        values = record.get('found')
        if values or state == 'complete':
            return self._scan_ids(values)
        return '未核实'

    def _scan_diff(self, values):
        return '未核实' if not isinstance(values, list) else (self._scan_ids(values) or '无')

    @staticmethod
    def _scan_hits(record):
        found = record.get('found') if isinstance(record.get('found'), list) else []
        expected = (record.get('expected')
                    if isinstance(record.get('expected'), list) else [])
        return len(set(found) & set(expected))

    @staticmethod
    def _scan_badge(record):
        state = record.get('scan_state')
        if state == 'error':
            return '扫描出错', 'warn'
        if state != 'complete':
            return '未扫描', 'muted'
        return ('通过', 'good') if record.get('ok') else ('ID 不匹配', 'warn')

    def _scan_totals(self, payload):
        buses = [record for record in payload.get('buses') or []
                 if isinstance(record, dict)]
        expected = payload.get('expected_total')
        if not isinstance(expected, int) or expected <= 0:
            expected = sum(len(record.get('expected') or []) for record in buses)
            if not expected:
                expected = 16 if self.robot_mode.get() == 'arms_grippers' else 14
        confirmed = payload.get('confirmed_total')
        if not isinstance(confirmed, int):
            confirmed = sum(self._scan_hits(record) for record in buses)
        return confirmed, expected

    def _scan_summary(self, payload):
        confirmed, expected = self._scan_totals(payload)
        buses = [record for record in payload.get('buses') or []
                 if isinstance(record, dict)]
        attempted = payload.get('attempted')
        if attempted is None:
            attempted = any(record.get('scan_state') != 'unscanned' for record in buses)
        if not attempted:
            return f'预期回包 {confirmed} / {expected} · 双臂电机均未扫描'
        hardware = '硬件通信通过' if payload.get('hardware_ok') else '硬件通信待处理'
        return f'预期回包 {confirmed} / {expected} · {hardware}'

    # ------------------------------------------------------ calibration stage
    def _sync_detail_blocks(self):
        """Re-place the optional detail panes after any layout change."""
        self._place_scan_result()
        self._place_calibration_stage()

    def _wrap_work_text(self, text):
        """Wrap long mixed CJK/number lines by measured pixels.

        Tk's label wrap works on words only, so a detail line that starts with
        ``16 路释放反馈…`` would leave ``16`` alone on its own line. Text views
        char-wrap already; for labels we measure and insert the line breaks.
        Returns the text unchanged when no real Tk font can be measured (the
        display-free unit tests).
        """
        if not text:
            return text
        try:
            spec = ttk.Style(self.root).lookup('Muted.TLabel', 'font')
            widget = self.calibration_detail_label
            width = widget.winfo_width() - self._px(2)
            measure = tkfont.Font(root=self.root, font=spec).measure
        except (tk.TclError, ValueError, TypeError, AttributeError):
            return text
        if width < self._px(40):
            return text
        lines, current = [], ''
        for char in text:
            if char == '\n':
                lines.append(current)
                current = ''
                continue
            candidate = current + char
            if current and measure(candidate) > width:
                if char in '，。；、！？）」》·%°':
                    current = candidate
                    lines.append(current)
                    current = ''
                    continue
                lines.append(current)
                current = char
            else:
                current = candidate
        if current:
            lines.append(current)
        return '\n'.join(lines)

    def _calibration_active(self):
        return (self.worker is not None and self.task == 'calibration'
                and not self.closing and not self.stopping)

    def _calibration_gripper_sources(self):
        state = self.calibration_grippers
        result = self.calibration_result
        sources = []
        for payload in (state, result):
            if isinstance(payload, dict) and payload.get('grippers'):
                sources = payload['grippers']
                break
        return sources if isinstance(sources, list) else []

    def _calibration_gripper_mode(self):
        state = self.calibration_grippers
        if isinstance(state, dict) and state.get('mode'):
            return state['mode']
        result = self.calibration_result
        if isinstance(result, dict) and result.get('gripper_mode'):
            return result['gripper_mode']
        return None

    def _calibration_gripper_note(self):
        mode = self._calibration_gripper_mode()
        if mode == 'mixed':
            parts = []
            for item in self._calibration_gripper_sources():
                if not isinstance(item, dict):
                    continue
                label = GRIPPER_NAMES.get(item.get('name'), item.get('name') or '')
                source = GRIPPER_SOURCES.get(item.get('source'))
                if label and source:
                    parts.append(f'{label}{source}')
            if parts:
                return '夹爪端点：' + ' · '.join(parts) + '。'
        note = GRIPPER_MODE_NOTES.get(mode)
        if note:
            return note
        return ''

    def _calibration_outcome_visible(self):
        if self.task != 'calibration':
            return True
        return (not self._calibration_active()
                or self.calibration_status != 'running')

    def _calibration_outcome(self):
        """Return the reference-style red/green line and its style tone."""
        result = self.calibration_result if isinstance(self.calibration_result, dict) else {}
        if self.task != 'calibration':
            message = str(result.get('message') or '').strip()
            if not message:
                return '', 'fault'
            return message, 'good' if result.get('ok') is True else 'fault'
        if self.stopping or self.calibration_status == 'interrupted':
            return '本轮标定已取消，已保存的结果保持不变。', 'warn'
        if not self._calibration_outcome_visible():
            return '', 'fault'
        if result.get('ok') is True or self.calibration_status == 'succeeded':
            message = str(result.get('message') or '').strip()
            progress = self.calibration_progress
            if not message and isinstance(progress, dict):
                message = str(progress.get('detail') or '').strip()
            return message or '16 轴标定和序列号已核对。', 'good'
        message = str(result.get('message') or '').strip()
        reason = ''
        for row in result.get('axis') or []:
            if not isinstance(row, dict):
                continue
            if row.get('state') in ('failed', 'missing', 'preserved-invalid'):
                reason = (f"{row.get('name', '?')} · "
                          f"{row.get('detail', '')}").strip()
                break
        detail = '；'.join(part for part in (message, reason) if part)
        if not detail:
            detail = self.last_error or self.calibration_done_text
        if not detail:
            return '', 'fault'
        return '标定未通过：' + detail, 'fault'

    def _place_calibration_stage(self):
        if getattr(self, 'calibration_stage_frame', None) is None:
            return
        active = self._calibration_active()
        running = active and self.calibration_status == 'running'
        mode = self._calibration_display()
        progress = self.calibration_progress if isinstance(
            self.calibration_progress, dict) else None
        stage = ''
        if running:
            if progress and progress.get('label'):
                stage = (f"阶段 {progress.get('step')}/{progress.get('total')} · "
                         f"{progress['label']}")
            else:
                stage = '准备标定'
        self.calibration_stage_text.set(stage)
        detail = ''
        if running and mode == 'full' and progress:
            detail = str(progress.get('detail') or '')
        outcome, tone = ('', 'fault') if mode == 'minimal' else self._calibration_outcome()
        note = self._calibration_gripper_note()
        show_note = mode == 'full' and bool(note) and (running or bool(outcome))
        self.calibration_detail_text.set(self._wrap_work_text(detail))
        self.calibration_gripper_text.set(
            self._wrap_work_text(note if show_note else ''))
        self.calibration_outcome_text.set(self._wrap_work_text(outcome))
        styles = {'good': 'OutcomeGood.TLabel', 'warn': 'OutcomeWarn.TLabel',
                  'fault': 'OutcomeFault.TLabel'}
        self.calibration_outcome_label.configure(style=styles.get(tone, 'OutcomeFault.TLabel'))
        show_stage = running and mode != 'minimal'
        step = progress.get('step') if progress else None
        total = progress.get('total') if progress else None
        show_bar = (show_stage and mode == 'full' and isinstance(step, int)
                    and isinstance(total, int) and 0 < step <= total)
        if show_bar:
            self.calibration_progress_bar.configure(maximum=total, value=step)
        self._toggle_grid(self.calibration_stage_frame, show_stage)
        self._toggle_grid(self.calibration_progress_bar, show_bar)
        self._toggle_grid(self.calibration_detail_label, bool(self.calibration_detail_text.get()))
        self._toggle_grid(self.calibration_gripper_label,
                          bool(self.calibration_gripper_text.get()))
        self._toggle_grid(self.calibration_outcome_label,
                          bool(self.calibration_outcome_text.get()))

    def _show_connection_details(self):
        messagebox.showinfo('头显连接详情', self.usb_note.get() + '\n' + self.headset_status.get(),
                            parent=self.root)

    def _resize_workflow(self, width, height=None):
        if height is None:
            height = self._workflow_height
        if width > 1 and height > 1:
            self._workflow_width = width
            self._workflow_height = height
            self._arrange_run(MODE_LABELS[self.mode.get()] == 'simulation')
            self._sync_detail_blocks()

    def _arrange_run(self, simulation):
        # The narrow portrait layout gives the calibration and RViz cards their full width.
        portrait = self._workflow_width < self._px(660)
        # In hardware mode the cards live in the scrollable page, so judge the
        # room by the page budget rather than the form's natural height.
        height = (self._workflow_height if simulation
                  else self._detail_height() * (self.ui_scale or 1.0))
        short = not simulation and height < self._px(560 if portrait else 410)
        two_columns = not simulation and self._workflow_width >= self._px(540 if short else 660)
        layout = (simulation, two_columns, short)
        if self._run_layout == layout:
            return
        self._run_layout = layout
        self.start_button.configure(text='连接并开启仿真' if simulation else
                                    'RViz 启动检查' if short else '开启 RViz / 启动检查')
        for card in self.workflow_steps.values():
            card.configure(padding=(6, 0, 6, 1) if short else (8, 3, 8, 5))
        if short:
            self.usb_summary.grid_remove()
            self.connection_summary.configure(width=12)
            self.connection_details.grid_remove()
            self.connection_details.pack(in_=self.step_headings['device'], side='left', padx=(4, 0))
            self.step_titles['can'].pack_forget()
            self.can_button.configure(text='CAN UP')
            self.bus_actions.grid_remove()
            self.bus_actions.pack(in_=self.step_headings['can'], side='left', padx=(4, 0))
            self.step_titles['calibration'].configure(text='标定')
            self.calibration_selector.grid_remove()
            self.method_label.grid_remove()
            self.calibration_selector.pack(in_=self.step_headings['calibration'], side='left')
            self.step_titles['viewer'].pack_forget()
            self.viewer_actions.grid_remove()
            self.viewer_actions.pack(in_=self.step_headings['viewer'], side='left', padx=(4, 0))
            self.mode_note_label.configure(textvariable='', text='扶稳双臂，检查将使能电机并进入零力矩。'
                                           '核对实物与 RViz，松键再 START。停止跟随后双臂可能下垂。')
        else:
            self.connection_details.pack_forget()
            self.connection_details.grid(row=2, column=0, sticky='ew')
            self.connection_summary.configure(width=1)
            self.usb_summary.grid()
            self.bus_actions.pack_forget()
            self.bus_actions.grid(row=0, column=0, sticky='ew')
            self.can_button.configure(text='CAN UP · 准备总线')
            self.step_titles['can'].pack(side='left', padx=(9, 0))
            self.calibration_selector.pack_forget()
            self.calibration_selector.grid(row=0, column=0, sticky='ew')
            self.method_label.grid()
            self.step_titles['calibration'].configure(text='机器人标定')
            self.viewer_actions.pack_forget()
            self.viewer_actions.grid(row=0, column=0, sticky='ew')
            self.step_titles['viewer'].pack(side='left', padx=(9, 0))
            self.mode_note_label.configure(textvariable=self.mode_note)
        self.run_panel.columnconfigure(0, weight=9 if two_columns else 1, uniform='run')
        self.run_panel.columnconfigure(1, weight=11 if two_columns else 0,
                                       uniform='run' if two_columns else '')
        if two_columns:
            positions = (('device', 0, 0, 2, 1), ('can', 1, 0, 1, 1),
                         ('calibration', 1, 1, 1, 2), ('viewer', 2, 0, 1, 1))
        elif simulation:
            positions = (('device', 0, 0, 1, 1), ('viewer', 1, 0, 1, 1),
                         ('simulation', 2, 0, 1, 1))
        else:
            positions = (('device', 0, 0, 1, 1), ('can', 1, 0, 1, 1),
                         ('calibration', 2, 0, 1, 1), ('viewer', 3, 0, 1, 1))
        for key, row, column, span, rows in positions:
            self.workflow_steps[key].grid(row=row, column=column, columnspan=span, rowspan=rows,
                                          padx=(0, 4) if two_columns and span == 1 and column == 0 else 0)
        self._sync_detail_blocks()

    def _build_configuration(self, panel):
        panel.columnconfigure(0, weight=1)
        def card(title, row):
            frame = ttk.LabelFrame(panel, style='WorkflowCard.TLabelframe', relief='flat',
                                   borderwidth=0, labelanchor='nw', padding=(16, 8, 16, 16))
            frame.configure(labelwidget=ttk.Label(frame, text=title, style='CardTitle.TLabel',
                                                 padding=(16, 9, 0, 0)))
            frame.grid(row=row, column=0, sticky='ew', pady=(0, 12))
            return frame

        device = card('设备与显示', 0)
        device.columnconfigure(1, weight=1)
        self._combo(device, '机器人', self.robot_mode, ('arms_grippers', 'arms'), 0, 0, 20)
        ttk.Label(device, text='arms_grippers：双臂与夹爪；arms：仅双臂',
                  style='Muted.TLabel', wraplength=self._px(410)).grid(
                      row=1, column=0, columnspan=2, sticky='w', pady=6)
        viewer = ttk.Checkbutton(device, text='同时开启 RViz 模型窗口', variable=self.rviz)
        viewer.grid(row=2, column=0, columnspan=2, sticky='w')
        self.editors.append((viewer, 'normal'))

        self.hardware_panel = card('真机文件配置', 1)
        self.hardware_panel.columnconfigure(0, weight=1)
        for row, label, variable in ((0, '硬件配置 YAML', self.hardware),
                                     (2, '标定结果 YAML', self.calibration)):
            ttk.Label(self.hardware_panel, text=label, style='Muted.TLabel').grid(
                row=row, column=0, columnspan=2, sticky='w', pady=(5, 2))
            self._entry(self.hardware_panel, variable, row + 1, 0)
            button = ttk.Button(self.hardware_panel, text='选择',
                                command=lambda v=variable: self.choose_yaml(v))
            button.grid(row=row + 1, column=1, padx=(6, 0))
            self.editors.append((button, 'normal'))
        ports = card('CAN 端口绑定', 2)
        ports.columnconfigure(1, weight=1)
        self.port_combos = []
        for row, (name, variable) in enumerate((('左臂', self.port_left), ('右臂', self.port_right))):
            ttk.Label(ports, text=name).grid(row=row, column=0, sticky='w', padx=(0, 8))
            combo = ttk.Combobox(ports, textvariable=variable, state='readonly')
            combo.grid(row=row, column=1, sticky='ew', pady=3)
            self.port_combos.append(combo)
            self.editors.append((combo, 'readonly'))
        for row, (title, command) in enumerate((('读取 CAN 口', self.refresh_ports),
                                                 ('记录左右端口', self.bind_ports))):
            button = ttk.Button(ports, text=title, command=command)
            button.grid(row=row, column=2, padx=(8, 0), pady=3, sticky='ew')
            self.editors.append((button, 'normal'))
        ttk.Label(ports, textvariable=self.port_info, wraplength=self._px(430), style='Muted.TLabel').grid(
            row=2, column=0, columnspan=3, sticky='w', pady=(7, 0))
        self.port_info.set('读取本机的 CAN 接口与 USB 串号，选择两臂对应的物理适配器。')
        self.ports_panel = ports
        ttk.Label(self.hardware_panel, text=(
            '标定结果写入上方所选 YAML；开始标定前请人工扶住双臂。'
            '启动后电机进入零力矩，按主页面提示手动操作。'
            '标定和连接时会自动检查 CAN，必要时按系统提示授权。'),
            style='Muted.TLabel', wraplength=self._px(410)).grid(
                row=4, column=0, columnspan=2, sticky='w', pady=(10, 0))
        ttk.Label(self.hardware_panel, textvariable=self.calibration_note, wraplength=self._px(410),
                  style='Muted.TLabel').grid(
                      row=5, column=0, columnspan=2, sticky='w', pady=(10, 0))

    def _build_parameter_grid(self, group, fields):
        grid = ttk.Frame(group)
        grid.grid(row=1, column=0, sticky='ew')
        cells = []
        gap = self._px(5)
        for index, field in enumerate(fields):
            cell = ttk.Frame(grid)
            cell.grid(row=index, column=0, sticky='ew', pady=2)
            label = ttk.Label(cell, text=field.label, justify='left', wraplength=self._px(155))
            label.grid(row=0, column=0, sticky='w')
            entry = ttk.Entry(cell, textvariable=self.parameters[field.key], width=7)
            entry.grid(row=0, column=1, sticky='w', padx=(gap, 0))
            self.editors.append((entry, 'normal'))
            unit = ttk.Label(cell, text=field.unit, style='Muted.TLabel')
            unit.grid(row=0, column=2, sticky='w', padx=(gap, 0))
            cells.append((cell, label, entry, unit))

        def arrange(event):
            if event.width <= 1:
                return
            columns = min(len(cells), 3, max(1, event.width // self._px(258)))
            for col in range(3):
                grid.columnconfigure(col, weight=int(col < columns),
                                     uniform='parameter' if col < columns else '')
            column_width = event.width // columns
            entry_width = cells[0][2].winfo_reqwidth()
            unit_width = max(unit.winfo_reqwidth() for _, _, _, unit in cells)
            available = column_width - entry_width - unit_width - 4 * gap
            label_width = max(self._px(32), min(self._px(165), available))
            for index, (cell, label, _, _) in enumerate(cells):
                row, col = divmod(index, columns)
                cell.grid(row=row, column=col)
                cell.columnconfigure(0, minsize=label_width)
                label.configure(wraplength=label_width - 2)

        grid.bind('<Configure>', arrange)

    def _build_parameters(self, panel):
        form = self._scrollable(panel)
        form.columnconfigure(0, weight=1)
        ttk.Label(form, text='运行参数', style='PageTitle.TLabel').grid(
            row=0, column=0, sticky='w', pady=(0, 4))
        ttk.Label(form, text='保存后在下次开启时生效。仿真与真机的响应参数独立。',
                  style='Footer.TLabel', wraplength=self._px(410)).grid(
                      row=1, column=0, sticky='w', pady=(4, 12))
        toolbar = ttk.Frame(form, style='Shell.TFrame')
        toolbar.grid(row=2, column=0, sticky='ew', pady=(0, self._px(8)))
        solver = ttk.Frame(toolbar)
        solver.columnconfigure(1, weight=1)
        self._combo(solver, '连续跟随 IK', self.ik, tuple(IK_LABELS), 0, 0, 17)
        response = ttk.Button(toolbar, text='应用仿真快速参数', command=self.fast_simulation,
                              style='Primary.TButton')
        self._fit_pair(toolbar, solver, response)
        toolbar.columnconfigure(0, weight=0)
        toolbar.columnconfigure(2, weight=1)
        self.editors.append((response, 'normal'))

        self.parameter_sections = {}
        for group_row, (name, caption) in enumerate(PARAMETER_GROUPS, 3):
            group = ttk.LabelFrame(form, style='WorkflowCard.TLabelframe', relief='flat',
                                   borderwidth=0, labelanchor='nw', padding=(10, 4, 10, 8))
            group.configure(labelwidget=ttk.Label(group, text=name, style='CardTitle.TLabel',
                                                 padding=(10, 4, 0, 0)))
            group.grid(row=group_row, column=0, sticky='ew', pady=(0, 6))
            group.columnconfigure(0, weight=1)
            ttk.Label(group, text=caption, style='Muted.TLabel', wraplength=self._px(400)).grid(
                row=0, column=0, sticky='w', pady=(0, 4))
            fields = [field for field in PARAMETER_FIELDS if parameter_group(field.key) == name]
            self.parameter_sections[name] = tuple(field.key for field in fields)
            self._build_parameter_grid(group, fields)
            if name == '真机跟随':
                hardware_match = ttk.Button(group, text='真机跟随参数与当前仿真对齐',
                                            command=self.match_hardware_follow)
                hardware_match.grid(row=2, column=0, sticky='w', pady=(5, 0))
                self.editors.append((hardware_match, 'normal'))

        row = len(PARAMETER_GROUPS) + 3
        actions = ttk.Frame(form)
        actions.grid(row=row, column=0, sticky='ew', pady=(0, 12))
        groups = []
        for commands in ((('保存参数', self.save), ('导入参数档', self.import_profile)),
                         (('另存为', self.export_profile), ('恢复默认', self.defaults))):
            group = ttk.Frame(actions)
            groups.append(group)
            for column, (label, command) in enumerate(commands):
                group.columnconfigure(column, weight=1)
                button = ttk.Button(group, text=label, command=command)
                button.grid(row=0, column=column, sticky='ew', padx=2)
                self.editors.append((button, 'normal'))
        self._fit_pair(actions, *groups)
        ttk.Label(form, style='Muted.TLabel', text=(
            '夹爪速度使用米/秒；机械臂速度使用弧度/秒。\n'
            '仿真默认快速跟随，切换真机使用独立的真机参数。'
            '回零沿用原程序的分段路线与独立到位判据。\n'
            '回零节奏是 180° 行程的标称时间，短距离按比例缩短；'
            '侧展角决定外侧回零角度（0 关闭侧绕）；双臂同时回零，按住任一 X/A 只取消该侧。\n'
            '肘方向调节肩轴旋转偏好；手柄没有测量人体肘位置。'
            '默认恢复原 Demo 的肩部姿态偏好，设为 0 权重可关闭。\n'
            '回零：原程序四段侧面路线，不做自碰撞检查；'
            '未包含桌面感知与接触阻力检测。'), wraplength=self._px(400)).grid(
                row=row + 1, column=0, sticky='w')

    def _build_calibration(self, panel):
        self.calibration_selector = selector = ttk.Frame(panel)
        selector.grid(row=0, column=0, sticky='ew', pady=(0, 2))
        selector.columnconfigure(1, weight=1)
        self.method_label = ttk.Label(selector, text='方式')
        self.method_label.grid(row=0, column=0, padx=(0, 4))
        self.calibration_method_combo = ttk.Combobox(
            selector, textvariable=self.calibration_method, values=tuple(CALIBRATION_METHOD_LABELS),
            state='readonly', width=24)
        self.calibration_method_combo.grid(row=0, column=1, sticky='ew')
        self.editors.append((self.calibration_method_combo, 'readonly'))
        actions = ttk.Frame(panel)
        actions.grid(row=1, column=0, sticky='ew')
        for column in (0, 1):
            actions.columnconfigure(column, weight=1)
        # The reference station has a single start button: both methods finish
        # the 16 axes (arms + grippers) in one pass, so no separate gripper entry.
        self.calibrate_button = ttk.Button(
            actions, text='开始标定', command=self.start_calibration,
            style='Workflow.TButton')
        self.calibrate_button.grid(row=0, column=0, sticky='ew', padx=(0, 4), pady=2)
        self.calibration_buttons = {}
        for action, label in (('pose_ready', '确认零位并采集'),
                              ('sampling', '完成扫描并保存'),
                              ('gripper_sampling', '夹爪已合闭，采集')):
            button = ttk.Button(actions, text=label, command=lambda: self.send_calibration(''),
                                style='Workflow.TButton')
            button.grid(row=0, column=1, sticky='ew', padx=(4, 0), pady=2)
            self.calibration_buttons[action] = button

        self.calibration_menu = menu = ttk.Frame(panel)
        menu.grid(row=2, column=0, sticky='ew')
        for column in range(3):
            menu.columnconfigure(column, weight=1)
        for index, (action, label, value) in enumerate((
                ('all', '保存全部', '1'), ('arms', '仅存机械臂', '2'), ('grippers', '仅存夹爪', '3'),
                ('ids', '指定 CAN ID', '4'), ('retry', '重新采集', 'r'), ('discard', '放弃标定', ''))):
            button = ttk.Button(menu, text=label, command=lambda v=value: self.send_calibration(v),
                                style='Workflow.TButton')
            button.grid(row=index // 3, column=index % 3, sticky='ew', padx=1, pady=1)
            self.calibration_buttons[action] = button
        self.calibration_expert = expert = ttk.Frame(panel)
        expert.grid(row=3, column=0, sticky='ew')
        expert.columnconfigure(1, weight=1)
        self.calibration_input_label = ttk.Label(expert, text='CAN ID')
        self.calibration_input_label.grid(row=0, column=0, sticky='w', padx=(0, 4))
        self.calibration_entry = ttk.Entry(expert, textvariable=self.calibration_input, width=8)
        self.calibration_entry.grid(row=0, column=1, sticky='ew')
        self.calibration_entry.bind('<Return>', lambda e: self.send_calibration())
        self.calibration_send = ttk.Button(expert, text='发送输入', command=self.send_calibration)
        self.calibration_send.grid(row=0, column=2, sticky='ew', padx=(4, 0))
        self.prompt_status = tk.StringVar(value='未开始标定')
        self.calibration_prompt_label = ttk.Label(
            panel, textvariable=self.prompt_status, width=1, anchor='w',
            wraplength=410, style='Muted.TLabel')
        self.calibration_prompt_label.grid(row=4, column=0, sticky='ew', pady=(2, 0))
        # Reference station work area: stage + progress, detail, quick-gripper
        # note and the red/green outcome line. Rows are appended below the
        # prompt so the existing compact grid keeps working unchanged.
        self.calibration_stage_frame = stage = ttk.Frame(panel)
        stage.grid(row=5, column=0, sticky='ew', pady=(2, 0))
        stage.columnconfigure(1, weight=1)
        self.calibration_stage_label = ttk.Label(
            stage, textvariable=self.calibration_stage_text, anchor='w',
            style='Stage.TLabel')
        self.calibration_stage_label.grid(row=0, column=0, sticky='w')
        self.calibration_progress_bar = ttk.Progressbar(
            stage, orient='horizontal', mode='determinate', maximum=5, value=0,
            length=self._px(110), style='Calibration.Horizontal.TProgressbar')
        self.calibration_progress_bar.grid(row=0, column=1, sticky='ew',
                                           padx=(self._px(8), 0))
        self.calibration_detail_label = ttk.Label(
            panel, textvariable=self.calibration_detail_text, width=1, anchor='w',
            justify='left', wraplength=410, style='Muted.TLabel')
        self.calibration_detail_label.grid(row=6, column=0, sticky='ew')
        self.calibration_gripper_label = ttk.Label(
            panel, textvariable=self.calibration_gripper_text, width=1, anchor='w',
            justify='left', wraplength=410, style='Muted.TLabel')
        self.calibration_gripper_label.grid(row=7, column=0, sticky='ew')
        self.calibration_outcome_label = ttk.Label(
            panel, textvariable=self.calibration_outcome_text, width=1, anchor='w',
            justify='left', wraplength=410, style='OutcomeFault.TLabel')
        self.calibration_outcome_label.grid(row=8, column=0, sticky='ew', pady=(1, 0))
        for widget in (stage, self.calibration_detail_label,
                       self.calibration_gripper_label, self.calibration_outcome_label):
            widget.grid_remove()
            self._detail_grid[id(widget)] = False

    def _calibration_method_changed(self, *_):
        method = CALIBRATION_METHOD_LABELS.get(self.calibration_method.get())
        self.calibration_note.set(CALIBRATION_NOTES.get(method, '请选择一种标定方式。'))
        self.calibrate_button.configure(text='开始标定')
        self._refresh_calibration_controls()

    def _focus_serial(self, editing):
        self.editing_serial = editing
        if not editing:
            self._show_usb_devices()

    def _edit_serial(self, *_):
        if not self.syncing_serial:
            self.syncing_serial = True
            try:
                self.serial.set(self.serial_display.get())
            finally:
                self.syncing_serial = False

    def _model_key(self):
        return next(key for key, label in MODEL_LABELS.items() if label == self.device.get())

    def _show_usb_devices(self, *_):
        transport = CONNECTION_LABELS[self.connection.get()]
        devices = [d for d in self.usb_devices or [] if d.transport == transport]
        if self.auto_family:
            eligible = {d.model_key for d in devices if d.state == 'device'
                        and d.kind == self.auto_family and d.model_key in MODEL_LABELS}
            if len(eligible) == 1:
                self.auto_family = ''
                self.device.set(MODEL_LABELS[eligible.pop()])
        model = self._model_key()
        matches = [d for d in devices if d.model_key == model]
        family = self.device.get()
        pinned = self.serial.get().strip()
        if self.headset_owner and self.headset_target != self._connection_target():
            self._stop_headset('GUI 更换头显或连接方式')
        chosen = next((d for d in devices if d.serial == pinned), None)
        automatic_matches = ([d for d in matches if d.state == 'device'] if transport == 'wifi'
                             else matches)
        if not pinned and len(automatic_matches) == 1:
            chosen = automatic_matches[0]
        automatic = chosen.serial if chosen and chosen.state == 'device' else ''
        native_lan = (transport == 'wifi' and device_family(model) == 'pico'
                      and self.headset_phase == 'ready' and not self.connected_serial)
        if native_lan:
            automatic = ''
        if self.editing_serial:
            automatic = self.serial_display.get()
        if not self.syncing_serial and self.serial_display.get() != (pinned or automatic):
            self.syncing_serial = True
            try:
                self.serial_display.set(pinned or automatic)
            finally:
                self.syncing_serial = False
        self.serial_combo.configure(values=tuple(d.serial for d in matches))
        if not self.usb_visible:
            self.usb_note.set('')
            return
        if native_lan:
            self.usb_note.set('当前会话使用原生局域网。断开后可选择无线 ADB 端点。')
            return
        if self.usb_error:
            self.usb_note.set(self.usb_error)
            return
        if self.usb_devices is None:
            self.usb_note.set('正在读取 ADB 设备…' if self.usb_scan else '点击刷新可查看 ADB 设备。')
            return
        if not devices:
            if transport == 'wifi' and device_family(model) == 'pico':
                self.usb_note.set('未发现无线 ADB。可填头显 IP:端口，留空将使用原生局域网。')
            elif transport == 'wifi':
                self.usb_note.set('可输入头显 IP:端口，或接好已授权的 USB 头显后点连接。')
            else:
                self.usb_note.set('未发现 USB 头显。接好数据线并允许 USB 调试后点击刷新。')
            return
        labels = {'pico': 'PICO', 'quest': 'Quest', '': '设备'}
        descriptions = []
        for d in devices:
            state = {'device': '', 'unauthorized': '（未授权）', 'offline': '（离线）'}.get(
                d.state, f'（{d.state}）')
            descriptions.append(f'{labels.get(d.kind, d.kind)} {d.model} {d.serial}{state}'.strip())
        if pinned and not chosen:
            note = ('连接时将尝试此无线 ADB 地址。' if transport == 'wifi' else
                    '未找到指定序列号。请重新选择或清空序列号。')
        elif chosen and chosen.state == 'device' and chosen.model_key != model:
            note = f'指定设备与所选 {family} 不符，请切换头显或更换序列号。'
        elif chosen and chosen.state != 'device':
            note = ('请核对无线调试授权和地址。' if transport == 'wifi'
                    else '请在头显中允许 USB 调试或重新连接数据线。')
        elif chosen:
            note = '已指定设备。' if pinned else '已自动识别。'
        elif len(automatic_matches) > 1:
            note = f'发现多台 {family}，请从下拉框选择序列号。'
        elif transport == 'wifi' and device_family(model) == 'pico':
            note = '未发现匹配的已授权无线 ADB，地址留空将使用原生局域网。'
        else:
            note = f'所选 {family} 未识别，请核对头显类型。'
        self.usb_note.set(note + ' 当前 ADB：' + '、'.join(descriptions))

    def _cancel_usb_scan(self):
        if self.usb_scan:
            self.usb_scan.stop()
            self.usb_scan = None

    def _idle_usb_scan(self):
        if not self.closing:
            self._scan_usb(quiet=True)
            self.root.after(5000, self._idle_usb_scan)

    def _scan_usb(self, quiet=False):
        if (not self.usb_visible or self.usb_scan or self.closing or self.worker is not None
                or self.headset_phase in ('connecting', 'disconnecting')):
            return
        scan = self.usb_scan = Session()
        token = self.generation
        if not quiet:
            self.usb_note.set('正在读取 USB 设备…')

        def scan_devices():
            try:
                devices, error = scan.list_devices(), ''
            except Exception as exc:
                devices, error = [], f'ADB 设备读取失败：{exc}'
            self._emit(token, 'usb_devices', (scan, devices, error))

        threading.Thread(target=scan_devices, name='vr-console-discovery', daemon=True).start()

    def _connection_target(self):
        connection = CONNECTION_LABELS[self.connection.get()]
        serial = self.serial.get().strip() if self.usb_visible else ''
        return self._model_key(), serial, connection

    def _stop_headset(self, reason='GUI 断开头显'):
        if self.headset_owner and self.worker is not None and self.task == 'teleop':
            self.stop(reason)
            return
        if self.headset_owner and self.headset_phase != 'disconnecting':
            self.headset_phase = 'disconnecting'
            self.headset_status.set('正在断开头显…')
            self.headset_owner.stop(reason)
            self._refresh_controls()

    def _toggle_headset(self):
        if self.closing or self.worker is not None:
            return
        if self.headset_owner:
            self._stop_headset()
            return
        self._cancel_usb_scan()
        owner = self.headset_owner = Session()
        target = self.headset_target = self._connection_target()
        self.headset_phase = 'connecting'
        self.headset_status.set('正在连接头显…')
        self._refresh_controls()

        def connect():
            error = ''
            prepared = False
            try:
                serial = owner.connect_headset(*target)
                prepared = True
                self._emit(None, 'headset_ready', (owner, serial))
                while not owner.cancel.wait(1.0):
                    owner._check_headset_alive()
            except Cancelled:
                pass
            except Exception as exc:
                if not prepared or not owner.cancel.is_set():
                    error = f'头显连接失败：{exc}'
                    if prepared:
                        self._emit(None, 'headset_lost', (owner, error))
                        # A running robot session stops before the owner releases USB.
                        owner.cancel.wait()
            finally:
                try:
                    owner.disconnect_headset()
                except Exception as exc:
                    error = f'{error} 头显清理失败：{exc}'.strip()
                self._emit(None, 'headset_closed', (owner, error))

        threading.Thread(target=connect, name='vr-console-headset', daemon=False).start()

    def _headset_event(self, kind, owner, value):
        if owner is not self.headset_owner:
            return
        if kind == 'headset_lost':
            self._stop_headset(f'头显连接丢失：{value}')
            self.headset_status.set(value)
        elif kind == 'headset_ready':
            if self.headset_phase != 'connecting':
                return
            self.headset_phase = 'ready'
            self.connected_serial = value
            self._show_connected_transport()
        else:
            self.headset_owner = self.headset_target = None
            self.headset_phase = ''
            self.connected_serial = ''
            self.headset_status.set(value or '头显已断开')
            if not self.closing:
                self._scan_usb(quiet=True)
        status = self.headset_status.get()
        self._log(status + '\n')
        self._record_event(status)
        self._device_hint()
        self._refresh_controls()

    def _model_changed(self, *_):
        self.auto_family = ''
        self._selection_changed()

    def _selection_changed(self, *_):
        transport = CONNECTION_LABELS[self.connection.get()]
        changed = self.last_transport and transport != self.last_transport
        if changed:
            self.serial.set('')
            self._cancel_usb_scan()
            self.usb_devices, self.usb_error = None, ''
        self.last_transport = transport
        label = 'ADB 序列号' if transport == 'usb' else '无线 ADB 地址'
        if transport == 'wifi' and device_family(self._model_key()) == 'pico':
            label += '（可选）'
        self.serial_label.configure(text=label)
        for label, button in self.mode_buttons.items():
            button.configure(style='Mode.Selected.TButton' if self.mode.get() == label
                             else 'Mode.TButton')
        if not self.usb_visible or changed:
            self.usb_visible = True
            self.usb_panel.grid()
            self._scan_usb()
        self._show_usb_devices()
        mode = MODE_LABELS[self.mode.get()]
        simulation = mode == 'simulation'
        self.mode_badge.configure(text='仿真模式' if simulation else '真机模式',
                                  style=('SimBadge.TLabel' if simulation
                                         else 'HardwareBadge.TLabel'))
        if simulation:
            self.mode_note.set('仿真无需 START。松开手柄控制键约 0.3 秒后即可跟随虚拟机器人。')
        else:
            self.mode_note.set('启动检查会使能电机并进入零力矩。扶稳双臂，先核对 RViz 与实物姿态，'
                               '再松开手柄按键并点 START。停止跟随后进入阻尼，双臂可能缓慢下垂。')
        for widget, visible in ((self.simulation_controls, simulation),
                                (self.hardware_controls, not simulation),
                                (self.hardware_panel, not simulation), (self.ports_panel, not simulation),
                                (self.can_panel, not simulation),
                                (self.calibration_panel, not simulation),
                                (self.buttons['damp'], not simulation)):
            widget.grid() if visible else widget.grid_remove()
        self.viewer_number.configure(text='02' if simulation else '04')
        self.viewer_title.configure(text='开启 RViz 仿真' if simulation else '开启 RViz / 检查')
        self.buttons['stop'].grid(row=0, column=1 if simulation else 3, columnspan=3 if simulation else 1)
        self._arrange_run(simulation)
        self._layout_shell(*self._layout_size, force=True)
        self._device_hint()
        self._refresh_controls()

    def _show_connected_transport(self):
        pico = device_family(self._model_key()) == 'pico'
        wifi = CONNECTION_LABELS[self.connection.get()] == 'wifi'
        if pico and self.connected_serial:
            transport = '无线 ADB' if wifi else 'USB'
            text = (f'{transport} 已连接 {self.connected_serial} · ADB/63901 隧道已就绪。'
                    '请在头显应用填 127.0.0.1 并点 Connect。')
        elif pico and wifi:
            address = getattr(self.headset_owner, 'lan_address', '') or '电脑的局域网 IP'
            text = f'原生局域网 · PC-Service 已准备。请在头显应用填 {address} 并点 Connect。'
        else:
            text = f'{self.connection.get()} 已连接 {self.connected_serial} · 头显应用已准备。'
        self.headset_status.set(text + ' 追踪数据在开启仿真或遥操后检查。')

    def _device_hint(self):
        transport = CONNECTION_LABELS[self.connection.get()]
        if device_family(self._model_key()) == 'pico':
            if transport == 'usb' or (self.headset_phase == 'ready' and self.connected_serial):
                host = '填 127.0.0.1 并点 Connect'
            elif self.headset_phase == 'ready':
                host = '填电脑局域网 IP 并点 Connect'
            else:
                host = '无线 ADB 填 127.0.0.1，原生局域网填电脑 IP，然后点 Connect'
            device = f'PICO：{host}，打开 Head / Controller / Send，关闭 Switch w/ A Button。'
        else:
            device = ('Quest：首次使用请通过 USB 授权调试。' if transport == 'usb' else
                      'Quest Wi-Fi：电脑与头显接入同一局域网；首次无线连接可先插 USB。')
        if self._compact_hint:
            # Dense layouts (600x400, 200% on a small display) keep one
            # concise instruction block so the run-mode row stays reachable.
            self.hint.set(device.split('，')[0] + '。'
                          '\n左 X / 右 A 跟随，Trigger 开爪，Grip 合爪。')
            return
        self.hint.set(device + '\n左 X / 右 A 按住跟随，松开保持。左 Y / 右 B 分侧回零。'
                               '\nTrigger 开爪，Grip 合爪。')

    def _options(self, validate=True):
        method = CALIBRATION_METHOD_LABELS.get(self.calibration_method.get())
        if method is None:
            raise ValueError('请选择 II-pose 快速或 T-pose 完整标定')
        options = SessionOptions(
            mode=MODE_LABELS[self.mode.get()], connection=CONNECTION_LABELS[self.connection.get()],
            robot_mode=self.robot_mode.get(), hardware_config=self.hardware.get().strip(),
            calibration_file=self.calibration.get().strip(), rviz=self.rviz.get(),
            device=self._model_key(), serial=self.serial.get().strip(),
            parameters={key: var.get().strip() for key, var in self.parameters.items()},
            calibration_method=method, ik_backend=IK_LABELS[self.ik.get()],
        )
        return validate_options(options, ROOT) if validate else options

    def _profile_data(self):
        # Save parameters even before the robot has been calibrated.
        options = self._options(validate=False)
        checked = validate_options(SessionOptions(parameters=options.parameters), ROOT)
        data = asdict(options)
        data['parameters'] = checked.parameters
        data.update(device=self._model_key(), serial=self.serial.get().strip())
        return data

    def _apply_profile(self, data):
        # Opening any profile always starts in simulation; selecting hardware is explicit.
        self.mode.set(next(iter(MODE_LABELS)))
        model = data.get('device', 'pico')
        self.device.set(MODEL_LABELS[{'pico': 'pico5', 'quest': 'quest3'}.get(model, model)])
        self.auto_family = model if model in ('pico', 'quest') else ''
        self.connection.set(next(label for label, value in CONNECTION_LABELS.items()
                                 if value == data.get('connection', 'usb')))
        self.serial.set(data.get('serial', ''))
        self.robot_mode.set(data.get('robot_mode', 'arms_grippers'))
        self.calibration_method.set(next(
            label for label, method in CALIBRATION_METHOD_LABELS.items()
            if method == data.get('calibration_method', 'ii_pose')))
        self._calibration_method_changed()
        for key, variable in (('hardware_config', self.hardware),
                              ('calibration_file', self.calibration), ('rviz', self.rviz)):
            if key in data:
                variable.set(data[key])
        self.ik.set(next(k for k, v in IK_LABELS.items() if v == data.get('ik_backend', 'lite_differential')))
        values = data.get('parameters', {})
        for field in PARAMETER_FIELDS:
            self.parameters[field.key].set(str(values.get(field.key, field.default)))

    def choose_yaml(self, variable):
        path = filedialog.askopenfilename(parent=self.root, title='选择 ROS YAML',
                                          filetypes=[('YAML', '*.yaml *.yml')])
        if path:
            variable.set(path)

    def save(self):
        try:
            save_profile(self._profile_data(), self.profile_path)
            self._log(f'参数已保存：{self.profile_path}；下次开启生效。\n')
        except (OSError, ValueError, TypeError) as exc:
            messagebox.showerror('参数未保存', str(exc), parent=self.root)

    def import_profile(self):
        path = filedialog.askopenfilename(parent=self.root, title='导入 ROS GUI 参数档',
                                          filetypes=[('JSON', '*.json')])
        if path:
            try:
                self._apply_profile(load_profile(Path(path)))
            except (ValueError, OSError, TypeError) as exc:
                messagebox.showerror('参数档无效', str(exc), parent=self.root)

    def export_profile(self):
        path = filedialog.asksaveasfilename(
            parent=self.root, title='另存 GUI 参数档', defaultextension='.json',
            filetypes=[('JSON', '*.json')])
        if path:
            try:
                save_profile(self._profile_data(), Path(path))
            except (ValueError, OSError, TypeError) as exc:
                messagebox.showerror('参数未保存', str(exc), parent=self.root)

    def defaults(self):
        for field in PARAMETER_FIELDS:
            self.parameters[field.key].set(str(field.default))

    def fast_simulation(self):
        for field in PARAMETER_FIELDS:
            if field.key.startswith('simulation_'):
                self.parameters[field.key].set(str(field.default))
        self._log('已应用仿真快速参数；保存后在下次开启时生效。\n')

    def match_hardware_follow(self):
        try:
            options = SessionOptions(parameters={
                key: variable.get() for key, variable in self.parameters.items()})
            values = validate_options(options, ROOT).parameters
        except (ValueError, TypeError) as exc:
            messagebox.showerror('跟随参数未同步', str(exc), parent=self.root)
            return
        for source, target in (
                ('simulation_max_joint_speed', 'max_joint_speed'),
                ('simulation_filter_tau_s', 'filter_tau_s'),
                ('simulation_max_translation_speed', 'max_translation_speed'),
                ('simulation_max_rotation_speed', 'max_rotation_speed')):
            if source in values and target in self.parameters:
                self.parameters[target].set(str(values[source]))
        self._log('已同步真机跟随速度、平滑与末端速度；回零限速和电机增益保持原值。'
                  '保存后在下次开启时生效。\n')

    def _emit(self, token, kind, value):
        event = (token, kind, value)
        try:
            self.events.put_nowait(event)
        except queue.Full:
            if kind != 'log':
                try:
                    self.events.get_nowait()
                    self.events.put_nowait(event)
                except (queue.Empty, queue.Full):
                    pass

    def _begin(self, task, factory, operation):
        if self.closing or self.worker is not None:
            return
        self._cancel_usb_scan()
        self.generation += 1
        self.rviz_pid = None
        token = self.generation
        self.last_error, self.prompt = '', 'closed'
        self.stopping = False
        self.motion_ready = False
        self.motion_blocked = False
        self.task = task
        self.active_mode = MODE_LABELS[self.mode.get()]
        if task == 'calibration':
            self.calibration_status = 'running'
            self.calibration_progress = None
            self.calibration_result = None
            self.calibration_grippers = None
            self.calibration_done_text = ''
        if task == 'scan':
            self.scan_result = None
        if task == 'teleop' and not self.headset_owner:
            self.headset_status.set('头显连接由当前遥操会话管理，请查看会话状态。')
        self.session = factory(emit=lambda kind, text: self._emit(token, kind, text))
        current = self.session
        self.status.set('正在准备，请查看日志……')

        def run():
            try:
                operation(current)
            except Exception as exc:
                self._emit(token, 'error', str(exc))

        self.worker = threading.Thread(target=run, name='vr-console-session', daemon=False)
        self.worker.start()
        self._refresh_controls()

    def _startup_error(self, title, context, error):
        """Keep a rejected start visible after the modal dialog is dismissed."""
        text = f'{context}：{error}'
        self.last_error = text
        self.motion_ready = False
        self.motion_blocked = True
        self.status.set(text)
        self._log(text + '\n')
        self._record_event(text)
        self._refresh_controls()
        messagebox.showerror(title, text, parent=self.root)

    def start(self):
        if (self.closing or self.worker is not None
                or self.headset_phase in ('connecting', 'disconnecting')):
            return
        try:
            options = self._options()
            device, serial = self._model_key(), self.serial.get().strip()
            save_profile(self._profile_data(), self.profile_path)
            prepared = {'headset': self.headset_owner} if self.headset_phase == 'ready' else {}
            self._begin('teleop', Session,
                        lambda s: s.run(device, serial=serial, options=options, **prepared))
        except (OSError, ValueError, RuntimeError, TypeError) as exc:
            context = ('启动检查失败，真机连接未开始' if
                       MODE_LABELS[self.mode.get()] == 'hardware' else '启动检查失败，仿真未开始')
            self._startup_error('无法开启遥操', context, exc)

    def start_calibration(self):
        self._start_calibration_session()

    def start_gripper_calibration(self):
        """Advanced maintenance entry; the main page has no gripper button."""
        self._start_calibration_session(grippers=True)

    def _start_calibration_session(self, *, grippers=False):
        if self.closing or self.worker is not None:
            return
        from vr_robot_tools import CalibrationSession
        try:
            options = self._options(validate=False)
            if options.mode != 'hardware':
                raise ValueError('请先选择真机模式，再开始机器人标定。')
            if grippers and options.robot_mode == 'arms':
                raise ValueError('仅双臂模式不提供夹爪标定，请选择 arms_grippers。')
            save_profile(self._profile_data(), self.profile_path)
            group = 'grippers' if grippers else 'all'
            self.calibration_group = group
            self.calibration_auto_save = True

            def operation(session):
                return session.run(options, joint_group=group, auto_save=True)

            self._begin('calibration', CalibrationSession, operation)
        except (OSError, ValueError, RuntimeError, TypeError) as exc:
            self._startup_error('无法开始标定', '启动检查失败，标定未开始且未保存', exc)

    def refresh_ports(self):
        from vr_can import list_can_ports, resolve_can_config
        from vr_profile import load_hardware_config
        try:
            ports = list_can_ports()
            choices = [port['name'] for port in ports]
            for combo in self.port_combos:
                combo.configure(values=choices)
            config = load_hardware_config(self.hardware.get(), self.robot_mode.get())
            buses = resolve_can_config(config, ports)['buses']
            for side, variable in (('left', self.port_left), ('right', self.port_right)):
                chosen = buses['can_interface_' + side]
                if buses.get(side + '_can_serial') or variable.get() not in choices:
                    variable.set(chosen if chosen in choices else '')
            self.port_info.set('  ·  '.join(
                p['name'] + ' / ' + (p['serial'] or '无 USB 串号') for p in ports) or '未检测到 CAN 接口。')
        except (OSError, ValueError, RuntimeError) as exc:
            self.port_info.set(str(exc))

    def bind_ports(self):
        from vr_can import bind_can_ports
        try:
            path = bind_can_ports(self.hardware.get(), self.port_left.get(), self.port_right.get(),
                                  ROOT / 'lite_config/can_ports.yaml')
            self.hardware.set(str(path))
            save_profile(self._profile_data(), self.profile_path)
            self.refresh_ports()
            self.port_info.set(f'已记录左 {self.port_left.get()}、右 {self.port_right.get()}。'
                               + self.port_info.get())
        except (OSError, ValueError, RuntimeError) as exc:
            self.port_info.set(str(exc))

    def scan_motors(self):
        if self.closing or self.worker is not None or MODE_LABELS[self.mode.get()] != 'hardware':
            return
        from vr_robot_tools import ScanSession
        try:
            options = self._options(validate=False)
            self._begin('scan', ScanSession, lambda s: s.run(options))
        except (OSError, ValueError, RuntimeError) as exc:
            self._startup_error('扫描电机', '扫描未开始', exc)

    def start_can(self):
        if self.closing or self.worker is not None:
            return
        from vr_robot_tools import CanSession
        try:
            options = self._options(validate=False)
            self._begin('can', CanSession, lambda s: s.run(options))
        except (OSError, ValueError, RuntimeError, TypeError) as exc:
            self._startup_error('无法检查 CAN', '启动检查失败，CAN 准备未开始', exc)

    def send_calibration(self, value=None):
        if self.task != 'calibration' or self.session is None or self.stopping or self.closing:
            return
        if self.prompt not in ('pose_ready', 'gripper_sampling', 'sampling', 'menu', 'can_ids'):
            return
        if self.session.control(self.calibration_input.get() if value is None else value):
            self.calibration_input.set('')
            self.prompt = 'waiting'
            self._refresh_calibration_controls()

    def control(self, action):
        if self.session is not None and action in available_actions(
                self.active_mode, self.task, self.worker is not None,
                self.closing or self.stopping, motion_ready=self.motion_ready):
            self.session.control(action)

    def stop(self, reason='GUI 停止全部'):
        self.motion_ready = False
        self.motion_blocked = True
        if self.session is not None:
            self.stopping = True
            self.session.stop(reason)
            self.status.set(self.last_error or '正在停止并回收本次进程……')
            for button in self.buttons.values():
                button.configure(state='disabled')
            self.prompt = 'closed'
            self._refresh_calibration_controls()
        else:
            self._stop_headset(reason)

    def close(self, reason='GUI 关闭控制台'):
        if self.closing:
            return
        self.closing = True
        self._cancel_usb_scan()
        self.stop(reason)
        self._refresh_controls()

    def _refresh_controls(self):
        active = self.worker is not None
        idle = not active and not self.closing
        for widget, state in self.editors:
            widget.configure(state=state if idle else 'disabled')
        pending = self.headset_phase in ('connecting', 'disconnecting')
        self.usb_refresh.configure(state='normal' if idle and self.usb_visible and
                                   not self.usb_scan and not pending else 'disabled')
        self.connect_button.configure(
            text={'connecting': '取消连接', 'ready': '断开头显',
                  'disconnecting': '正在断开'}.get(self.headset_phase, '连接头显'),
            state='normal' if idle and self.headset_phase != 'disconnecting' else 'disabled')
        self.start_button.configure(state='normal' if idle and not pending else 'disabled')
        for name, button in self.buttons.items():
            if name == 'show_rviz':
                button.configure(state='normal' if self._can_show_rviz() else 'disabled')
                continue
            allowed = available_actions(
                self.active_mode, self.task, active, self.closing or self.stopping,
                motion_ready=self.motion_ready)
            button.configure(state='normal' if name in allowed else 'disabled')
        if idle and self.headset_phase in ('ready', 'connecting'):
            self.buttons['stop'].configure(state='normal')
        hardware = MODE_LABELS[self.mode.get()] == 'hardware'
        for button in (self.can_button, self.scan_motors_button, self.calibrate_button):
            button.configure(state='normal' if idle and hardware else 'disabled')
        self._refresh_calibration_controls()
        self._place_scan_result()

    def _can_show_rviz(self):
        return (self.rviz_pid is not None and self.task == 'teleop' and self.worker is not None
                and self.worker.is_alive() and not (self.stopping or self.closing
                                                    or self.motion_blocked))

    def _show_rviz(self):
        if not self._can_show_rviz():
            return
        try:
            show_rviz_window(self.rviz_pid)
        except Exception as exc:
            self._log(f'显示 RViz 失败：{exc}\n')

    def _refresh_calibration_controls(self):
        active = (self.worker is not None and self.task == 'calibration'
                  and not self.closing and not self.stopping)
        if active:
            self.calibration_prompt_label.grid()
        else:
            self.calibration_prompt_label.grid_remove()
        if active and self.prompt == 'menu':
            self.calibration_menu.grid()
        else:
            self.calibration_menu.grid_remove()
        if active and self.prompt == 'can_ids':
            self.calibration_expert.grid()
        else:
            self.calibration_expert.grid_remove()
        for name, button in self.calibration_buttons.items():
            phase_action = name in ('pose_ready', 'gripper_sampling', 'sampling')
            enabled = active and self.prompt == (name if phase_action else 'menu')
            if name == 'grippers' and self.robot_mode.get() == 'arms':
                enabled = False
            button.configure(state='normal' if enabled else 'disabled')
            if phase_action:
                # All phase buttons share one grid cell, so exactly one may be
                # mapped at a time; when idle show the method's placeholder.
                default = ('pose_ready' if CALIBRATION_METHOD_LABELS.get(
                    self.calibration_method.get()) == 'ii_pose' else 'sampling')
                visible = self.prompt == name if active else name == default
            else:
                visible = active and self.prompt == 'menu'
            button.grid() if visible else button.grid_remove()
        self.calibration_buttons['gripper_sampling'].configure(
            text='只采闭合端并保存' if self.calibration_group == 'grippers'
            else '夹爪已合闭，采集')
        enabled = active and self.prompt == 'can_ids'
        for widget in (self.calibration_entry, self.calibration_send):
            widget.configure(state='normal' if enabled else 'disabled')
        for widget in (self.calibration_input_label, self.calibration_entry,
                       self.calibration_send):
            widget.grid() if enabled else widget.grid_remove()
        self.prompt_status.set(self._calibration_prompt_text())
        self._place_calibration_stage()

    def _calibration_prompt_text(self):
        active = self._calibration_active()
        if not active:
            return '未在标定'
        phase = {
            'pose_ready': '快速标定：双臂自然下垂、双肘伸直、肩腕对准实体中立标记后，'
                          '点“确认零位并采集”，稳定采集 1 秒。',
            'waiting': '正在采集或处理，请保持姿态并等待；此阶段不接受输入。',
            'gripper_sampling': '夹爪闭合端：把两个夹爪轻合到机械全闭端并保持静止，'
                                '再点“夹爪已合闭，采集”；全开端按名义 330° 推算。',
            'sampling': '完整标定：逐关节手动扫到两端机械限位（≥理论行程 95%），'
                        '夹爪从微张轻合到闭合端，完成后点“完成扫描并保存”。',
            'menu': '采样已冻结：选择保存范围，或重新采集。',
            'can_ids': '请输入逗号分隔的 CAN ID；空白仅返回保存菜单，不写入文件。',
        }.get(self.prompt, '等待标定提示')
        progress = self.calibration_progress
        # On the 600x400 minimum the detached stage row does not fit; keep the
        # stage readable by prefixing the prompt line instead.
        if (self._calibration_display() == 'minimal' and isinstance(progress, dict)
                and progress.get('label')):
            return (f"阶段 {progress.get('step')}/{progress.get('total')} "
                    f"{progress['label']}：{phase}")
        return phase

    def _handle_calibration_progress(self, payload):
        """Mirror the reference progress line while keeping the log readable."""
        if not isinstance(payload, dict):
            return
        self.calibration_progress = payload
        label, detail = str(payload.get('label') or ''), str(payload.get('detail') or '')
        if label:
            progress = f"阶段 {payload.get('step')}/{payload.get('total')} {label}"
            if detail:
                self._log(f'{progress}：{detail}\n')
            self._record_event(f'{progress}：{detail}' if detail else progress)
        self._refresh_calibration_controls()

    def _handle_calibration_result(self, payload):
        if not isinstance(payload, dict):
            return
        self.calibration_result = payload
        states = {'ok': '[通过]', 'failed': '[未通过]', 'missing': '[未通过]',
                  'preserved': '[保留]', 'preserved-missing': '[保留]',
                  'preserved-invalid': '[保留未核对]'}
        lines = []
        for row in payload.get('axis') or []:
            if not isinstance(row, dict):
                continue
            state = states.get(row.get('state'), '[?]')
            lines.append(f"  {row.get('name', '?')}: {state} {row.get('detail', '')}")
        if lines:
            self._log('\n'.join(lines) + '\n')
        message = str(payload.get('message') or '')
        if message:
            self._record_event(message)
        note = GRIPPER_MODE_NOTES.get(payload.get('gripper_mode'))
        if note:
            self._log(note + '\n')
            self._record_event(note)
        self._refresh_calibration_controls()

    def _handle_scan_result(self, payload):
        if not isinstance(payload, dict):
            return
        self.scan_result = payload
        summary = [str(line) for line in payload.get('summary') or []]
        if summary:
            self._log('\n'.join(summary) + '\n')
            for line in summary:
                self._record_event(line)
        self._place_scan_result()

    def _log(self, text):
        self.log.configure(state='normal')
        self.log.insert('end', text)
        if int(self.log.index('end-1c').split('.')[0]) > 1800:
            self.log.delete('1.0', 'end-1800l')
        self.log.see('end')
        self.log.configure(state='disabled')

    def clear_log(self):
        self.log.configure(state='normal')
        self.log.delete('1.0', 'end')
        self.log.configure(state='disabled')

    def open_manual(self):
        self._open_text('操作手册', Path(__file__).resolve().parents[1] / 'README.md')

    def _open_text(self, title, path):
        window = tk.Toplevel(self.root)
        window.title(f'{STUDIO_NAME} · {title}')
        width = min(self._px(900), self.root.winfo_screenwidth() - self._px(32))
        height = min(self._px(700), self.root.winfo_screenheight() - self._px(64))
        window.geometry(f'{width}x{height}')
        text = ScrolledText(window, wrap='word', font='TkTextFont')
        text.pack(fill='both', expand=True)
        try:
            text.insert('end', path.read_text('utf-8'))
        except OSError as exc:
            text.insert('end', str(exc))
        text.configure(state='disabled')

    def poll(self):
        lines = []
        for _ in range(400):
            try:
                token, kind, text = self.events.get_nowait()
            except queue.Empty:
                break
            if kind in ('headset_ready', 'headset_lost', 'headset_closed'):
                self._headset_event(kind, *text)
                continue
            if token != self.generation:
                continue
            if kind == 'rviz_pid':
                self.rviz_pid = text if type(text) is int and text > 0 else None
                if not self._can_show_rviz():
                    self.rviz_pid = None
                self._refresh_controls()
                continue
            if kind == 'usb_devices':
                scan, devices, error = text
                if self.usb_scan is scan and not self.closing:
                    self.usb_scan = None
                    self.usb_devices, self.usb_error = devices, error
                    self._show_usb_devices()
                    if self.headset_phase == 'ready' and self.connected_serial:
                        online = any(d.serial == self.connected_serial and d.state == 'device'
                                     for d in devices)
                        if error or not online:
                            self.headset_status.set(f'ADB 连接待恢复 · {self.connected_serial}')
                        else:
                            self._show_connected_transport()
                    self._refresh_controls()
                continue
            if kind == 'motion_ready':
                self.motion_ready = (text is True and self.worker is not None
                                     and self.task == 'teleop' and self.active_mode == 'hardware'
                                     and not (self.closing or self.stopping
                                              or self.motion_blocked))
                self._refresh_controls()
                continue
            if kind == 'calibration_prompt':
                self.prompt = str(text)
                self._refresh_calibration_controls()
                continue
            if kind == 'calibration_progress':
                self._handle_calibration_progress(text)
                continue
            if kind == 'calibration_grippers':
                self.calibration_grippers = text if isinstance(text, dict) else None
                self._refresh_calibration_controls()
                continue
            if kind == 'calibration_result':
                self._handle_calibration_result(text)
                continue
            if kind == 'scan_result':
                self._handle_scan_result(text)
                continue
            if kind == 'error':
                self.last_error = (str(text) if not self.last_error
                                   else self.last_error + '；' + str(text))
            if kind in ('error', 'done'):
                self.rviz_pid = None
                self.motion_ready = False
                self.motion_blocked = True
                self._refresh_controls()
            if kind == 'done' and self.task == 'can':
                text = str(text) + ' 本操作未进行机器人标定。'
            if kind == 'done' and self.task == 'calibration':
                self.calibration_done_text = str(text)
                if (self.calibration_result or {}).get('ok') is True:
                    self.calibration_status = 'succeeded'
                elif self.stopping:
                    self.calibration_status = 'interrupted'
                else:
                    self.calibration_status = 'failed'
                # Hide the stage/progress and show the outcome line immediately;
                # the worker cleanup below only repeats this refresh.
                self._refresh_calibration_controls()
            if kind in ('stage', 'error', 'done'):
                self._record_event(text)
            if kind in ('stage', 'status', 'error', 'done') and not self.closing:
                if kind == 'done' and self.task in ('calibration', 'can', 'scan'):
                    # Show cleanup/save outcome without erasing its failure
                    # cause. CAN preparation is never a calibration success.
                    reason = f' 原因：{self.last_error}' if self.last_error else ''
                    self.status.set(str(text) + reason)
                else:
                    self.status.set(self.last_error or str(text))
            if kind == 'status':
                continue
            # Calibration chunks include prompts without a trailing newline.
            lines.append(str(text) if kind == 'console' else str(text).rstrip('\n') + '\n')
        if lines:
            self._log(''.join(lines))
        if self.worker is not None and not self.worker.is_alive():
            self.worker.join()
            self.worker = self.session = None
            if self.task == 'calibration' and self.calibration_status == 'running':
                self.calibration_status = 'failed'
            self.rviz_pid = None
            if self.task == 'teleop' and not self.headset_owner:
                self.headset_status.set('遥操会话已结束')
            if self.stopping or self.closing:
                self._stop_headset()
            self.motion_ready = False
            self.motion_blocked = True
            self.prompt = 'closed'
            self._refresh_controls()
        if self.closing and self.worker is None:
            self._stop_headset()
            if not self.headset_owner:
                self.root.destroy()
                return
        self.root.after(80, self.poll)


def graphical(serial=''):
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        import sys
        print(f'无法打开图形窗口：{exc}\n'
              '请在桌面会话运行 ./start_vr.sh；终端仿真可运行 ./start_vr.sh pico / quest。',
              file=sys.stderr)
        return 2
    gui = TeleopGui(root, serial)

    def stop_on_signal(signum, frame):
        gui.close(f'收到退出信号 {signal.Signals(signum).name}')

    previous = {sig: signal.signal(sig, stop_on_signal)
                for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        root.mainloop()
    finally:
        if gui.session is not None:
            gui.session.stop('GUI 主循环退出')
        if gui.worker is not None:
            gui.worker.join()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    return 0
