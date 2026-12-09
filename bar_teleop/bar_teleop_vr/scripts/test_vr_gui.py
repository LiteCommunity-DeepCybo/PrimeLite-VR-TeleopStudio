"""Exercise console workflows with a display-free Tk adapter and no external I/O."""

from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import vr_gui as gui
from vr_theme import configure_display_scale
from vr_session import Device, SetupError


class Variable:
    def __init__(self, value=None):
        self.value = value
        self.callbacks = []

    def get(self):
        return self.value

    def set(self, value):  # noqa: A003 - mirrors Tk's Variable API
        self.value = value
        for callback in self.callbacks:
            callback()

    def trace_add(self, _, callback):
        self.callbacks.append(callback)


class Widget:
    def __init__(self, *args, **kwargs):
        self.parent = args[0] if args else None
        self.grid_options = {}
        self.pack_options = {}
        self.tabs = []
        self.bindings = {}
        self.options = kwargs
        self.text = ''
        self.tag_calls = []
        self.destroyed = False
        self.visible = True

    def grid(self, *args, **kwargs):
        self.visible = True
        self.grid_options.update(kwargs)

    def pack(self, **kwargs):
        self.pack_options.update(kwargs)

    def add(self, child, **kwargs):
        self.tabs.append((child, kwargs))

    def select(self, child):
        self.selected = child
        for callback in self.bindings.get('<<NotebookTabChanged>>', []):
            callback()

    def tab(self, index, option):
        assert index == 'current'
        return next(options[option] for child, options in self.tabs if child is self.selected)

    def bind(self, event, callback, add=None):
        if add != '+':
            self.bindings[event] = []
        self.bindings.setdefault(event, []).append(callback)

    def grid_remove(self):
        self.visible = False

    def configure(self, **kwargs):
        self.options.update(kwargs)

    def insert(self, _, text):
        self.text += text

    def tag_add(self, tag, start, end):
        self.tag_calls.append((tag, start, end))

    def delete(self, *_):
        self.text = ''

    def index(self, *_):
        return '1.0'

    def destroy(self):
        self.destroyed = True

    def winfo_screenwidth(self):
        return 1280

    def winfo_width(self):
        return 960

    def winfo_screenheight(self):
        return 800

    def __getattr__(self, name):
        if name in ('pack', 'grid', 'bind', 'columnconfigure', 'create_window', 'yview',
                    'yview_moveto', 'set', 'bbox', 'itemconfigure', 'see', 'add', 'title',
                    'geometry', 'minsize', 'after', 'protocol', 'rowconfigure',
                    'grid_propagate', 'pack_forget', 'tag_configure', 'mark_set',
                    'tag_remove'):
            return lambda *args, **kwargs: None
        raise AttributeError(name)


class Worker:
    def __init__(self, target, **_):
        self.target = target
        self.alive = False

    def start(self):
        self.alive = True

    def is_alive(self):
        return self.alive

    def join(self):
        self.alive = False


class DisplayScaleTest(unittest.TestCase):
    def test_xft_and_tk_dpi_are_never_multiplied(self):
        root = Mock()
        root.tk.call.return_value = 'x11'
        for reported in (96, 192):
            root.winfo_fpixels.return_value = reported
            with patch('vr_theme.subprocess.check_output', return_value=b'192\n'):
                self.assertEqual(configure_display_scale(root), 2.0)
                root.tk.call.assert_called_with('tk', 'scaling', 192 / 72)

    def test_missing_or_invalid_desktop_setting_uses_tk_dpi(self):
        root = Mock()
        root.winfo_fpixels.return_value = 144
        root.tk.call.return_value = 'x11'
        for outcome in (FileNotFoundError(), b'', b'NaN'):
            with patch('vr_theme.subprocess.check_output', side_effect=[outcome]):
                self.assertEqual(configure_display_scale(root), 1.5)
                root.tk.call.assert_called_with('tk', 'windowingsystem')


class RvizWindowTest(unittest.TestCase):
    def setUp(self):
        gdk, x11, glib, wnck = (Mock() for _ in range(4))
        modules = SimpleNamespace(Gdk=gdk, GdkX11=x11, GLib=glib, Wnck=wnck)
        patcher = patch.dict('sys.modules', {'gi': Mock(), 'gi.repository': modules})
        patcher.start()
        self.addCleanup(patcher.stop)
        self.display = gdk.Display.get_default.return_value
        x11.X11Display = type(self.display)
        self.gdk = gdk
        gdk.init_check.return_value = (True, [])
        gdk.EventMask.PROPERTY_CHANGE_MASK = 1
        self.display.get_default_group.return_value.get_events.return_value = 0
        x11.x11_get_server_time.return_value = 4321
        glib.MainContext.default.return_value.iteration.return_value = False
        self.screen = wnck.Screen.get_default.return_value
        wnck.WindowType.NORMAL = 'normal'
        self.ours, self.other, self.splash = (Mock() for _ in range(3))
        for window, pid, kind in ((self.ours, 101, 'normal'), (self.other, 102, 'normal'),
                                  (self.splash, 101, 'splash')):
            window.get_pid.return_value = pid
            window.get_window_type.return_value = kind
            window.is_skip_tasklist.return_value = False
        self.screen.get_windows.return_value = [self.other, self.splash, self.ours]

    def test_only_selected_process_main_window_is_unminimized_and_activated(self):
        self.ours.is_minimized.return_value = True
        gui.show_rviz_window(101)
        self.ours.get_workspace.return_value.activate.assert_called_once_with(4321)
        self.ours.unminimize.assert_called_once_with(4321)
        self.ours.activate.assert_called_once_with(4321)
        self.other.activate.assert_not_called()
        self.splash.activate.assert_not_called()
        self.ours.get_workspace.return_value = self.screen.get_active_workspace.return_value
        self.ours.is_minimized.return_value = False
        gui.show_rviz_window(101)
        self.assertEqual(self.ours.unminimize.call_count, 1)
        self.assertEqual(self.ours.activate.call_count, 2)
        self.screen.get_active_workspace.return_value.activate.assert_not_called()

    def test_missing_window_or_native_wayland_offers_desktop_fallback(self):
        with self.assertRaisesRegex(RuntimeError, '桌面概览'):
            gui.show_rviz_window(999)
        self.other.activate.assert_not_called()
        self.gdk.Display.get_default.return_value = object()
        with self.assertRaisesRegex(RuntimeError, 'Wayland'):
            gui.show_rviz_window(101)
        self.ours.activate.assert_not_called()


class GuiTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.start_patch('ROOT', Path(temporary.name))
        for name in ('StringVar', 'BooleanVar'):
            self.start_patch('tk.' + name, Variable)
        self.start_patch('tk.Canvas', Widget)
        self.start_patch('tk.Text', Widget)
        self.start_patch('tk.Toplevel', Widget)
        self.start_patch('ScrolledText', Widget)
        for name in ('Frame', 'LabelFrame', 'Label', 'Panedwindow', 'Notebook', 'Button',
                     'Entry', 'Combobox', 'Checkbutton', 'Scrollbar', 'Progressbar'):
            self.start_patch('ttk.' + name, Widget)
        self.start_patch('threading.Thread', Worker)
        self.start_patch('configure_display_scale', Mock(return_value=1.0))
        self.start_patch('configure_theme')
        self.errors = self.start_patch('messagebox.showerror')
        self.root = Widget()
        self.app = gui.TeleopGui(self.root)

    def start_patch(self, name, value=None):
        patcher = patch('vr_gui.' + name, value) if value is not None else patch('vr_gui.' + name)
        result = patcher.start()
        self.addCleanup(patcher.stop)
        return result

    def test_show_rviz_belongs_to_one_live_session_and_preserves_motion_state(self):
        button = self.app.buttons['show_rviz']
        self.assertIs(button.parent, self.app.viewer_panel)
        self.assertEqual(button.options['state'], 'disabled')
        session = Mock()
        self.app._begin('teleop', lambda **_: session, lambda _: None)
        token = self.app.generation
        self.app._emit(token - 1, 'rviz_pid', 201)
        self.app._emit(token, 'rviz_pid', True)
        self.app.poll()
        self.assertIsNone(self.app.rviz_pid)
        self.app._emit(token, 'rviz_pid', 202)
        self.app.poll()
        self.assertEqual(button.options['state'], 'normal')
        status = self.app.status.get()
        with patch('vr_gui.show_rviz_window', side_effect=RuntimeError('请用桌面概览')) as activate:
            button.options['command']()
            activate.assert_called_once_with(202)
            self.assertIn('请用桌面概览', self.app.log.text)
            self.assertEqual(self.app.status.get(), status)
            session.control.assert_not_called()
            session.stop.assert_not_called()
            self.app._emit(token, 'rviz_pid', None)
            self.app.poll()
            self.assertEqual(button.options['state'], 'disabled')
            button.options['command']()
            self.app._emit(token, 'rviz_pid', 203)
            self.app.poll()
            self.app.stop()
            self.assertEqual(button.options['state'], 'disabled')
            button.options['command']()
            self.app._emit(token, 'rviz_pid', 203)
            self.app.worker.alive = False
            self.app.poll()
            self.assertIsNone(self.app.rviz_pid)
            self.assertEqual(activate.call_count, 1)

    def test_default_simulation_hides_hardware_actions(self):
        self.assertEqual(gui.MODE_LABELS[self.app.mode.get()], 'simulation')
        self.assertEqual(self.app.can_button.options['state'], 'disabled')
        self.assertEqual(self.app.calibrate_button.options['state'], 'disabled')
        self.assertEqual(self.app.start_button.options['state'], 'normal')
        self.assertTrue(self.app.simulation_controls.visible)
        self.assertFalse(self.app.hardware_controls.visible)
        self.assertFalse(self.app.hardware_panel.visible)
        self.assertFalse(self.app.can_panel.visible)
        self.assertFalse(self.app.calibration_panel.visible)
        self.assertFalse(self.app.buttons['damp'].visible)
        self.assertEqual(self.app.mode_badge.options['text'], '仿真模式')
        self.assertEqual(self.app.viewer_number.options['text'], '02')

    def test_version_badge_follows_subtitle_across_pages_and_modes(self):
        app = self.app
        self.assertEqual(app.version_label.options['text'], 'v2.2.0')
        self.assertIs(app.version_label.parent.parent, app.subtitle_label.parent)
        self.assertEqual(app.version_label.parent.pack_options['side'], 'left')
        self.assertEqual(app.nav_buttons['设备接入'].options['style'], 'Selected.Nav.TButton')
        for mode in gui.MODE_LABELS:
            app.mode.set(mode)
            for page in app.pages:
                app.nav_buttons[page].options['command']()
                selected = [name for name, button in app.nav_buttons.items()
                            if button.options['style'] == 'Selected.Nav.TButton']
                self.assertEqual(selected, [page])
                self.assertIs(app.version_label.parent.parent.parent.parent, app.header)

    def test_compact_digest_can_expand_and_docks_again_on_resize(self):
        app = self.app
        app._layout_shell(960)
        self.assertFalse(app.digest_body.visible)
        self.assertEqual(app.inspector.grid_options['row'], 1)
        app.digest_toggle.options['command']()
        self.assertTrue(app.digest_body.visible)
        self.assertEqual(app.digest_toggle.options['text'], '收起')
        app.digest_toggle.options['command']()
        app._layout_shell(1440)
        self.assertTrue(app.digest_body.visible)
        self.assertEqual(app.inspector.grid_options['column'], 2)

    def test_compact_layout_keeps_instructions_and_hero_picture_rule(self):
        app = self.app
        app.ui_scale = 2
        app._layout_shell(1920, 1100)
        self.assertTrue(app.digest_compact)
        self.assertFalse(app.workflow_title.visible)
        self.assertTrue(app.hint_label.visible)
        self.assertIsNone(app.hero_image)
        app._layout_shell(2880, 1650)
        self.assertFalse(app.digest_compact)
        self.assertTrue(app.workflow_title.visible)
        self.assertTrue(app.hint_label.visible)

    def test_dense_window_keeps_a_concise_hero_instruction(self):
        app = self.app
        app.ui_scale = 1
        app._layout_shell(600, 400)
        compact = app.hint.get()
        self.assertIn('填 127.0.0.1 并点 Connect', compact)
        self.assertIn('左 X / 右 A 跟随', compact)
        self.assertNotIn('左 Y / 右 B', compact)
        app._layout_shell(960, 700)
        full = app.hint.get()
        self.assertIn('左 Y / 右 B 分侧回零', full)
        self.assertIn('按住跟随，松开保持', full)

    def test_hero_has_no_fold_control_and_instructions_are_always_shown(self):
        app = self.app
        self.assertFalse(hasattr(app, 'hero_toggle'))
        self.assertFalse(hasattr(app, '_toggle_hero'))
        self.assertFalse(hasattr(app, 'hero_expanded'))
        app._layout_shell(1920, 1100)
        self.assertTrue(app.hint_label.visible)
        app._layout_shell(2880, 1650)
        self.assertTrue(app.hint_label.visible)

    def test_run_mode_choice_is_a_standalone_enlarged_row(self):
        app = self.app
        self.assertIs(app.mode_card.parent, app.mode_panel)
        self.assertIs(app.mode_panel.parent, app.hero.parent)
        self.assertEqual(app.mode_title.options['text'], '运行模式')
        for name, button in app.mode_buttons.items():
            self.assertIs(button.parent, app.mode_card)
            self.assertEqual(button.grid_options['sticky'], 'ew')
            expected = ('Mode.Selected.TButton' if app.mode.get() == name
                        else 'Mode.TButton')
            self.assertEqual(button.options['style'], expected)
            self.assertNotIn(button.parent, app.step_headings.values())
        app.mode.set('真机遥操（ROS）')
        self.assertEqual(app.mode_buttons['真机遥操（ROS）'].options['style'],
                         'Mode.Selected.TButton')
        self.assertEqual(app.mode_buttons['RViz 仿真（不连接机器人）'].options['style'],
                         'Mode.TButton')

    def test_read_only_log_can_select_all_without_leaving_disabled_state(self):
        app = self.app
        self.assertEqual(app.log.options['state'], 'disabled')
        self.assertEqual(app.log_select_button.options['text'], '全选')
        for event in ('<Control-a>', '<Control-A>'):
            self.assertEqual(app.log.bindings[event][-1](), 'break')
            self.assertEqual(app.log.tag_calls[-1], ('sel', '1.0', 'end-1c'))
        app.log_select_button.options['command']()
        self.assertEqual(app.log.tag_calls[-1], ('sel', '1.0', 'end-1c'))
        self.assertEqual(app.log.options['state'], 'disabled')

    def test_hardware_reflows_the_same_controls_in_the_scrollable_page(self):
        self.app.mode.set('真机遥操（ROS）')
        # The access page keeps one canvas form in both modes; the scrollbar
        # only appears when the cards no longer fit.
        self.assertTrue(self.app.device_scrolls)
        self.assertFalse(self.app.device_scrollbar_visible)
        self.assertFalse(self.app.hero.visible)
        steps = [self.app.workflow_steps[key]
                 for key in ('device', 'can', 'calibration', 'viewer')]
        self.assertTrue(all(step.parent is steps[0].parent for step in steps))
        self.app._resize_workflow(980)
        self.assertTrue(all(step.visible for step in steps))
        self.assertGreater(len({s.grid_options['column'] for s in steps}), 1)
        self.app._resize_workflow(600)
        self.assertIs(self.app.can_button.parent, steps[1])
        self.assertIs(self.app.start_button.parent, steps[3])
        self.assertEqual(self.app.viewer_number.options['text'], '04')
        self.assertIs(self.app.buttons['start'].parent.parent, self.app.stop_panel)
        self.assertEqual([options['text'] for _, options in self.app.notebook.tabs],
                         ['设备接入', '运行参数', '文件与配置', '全局日志'])
        self.app.mode.set('RViz 仿真（不连接机器人）')
        self.assertTrue(self.app.device_scrolls)
        self.assertTrue(self.app.hero.visible)

    def test_calibration_start_and_confirmation_stay_together_on_main_page(self):
        self.app.mode.set('真机遥操（ROS）')
        # One start action per the reference station; no separate gripper entry.
        self.assertFalse(hasattr(self.app, 'gripper_calibrate_button'))
        self.assertEqual(self.app.calibrate_button.options['text'], '开始标定')
        self.assertIs(self.app.calibrate_button.parent.parent, self.app.calibration_panel)
        for name in ('pose_ready', 'sampling', 'gripper_sampling'):
            finish = self.app.calibration_buttons[name]
            self.assertIs(finish.parent, self.app.calibrate_button.parent)
            self.assertEqual(finish.grid_options['row'],
                             self.app.calibrate_button.grid_options['row'])
            self.assertEqual((self.app.calibrate_button.grid_options['column'],
                              finish.grid_options['column']), (0, 1))
        self.assertFalse(self.app.calibration_prompt_label.visible)

    def test_stop_controls_are_pinned_outside_all_tabs(self):
        self.assertIs(self.app.stop_panel.parent, self.app.notebook.parent)
        self.assertEqual(self.app.stop_panel.pack_options['side'], 'bottom')
        for action in ('stop', 'damp'):
            self.assertIs(self.app.buttons[action].parent, self.app.stop_panel)
        self.assertEqual(self.app.buttons['stop'].grid_options['columnspan'], 3)
        self.app.mode.set('真机遥操（ROS）')
        self.assertTrue(self.app.buttons['damp'].visible)
        self.assertEqual(self.app.buttons['stop'].grid_options['columnspan'], 1)
        self.assertEqual([item.grid_options['row'] for item in
                          (self.app.hardware_controls, self.app.buttons['damp'],
                           self.app.buttons['stop'])], [0, 0, 0])

    def test_workflow_hints_wrap_inside_their_own_card(self):
        for width in (310, 600):
            event = SimpleNamespace(width=width)
            for label in self.app.workflow_wrap_labels:
                label.parent.bindings['<Configure>'][-1](event)
                self.assertGreater(label.options['wraplength'], width - 50)
                self.assertLess(label.options['wraplength'], width)

    def test_mode_is_visible_and_only_its_controls_are_shown(self):
        self.app.mode.set('真机遥操（ROS）')
        self.assertEqual(self.app.mode_badge.options['text'], '真机模式')
        self.assertEqual(self.app.mode_badge.options['style'], 'HardwareBadge.TLabel')
        self.assertIn('使能电机并进入零力矩', self.app.mode_note.get())
        self.assertIn('松开手柄按键并点 START', self.app.mode_note.get())
        self.assertFalse(self.app.simulation_controls.visible)
        self.assertTrue(self.app.hardware_controls.visible)
        self.assertTrue(self.app.hardware_panel.visible)
        self.assertEqual(self.app.start_button.options['text'], '开启 RViz / 启动检查')
        self.assertEqual(self.app.buttons['start'].options['text'], 'START 5秒缓慢接入VR')
        self.assertEqual(self.app.buttons['damp'].options['text'], '停止跟随')
        self.assertNotIn('load', self.app.buttons)
        self.assertNotIn('remote', self.app.buttons)
        self.assertIn('先核对 RViz 与实物姿态', self.app.mode_note.get())
        self.assertIn('双臂可能缓慢下垂', self.app.mode_note.get())
        self.app.mode.set('RViz 仿真（不连接机器人）')
        self.assertIn('仿真无需 START', self.app.mode_note.get())

    def test_parameter_sections_render_every_current_field_exactly_once(self):
        fields = [key for section in self.app.parameter_sections.values() for key in section]
        self.assertCountEqual(fields, [field.key for field in gui.PARAMETER_FIELDS])
        self.assertEqual(len(fields), len(set(fields)))
        self.assertIn('simulation_max_joint_speed', self.app.parameter_sections['仿真响应'])
        self.assertIn('max_joint_speed', self.app.parameter_sections['真机跟随'])
        self.assertIn('elbow_swivel_left', self.app.parameter_sections['姿态偏好'])
        self.assertIn('simulation_return_duration_s', self.app.parameter_sections['分段回零'])
        self.assertIn('max_gripper_speed', self.app.parameter_sections['通用与夹爪'])

    def test_numeric_editors_reflow_in_reading_order_and_preserve_typed_value(self):
        variables = [self.app.parameters[key] for key in self.app.parameter_sections['仿真响应']]
        entries = [next(widget for widget, _ in self.app.editors
                        if widget.options.get('textvariable') is variable)
                   for variable in variables]
        variables[0].set('1.925')
        cells = [entry.parent for entry in entries]
        layout = cells[0].parent.bindings['<Configure>'][0]
        with patch.object(Widget, 'winfo_reqwidth', create=True, return_value=70):
            for width, columns in ((430, 1), (800, 3), (600, 2), (430, 1)):
                layout(SimpleNamespace(width=width))
                positions = [(cell.grid_options['row'], cell.grid_options['column'])
                             for cell in cells]
                self.assertEqual(positions, [divmod(i, columns) for i in range(len(cells))])
                self.assertTrue(all(entry.options['width'] <= 8 for entry in entries))
                self.assertEqual(entries[0].options['textvariable'].get(), '1.925')

    def test_status_color_does_not_mark_restricted_or_fault_states_ready(self):
        for value, style in (
                ('已就绪｜左：跟踪', 'Ready.Status.TLabel'),
                ('跟随受限｜左臂尚未到达', 'Limited.Status.TLabel'),
                ('等待恢复｜恢复追踪', 'Limited.Status.TLabel'),
                ('MoveIt failed; release and reenable', 'Fault.Status.TLabel'),
                ('disabled by operator', 'Status.TLabel')):
            self.app.status.set(value)
            self.assertEqual(self.app.status_label.options['style'], style)

    def test_hardware_follow_sync_preserves_return_and_motor_settings(self):
        self.app.parameters['simulation_max_joint_speed'].set('2.6')
        self.app.parameters['simulation_filter_tau_s'].set('.025')
        self.app.parameters['simulation_max_translation_speed'].set('.7')
        self.app.parameters['simulation_max_rotation_speed'].set('3.1')
        before = {key: value.get() for key, value in self.app.parameters.items()
                  if 'return' in key or key in ('stiffness', 'damping',
                                                'gripper_stiffness', 'gripper_damping')}
        self.app.match_hardware_follow()
        for key, value in (('max_joint_speed', 2.6), ('filter_tau_s', .025),
                           ('max_translation_speed', .7), ('max_rotation_speed', 3.1)):
            self.assertEqual(float(self.app.parameters[key].get()), value)
        for key, value in before.items():
            self.assertEqual(self.app.parameters[key].get(), value)

    def test_invalid_simulation_values_do_not_partially_copy_hardware_follow(self):
        previous = self.app.parameters['max_joint_speed'].get()
        self.app.parameters['simulation_filter_tau_s'].set('nan')
        self.app.match_hardware_follow()
        self.assertEqual(self.app.parameters['max_joint_speed'].get(), previous)
        self.errors.assert_called_once()

    def test_both_devices_show_original_independent_hand_controls(self):
        for key, device in gui.MODEL_LABELS.items():
            self.app.device.set(device)
            hint = self.app.hint.get()
            self.assertIn('左 X / 右 A', hint)
            self.assertIn('左 Y / 右 B', hint)
            self.assertIn('Trigger 开爪，Grip 合爪', hint)

    def test_parameter_defaults_use_latest_tuning_values(self):
        self.assertEqual(float(self.app.parameters['position_scale'].get()), 1.4)
        self.assertEqual(float(self.app.parameters['simulation_max_joint_speed'].get()), 1.8)
        self.assertEqual(float(self.app.parameters['max_joint_speed'].get()), 2.5)

    def test_return_parameters_are_exposed_and_preserved_in_saved_profile(self):
        self.assertEqual(float(self.app.parameters['return_duration_s'].get()), 5.0)
        self.assertEqual(float(self.app.parameters['return_side_abduct_deg'].get()), 80.0)
        self.app.parameters['return_duration_s'].set('8')
        self.app.parameters['return_side_abduct_deg'].set('0')
        self.app.save()
        saved = gui.load_profile(self.app.profile_path)['parameters']
        self.assertEqual(saved['return_duration_s'], 8.0)
        self.assertEqual(saved['return_side_abduct_deg'], 0.0)

    def test_fast_simulation_preset_keeps_hardware_and_posture_preferences(self):
        self.app.parameters['simulation_max_joint_speed'].set('1')
        self.app.parameters['max_joint_speed'].set('.4')
        self.app.parameters['max_return_joint_speed'].set('.3')
        self.app.parameters['return_duration_s'].set('12')
        self.app.parameters['elbow_swivel_left'].set('-20')
        self.app.fast_simulation()
        self.app.save()
        saved = gui.load_profile(self.app.profile_path)['parameters']
        self.assertEqual(saved['simulation_max_joint_speed'], 1.8)
        self.assertEqual(saved['simulation_max_translation_speed'], 1.5)
        self.assertEqual(saved['simulation_max_return_joint_speed'], 3.)
        self.assertEqual(saved['max_joint_speed'], .4)
        self.assertEqual(saved['max_return_joint_speed'], .3)
        self.assertEqual(saved['return_duration_s'], 12.)
        self.assertEqual(saved['elbow_swivel_left'], -20.)

    def test_two_devices_use_same_session_options_and_stop_before_switch(self):
        for key, device in gui.MODEL_LABELS.items():
            self.app.device.set(device)
            session = Mock()
            with patch('vr_gui.Session', return_value=session):
                self.app.start()
                self.assertEqual(self.app.start_button.options['state'], 'disabled')
                self.app.worker.target()
            session.run.assert_called_once()
            self.assertEqual(session.run.call_args.args, (key,))
            self.assertEqual(session.run.call_args.kwargs['options'].mode, 'simulation')
            self.assertEqual(self.app.buttons['reset'].options['state'], 'normal')
            self.assertEqual(self.app.buttons['start'].options['state'], 'disabled')
            self.app.control('reset')
            session.control.assert_called_once_with('reset')
            self.app.stop()
            session.stop.assert_called_once()
            self.app.worker.alive = False
            self.app.poll()
        self.errors.assert_not_called()

    def test_invalid_number_does_not_start_or_save(self):
        self.app.parameters['max_joint_speed'].set('nan')
        with patch('vr_gui.Session') as session:
            self.app.start()
        session.assert_not_called()
        self.errors.assert_called_once()
        self.assertFalse(self.app.profile_path.exists())

    def test_hardware_requires_calibration_before_creating_session(self):
        self.app.mode.set('真机遥操（ROS）')
        with patch('vr_gui.Session') as session:
            self.app.start()
        session.assert_not_called()
        self.errors.assert_called_once()

    def test_hardware_preflight_failure_remains_visible_after_popup_is_dismissed(self):
        self.app.mode.set('真机遥操（ROS）')
        reason = '机器人标定未通过：left_gripper 开合端点不足 0.05 rad'
        with patch('vr_gui.validate_options', side_effect=ValueError(reason)), \
                patch('vr_gui.Session') as factory:
            self.app.start()
        factory.assert_not_called()
        self.assertIsNone(self.app.session)
        self.assertIsNone(self.app.worker)
        self.assertFalse(self.app.profile_path.exists())
        self.assertIn('真机连接未开始', self.app.status.get())
        self.assertIn(reason, self.app.status.get())
        self.assertIn(reason, self.app.log.text)
        self.assertIn(reason, self.errors.call_args.args[1])
        self.assertEqual(self.app.status_label.options['style'], 'Fault.Status.TLabel')
        self.assertEqual(self.app.start_button.options['state'], 'normal')
        # Neither the old model display nor a late health notification can turn
        # a failed, never-created session into a motion-capable session.
        self.app._emit(self.app.generation, 'motion_ready', True)
        self.app.poll()
        self.assertEqual(self.app.buttons['start'].options['state'], 'disabled')
        self.app.control('start')
        self.assertFalse(self.app.motion_ready)

    def test_failed_calibration_restores_connect_button_only_after_worker_cleanup(self):
        self.app.mode.set('真机遥操（ROS）')
        session = Mock()
        self.app._begin('calibration', lambda **_: session, lambda _: None)
        reason = 'robot_description changed; restart calibration'
        result = '标定失败，未确认新的保存；本次机器人进程已停止。'
        self.app._emit(self.app.generation, 'error', reason)
        self.app._emit(self.app.generation, 'done', result)
        self.app.poll()
        self.assertEqual(self.app.start_button.options['state'], 'disabled')
        self.assertIn(reason, self.app.status.get())
        self.assertIn(result, self.app.status.get())
        self.app.worker.alive = False
        self.app.poll()
        self.assertIsNone(self.app.worker)
        self.assertIsNone(self.app.session)
        self.assertEqual(self.app.start_button.options['state'], 'normal')
        self.assertEqual(self.app.calibrate_button.options['state'], 'normal')
        self.assertEqual(self.app.buttons['start'].options['state'], 'disabled')
        self.app.control('start')
        session.control.assert_not_called()
        self.assertIn(result, self.app.log.text)

    def test_partial_calibration_keeps_remaining_work_visible_without_enabling_motion(self):
        self.app.mode.set('真机遥操（ROS）')
        self.app._begin('calibration', lambda **_: Mock(), lambda _: None)
        result = '双臂零位已保存；夹爪仍待标定；本次机器人进程已停止。'
        self.app._emit(self.app.generation, 'done', result)
        self.app.worker.alive = False
        self.app.poll()
        self.assertEqual(self.app.status.get(), result)
        self.assertIn(result, self.app.log.text)
        self.assertEqual(self.app.start_button.options['state'], 'normal')
        self.assertFalse(self.app.motion_ready)
        self.assertEqual(self.app.buttons['start'].options['state'], 'disabled')

    def test_can_ready_is_never_presented_as_calibration_completed(self):
        self.app.mode.set('真机遥操（ROS）')
        self.app._begin('can', lambda **_: Mock(), lambda _: None)
        self.app._emit(self.app.generation, 'done', '所选 CAN 总线已准备；尚未启动机器人。')
        self.app.worker.alive = False
        self.app.poll()
        self.assertIn('本操作未进行机器人标定', self.app.status.get())
        self.assertIn('本操作未进行机器人标定', self.app.log.text)
        self.assertFalse(self.app.motion_ready)

    def test_calibration_preflight_failure_is_logged_as_not_started_and_not_saved(self):
        self.app.mode.set('真机遥操（ROS）')
        with patch('vr_gui.save_profile', side_effect=OSError('profile is read-only')), \
                patch('vr_robot_tools.CalibrationSession') as factory:
            self.app.start_calibration()
        factory.assert_not_called()
        self.assertIn('标定未开始且未保存', self.app.status.get())
        self.assertIn('profile is read-only', self.app.log.text)
        self.assertEqual(self.app.calibrate_button.options['state'], 'normal')

    def test_direct_start_during_cleanup_does_not_run_preflight_or_create_a_second_session(self):
        self.app._begin('calibration', lambda **_: Mock(), lambda _: None)
        with patch('vr_gui.validate_options') as validate, patch('vr_gui.Session') as factory:
            self.app.start()
        validate.assert_not_called()
        factory.assert_not_called()

    def test_quest_selection_preserves_wifi_and_exposes_wireless_adb(self):
        self.app.connection.set('Wi-Fi')
        self.app.device.set(gui.MODEL_LABELS['quest3'])
        self.assertEqual(self.app.connection.get(), 'Wi-Fi')
        self.assertTrue(self.app.usb_panel.visible)

    def show_usb(self, *devices):
        if self.app.usb_scan is None:
            self.app._idle_usb_scan()
        self.app._emit(self.app.generation, 'usb_devices', (self.app.usb_scan, list(devices), ''))
        self.app.poll()

    def test_auto_serial_is_visible_and_not_persisted_or_bound_to_future_runs(self):
        self.assertIs(self.app.serial_combo.parent.parent, self.app.usb_panel)
        self.assertIs(self.app.usb_panel.parent, self.app.workflow_steps['device'])
        self.assertIsNotNone(self.app.usb_scan)
        self.show_usb()  # Headset is plugged in after opening the GUI.
        self.show_usb(Device('P123', 'device', 'B3110', 'pico'))
        self.assertEqual(self.app.serial_display.get(), 'P123')
        self.assertIn('PICO B3110 P123', self.app.usb_note.get())
        self.assertEqual(self.app._options().serial, '')
        self.assertEqual(self.app._profile_data()['serial'], '')
        self.app.serial_display.set('P123')  # Explicit choice of the same device.
        self.assertEqual(self.app._options().serial, 'P123')

    def test_connection_actions_reflow_to_preserve_the_serial_field(self):
        row = self.app.usb_panel
        field = self.app.serial_combo.parent
        actions = self.app.connect_button.parent
        field.winfo_reqwidth = Mock(return_value=420)
        actions.winfo_reqwidth = Mock(return_value=165)
        for width, expected_row in ((800, 0), (560, 1), (800, 0)):
            row.winfo_width = Mock(return_value=width)
            row.bindings['<Configure>'][0]()
            self.assertEqual(actions.grid_options['row'], expected_row)
            self.assertEqual(field.grid_options['columnspan'], 2 if expected_row else 1)

    def test_multi_device_and_family_switch_reuse_inventory_without_overwriting_input(self):
        self.show_usb(Device('P1', 'device', 'B3110', 'pico'),
                      Device('P2', 'device', 'B3110', 'pico'))
        self.assertEqual(self.app.serial_display.get(), '')
        self.assertEqual(self.app.serial_combo.options['values'], ('P1', 'P2'))
        self.assertIn('多台 PICO', self.app.usb_note.get())
        self.app.device.set(gui.MODEL_LABELS['quest3'])
        self.assertIn('所选 Meta Quest', self.app.usb_note.get())
        self.assertIn('PICO B3110 P1', self.app.usb_note.get())
        self.app.serial_display.set('Q-new')
        self.show_usb(Device('P1', 'device', 'B3110', 'pico'))
        self.assertEqual(self.app.serial_display.get(), 'Q-new')
        self.assertIn('未找到指定序列号', self.app.usb_note.get())
        self.app.device.set(gui.MODEL_LABELS['pico5'])
        self.assertEqual(self.app.serial.get(), 'Q-new')
        self.app._focus_serial(True)
        self.app.serial_display.set('')
        self.show_usb(Device('P1', 'device', 'B3110', 'pico'))
        self.assertEqual(self.app.serial_display.get(), '')
        self.app._focus_serial(False)
        self.assertEqual(self.app.serial_display.get(), 'P1')

    def test_pico_wifi_discovers_only_wireless_endpoints_and_explains_native_lan(self):
        old_scan = self.app.usb_scan
        self.app.connection.set('Wi-Fi')
        self.assertTrue(old_scan.cancel.is_set())
        self.assertTrue(self.app.usb_panel.visible)
        self.assertIn('可选', self.app.serial_label.options['text'])
        self.app._emit(self.app.generation, 'usb_devices', (old_scan, [
            Device('P1', 'device', 'B3110', 'pico')], ''))
        self.app.poll()
        self.show_usb(Device('P1', 'device', 'B3110', 'pico'))
        self.assertEqual(self.app.serial_display.get(), '')
        self.assertIn('原生局域网', self.app.usb_note.get())
        endpoint = '192.168.1.16:5555'
        self.show_usb(Device(endpoint, 'device', 'B3110', 'pico'))
        self.assertEqual(self.app.serial_display.get(), endpoint)
        self.app.headset_phase, self.app.connected_serial = 'ready', endpoint
        self.app._show_connected_transport()
        self.app._device_hint()
        self.assertIn('无线 ADB 已连接', self.app.headset_status.get())
        self.assertIn('127.0.0.1', self.app.hint.get())
        self.app.connected_serial = ''
        self.app._show_connected_transport()
        self.app._device_hint()
        self.assertIn('原生局域网', self.app.headset_status.get())
        self.assertIn('局域网 IP', self.app.hint.get())
        self.app._show_usb_devices()
        self.assertEqual(self.app.serial_display.get(), '')
        self.assertIn('当前会话使用原生局域网', self.app.usb_note.get())

    def test_cli_serial_overrides_profile_and_survives_discovery(self):
        self.app.serial.set('FROM-PROFILE')
        self.app.save()
        app = gui.TeleopGui(Widget(), serial='FROM-CLI')
        app._emit(app.generation, 'usb_devices',
                  (app.usb_scan, [Device('P123', 'device', 'B3110', 'pico')], ''))
        app.poll()
        self.assertEqual(app.serial_display.get(), 'FROM-CLI')
        self.assertIn('P123', app.usb_note.get())
        self.assertEqual(app._profile_data()['serial'], 'FROM-CLI')

    def test_connect_only_retains_owner_and_stop_all_releases_after_ros_cleanup(self):
        self.show_usb(Device('P1', 'device', 'B3110', 'pico'))
        owner = Mock()
        with patch('vr_gui.Session', return_value=owner):
            self.app._toggle_headset()
        self.assertIsNone(self.app.worker)
        self.assertEqual(self.app.start_button.options['state'], 'disabled')
        self.app._emit(None, 'headset_ready', (owner, 'P1'))
        self.app.poll()
        self.assertIn('USB 已连接 P1', self.app.headset_status.get())
        self.assertIn('USB 已连接 P1', self.app.event_log.text)
        self.assertIn('USB 已连接 P1', self.app.log.text)
        self.assertIn('63901 隧道已就绪', self.app.headset_status.get())
        self.assertIn('127.0.0.1 并点 Connect', self.app.headset_status.get())
        self.assertEqual(self.app.connect_button.options['text'], '断开头显')
        session = Mock()
        with patch('vr_gui.Session', return_value=session):
            self.app.start()
            self.app.worker.target()
        self.assertIs(session.run.call_args.kwargs['headset'], owner)
        self.assertEqual(session.run.call_args.kwargs['serial'], '')
        self.app.stop()
        session.stop.assert_called_once_with('GUI 停止全部')
        owner.stop.assert_not_called()
        self.app.worker.alive = False
        self.app.poll()
        owner.stop.assert_called_once()

    def test_connection_error_after_backend_cancels_stays_visible_and_retryable(self):
        owner = Mock()
        owner.cancel.is_set.return_value = True
        owner.connect_headset.side_effect = SetupError('头显类型不符')
        with patch('vr_gui.Session', return_value=owner), \
                patch('vr_gui.threading.Thread', wraps=Worker) as thread:
            self.app._toggle_headset()
            thread.call_args.kwargs['target']()
            self.app.poll()
        owner.connect_headset.assert_called_once_with('pico5', '', 'usb')
        owner.disconnect_headset.assert_called_once()
        owner.run.assert_not_called()
        self.assertIn('头显类型不符', self.app.headset_status.get())
        self.assertIsNone(self.app.headset_owner)
        self.assertEqual(self.app.connect_button.options['state'], 'normal')

    def test_change_target_cancels_connect_and_ignores_late_success(self):
        owner = Mock()
        with patch('vr_gui.Session', return_value=owner):
            self.app._toggle_headset()
        self.app.device.set(gui.MODEL_LABELS['quest3'])
        owner.stop.assert_called_once()
        self.app._emit(None, 'headset_ready', (owner, 'OLD'))
        self.app.poll()
        self.assertEqual(self.app.headset_phase, 'disconnecting')
        self.assertNotIn('OLD', self.app.headset_status.get())

    def test_stop_all_and_lost_service_release_connection_only(self):
        for cause in ('button', 'service'):
            owner = Mock()
            with patch('vr_gui.Session', return_value=owner):
                self.app._toggle_headset()
            self.app._emit(None, 'headset_ready', (owner, 'P1'))
            self.app.poll()
            self.assertEqual(self.app.buttons['stop'].options['state'], 'normal')
            error = ''
            if cause == 'button':
                self.app.stop()
            else:
                error = 'PC-Service 已退出'
                self.app._emit(None, 'headset_lost', (owner, error))
                self.app.poll()
            owner.stop.assert_called_once()
            self.app._emit(None, 'headset_closed', (owner, error))
            self.app.poll()
            self.assertIsNone(self.app.headset_owner)
            self.assertIn(error or '已断开', self.app.headset_status.get())

    def test_profile_restores_parameters_but_not_hardware_mode(self):
        self.app.mode.set('真机遥操（ROS）')
        self.app.parameters['position_scale'].set('1.2')
        self.app.save()
        self.app._apply_profile(gui.load_profile(self.app.profile_path))
        self.assertEqual(gui.MODE_LABELS[self.app.mode.get()], 'simulation')
        self.assertEqual(float(self.app.parameters['position_scale'].get()), 1.2)

    def test_hardware_buttons_route_only_ros_actions(self):
        self.app.mode.set('真机遥操（ROS）')
        session = Mock()
        self.app._begin('teleop', lambda **_: session, lambda _: None)
        self.app._emit(self.app.generation, 'motion_ready', True)
        self.app.poll()
        for action in ('start', 'damp'):
            self.assertEqual(self.app.buttons[action].options['state'], 'normal')
            self.app.control(action)
        for action in ('resume', 'pause', 'reset'):
            self.assertEqual(self.app.buttons[action].options['state'], 'disabled')
            self.app.control(action)
        self.assertEqual([c.args[0] for c in session.control.call_args_list],
                         ['start', 'damp'])

    def test_hardware_motion_needs_explicit_health_but_damp_and_stop_remain_available(self):
        self.app.mode.set('真机遥操（ROS）')
        session = Mock()
        self.app._begin('teleop', lambda **_: session, lambda _: None)
        for phase in ('waiting for fresh feedback', '已就绪'):
            self.app._emit(self.app.generation, 'status', phase)
            self.app.poll()
            self.assertEqual(self.app.buttons['start'].options['state'], 'disabled')
            self.app.control('start')
        session.control.assert_not_called()
        self.assertEqual(self.app.buttons['damp'].options['state'], 'normal')
        self.assertEqual(self.app.buttons['stop'].options['state'], 'normal')
        self.app.control('damp')
        session.control.assert_called_once_with('damp')
        self.app.stop()
        session.stop.assert_called_once()

    def test_start_waits_in_backend_without_gui_tracking_or_buttons_gate(self):
        self.app.mode.set('真机遥操（ROS）')
        session = Mock()
        self.app._begin('teleop', lambda **_: session, lambda _: None)
        self.app._emit(self.app.generation, 'motion_ready', True)
        for phase in ('请戴好头显、拿起左右手柄', '请先松开右手食指扳机'):
            self.app._emit(self.app.generation, 'status', phase)
            self.app.poll()
            self.assertEqual(self.app.buttons['start'].options['state'], 'normal')
        session.control.assert_not_called()
        self.app.control('start')
        session.control.assert_called_once_with('start')

    def test_old_manual_handover_actions_are_not_dispatched(self):
        self.app.mode.set('真机遥操（ROS）')
        session = Mock()
        self.app._begin('teleop', lambda **_: session, lambda _: None)
        self.app._emit(self.app.generation, 'motion_ready', True)
        self.app.poll()
        for action in ('load', 'remote'):
            self.app.control(action)
        session.control.assert_not_called()
        self.assertEqual(
            gui.available_actions('hardware', 'teleop', True, motion_ready=True),
            {'start', 'damp', 'stop'})

    def test_stale_and_truthy_nonboolean_health_events_never_arm_hardware(self):
        self.app.mode.set('真机遥操（ROS）')
        session = Mock()
        self.app._begin('teleop', lambda **_: session, lambda _: None)
        self.app._emit(self.app.generation - 1, 'motion_ready', True)
        for value in ('true', 'False', 1, None):
            self.app._emit(self.app.generation, 'motion_ready', value)
            self.app.poll()
            self.assertFalse(self.app.motion_ready)
            self.app.control('start')
        session.control.assert_not_called()

    def test_hardware_health_loss_blocks_direct_calls_and_recovers_only_on_fresh_true(self):
        self.app.mode.set('真机遥操（ROS）')
        session = Mock()
        self.app._begin('teleop', lambda **_: session, lambda _: None)
        before = self.app.log.text
        for ready in (True, False, True):
            self.app._emit(self.app.generation, 'motion_ready', ready)
            self.app.poll()
            self.assertEqual(self.app.motion_ready, ready)
            self.assertEqual(self.app.buttons['start'].options['state'],
                             'normal' if ready else 'disabled')
            previous_calls = session.control.call_count
            self.app.control('start')
            self.assertEqual(session.control.call_count, previous_calls + int(ready))
        self.assertEqual(self.app.log.text, before)

    def test_error_done_and_stop_latch_health_closed_until_new_session(self):
        self.app.mode.set('真机遥操（ROS）')
        for terminal in ('error', 'done', 'stop'):
            session = Mock()
            self.app._begin('teleop', lambda **_: session, lambda _: None)
            self.app._emit(self.app.generation, 'motion_ready', True)
            self.app.poll()
            self.assertTrue(self.app.motion_ready)
            if terminal == 'stop':
                self.app.stop()
            else:
                self.app._emit(self.app.generation, terminal, terminal)
            # A success event queued before cleanup cannot reopen motion.
            self.app._emit(self.app.generation, 'motion_ready', True)
            self.app.poll()
            self.assertFalse(self.app.motion_ready)
            self.app.control('start')
            session.control.assert_not_called()
            if terminal != 'stop':
                self.assertEqual(self.app.buttons['damp'].options['state'], 'normal')
            self.app.worker.alive = False
            self.app.poll()
            self.assertFalse(self.app.motion_ready)
        self.app._begin('teleop', lambda **_: Mock(), lambda _: None)
        self.assertFalse(self.app.motion_ready)
        self.assertFalse(self.app.motion_blocked)

    def test_calibration_prompt_and_stop_guard_queued_updates(self):
        session = Mock()
        self.app._begin('calibration', lambda **_: session, lambda _: None)
        self.app._emit(self.app.generation, 'calibration_prompt', 'menu')
        self.app.poll()
        self.assertEqual(self.app.calibration_buttons['all'].options['state'], 'normal')
        self.assertEqual(self.app.calibration_buttons['sampling'].options['state'], 'disabled')
        self.app.send_calibration('2')
        session.control.assert_called_once_with('2')
        self.app.stop()
        self.app._emit(self.app.generation, 'calibration_prompt', 'menu')
        self.app.poll()
        self.assertEqual(self.app.calibration_buttons['all'].options['state'], 'disabled')

    def test_calibration_method_switches_explanation_and_roundtrips(self):
        # Reference default is the full travel sweep (internal key 'range').
        self.assertEqual(self.app._options(validate=False).calibration_method, 'range')
        self.assertEqual(list(gui.CALIBRATION_METHOD_LABELS.values())[0], 'range')
        self.assertEqual(tuple(gui.CALIBRATION_METHOD_LABELS),
                         ('上下极限全行程扫描', '自然下垂姿态快速标定'))
        self.assertIn('轻扫两端', self.app.calibration_note.get())
        self.assertIn('95%', self.app.calibration_note.get())
        self.assertIn('不会自动驱动', self.app.calibration_note.get())
        self.assertIn('16 轴', self.app.calibration_note.get())
        self.assertTrue(self.app.calibration_buttons['sampling'].visible)
        self.assertFalse(self.app.calibration_buttons['pose_ready'].visible)
        self.app.calibration_method.set('自然下垂姿态快速标定')
        self.assertEqual(self.app._options(validate=False).calibration_method, 'ii_pose')
        self.assertIn('自然下垂', self.app.calibration_note.get())
        self.assertIn('330°', self.app.calibration_note.get())
        self.assertIn('并非所有 ROS 关节值为 0', self.app.calibration_note.get())
        self.assertTrue(self.app.calibration_buttons['pose_ready'].visible)
        self.app.save()
        self.app.calibration_method.set(next(iter(gui.CALIBRATION_METHOD_LABELS)))
        self.app._apply_profile(gui.load_profile(self.app.profile_path))
        self.assertEqual(self.app._options(validate=False).calibration_method, 'ii_pose')
        self.assertEqual(gui.MODE_LABELS[self.app.mode.get()], 'simulation')
        self.assertEqual(self.app.calibration_method_combo.options['state'], 'readonly')

    def test_calibration_start_saves_method_before_constructing_session(self):
        self.app.mode.set('真机遥操（ROS）')
        self.app.calibration_method.set('自然下垂姿态快速标定')
        session = Mock()

        def create(**_):
            self.assertEqual(
                gui.load_profile(self.app.profile_path)['calibration_method'], 'ii_pose')
            return session

        with patch('vr_robot_tools.CalibrationSession', side_effect=create):
            self.app.start_calibration()
        self.assertEqual(self.app.calibration_method_combo.options['state'], 'disabled')
        self.app.worker.target()
        self.assertEqual(session.run.call_args.args[0].calibration_method, 'ii_pose')
        self.assertEqual(session.run.call_args.args[0].mode, 'hardware')
        self.assertEqual(session.run.call_args.kwargs,
                         {'joint_group': 'all', 'auto_save': True})
        self.errors.assert_not_called()

    def test_simple_calibration_defaults_show_one_start_and_no_gripper_entry(self):
        self.assertEqual(self.app.calibrate_button.options['text'], '开始标定')
        self.assertFalse(hasattr(self.app, 'gripper_calibrate_button'))
        self.assertEqual(self.app.calibration_buttons['pose_ready'].options['text'],
                         '确认零位并采集')
        self.assertEqual(self.app.calibration_buttons['sampling'].options['text'],
                         '完成扫描并保存')
        self.assertEqual(self.app.calibration_buttons['gripper_sampling'].options['text'],
                         '夹爪已合闭，采集')
        self.assertIn('16 轴', self.app.calibration_note.get())
        self.assertIn('两路 CAN', self.app.calibration_note.get())
        for name in ('all', 'arms', 'grippers', 'ids', 'retry', 'discard'):
            self.assertFalse(self.app.calibration_buttons[name].visible)
        for widget in (self.app.calibration_input_label, self.app.calibration_entry,
                       self.app.calibration_send):
            self.assertFalse(widget.visible)

    def test_main_calibration_runs_all_16_axes_in_one_pass_and_locks_the_button(self):
        self.app.mode.set('真机遥操（ROS）')
        session = Mock()
        with patch('vr_robot_tools.CalibrationSession', return_value=session) as factory:
            self.app.start_calibration()
            worker = self.app.worker
            self.app.start_gripper_calibration()
            self.app.start_calibration()
        factory.assert_called_once()
        self.assertIs(self.app.worker, worker)
        self.assertEqual(self.app.calibrate_button.options['state'], 'disabled')
        worker.target()
        session.run.assert_called_once()
        self.assertEqual(session.run.call_args.args[0].calibration_method, 'range')
        self.assertEqual(session.run.call_args.kwargs,
                         {'joint_group': 'all', 'auto_save': True})
        self.assertEqual(self.app.calibration_group, 'all')
        self.assertEqual(self.app.calibration_status, 'running')
        self.errors.assert_not_called()

    def test_internal_gripper_capture_stays_available_without_a_button(self):
        self.app.mode.set('真机遥操（ROS）')
        session = Mock()
        with patch('vr_robot_tools.CalibrationSession', return_value=session) as factory:
            self.app.start_gripper_calibration()
            self.app.start_calibration()
        factory.assert_called_once()
        self.app.worker.target()
        self.assertEqual(session.run.call_args.kwargs,
                         {'joint_group': 'grippers', 'auto_save': True})
        self.assertEqual(self.app.calibration_group, 'grippers')
        self.app._emit(self.app.generation, 'calibration_prompt', 'gripper_sampling')
        self.app.poll()
        button = self.app.calibration_buttons['gripper_sampling']
        self.assertTrue(button.visible)
        self.assertEqual(button.options['state'], 'normal')
        self.assertEqual(button.options['text'], '只采闭合端并保存')
        button.options['command']()
        session.control.assert_called_once_with('')
        self.errors.assert_not_called()

    def test_arms_only_mode_keeps_calibration_and_rejects_the_internal_gripper_entry(self):
        self.app.mode.set('真机遥操（ROS）')
        self.assertEqual(self.app.calibrate_button.options['state'], 'normal')
        self.app.robot_mode.set('arms')
        self.assertEqual(self.app.calibrate_button.options['state'], 'normal')
        with patch('vr_robot_tools.CalibrationSession') as factory:
            self.app.start_gripper_calibration()
        factory.assert_not_called()
        self.errors.assert_called_once()
        self.assertIsNone(self.app.worker)

    def test_calibration_profile_write_failure_does_not_start_robot_tools(self):
        self.app.mode.set('真机遥操（ROS）')
        with patch('vr_gui.save_profile', side_effect=OSError('read-only profile')), \
                patch('vr_robot_tools.CalibrationSession') as factory:
            self.app.start_calibration()
        factory.assert_not_called()
        self.errors.assert_called_once()
        self.assertIsNone(self.app.worker)

    def test_structured_calibration_progress_and_result_reach_the_console(self):
        self.app.mode.set('真机遥操（ROS）')
        session = Mock()
        self.app._begin('calibration', lambda **_: session, lambda _: None)
        self.app._emit(self.app.generation, 'calibration_progress', {
            'stage': 'sample', 'label': '标定采样', 'detail': '16 路释放反馈已就绪。',
            'step': 3, 'total': 5})
        self.app.poll()
        self.assertEqual(self.app.calibration_progress['stage'], 'sample')
        self.assertEqual(self.app.calibration_stage_text.get(), '阶段 3/5 · 标定采样')
        self.assertEqual(self.app.calibration_detail_text.get(), '16 路释放反馈已就绪。')
        self.assertTrue(self.app.calibration_stage_frame.visible)
        self.assertTrue(self.app.calibration_progress_bar.visible)
        self.assertEqual(self.app.calibration_progress_bar.options['maximum'], 5)
        self.assertEqual(self.app.calibration_progress_bar.options['value'], 3)
        self.assertIn('阶段 3/5 标定采样', self.app.log.text)
        self.assertTrue(any('阶段 3/5 标定采样' in message
                            for _, message in self.app.recent_events))
        axis = [
            {'name': 'left_shoulder_pitch', 'id': 11, 'direction': -1, 'kind': 'arm',
             'state': 'ok', 'detail': 'ID 11 / 方向 -1'},
            {'name': 'left_gripper', 'id': 18, 'direction': -1, 'kind': 'gripper',
             'state': 'failed', 'detail': '标定 ID/方向与当前电机模型不一致'},
        ]
        self.app._emit(self.app.generation, 'calibration_result', {
            'ok': False, 'message': '逐轴校验未通过，本次未写入文件', 'axis': axis,
            'gripper_mode': 'mixed', 'grippers': []})
        self.app.poll()
        self.assertIn('left_gripper: [未通过]', self.app.log.text)
        self.assertIn('标定 ID/方向与当前电机模型不一致', self.app.log.text)
        self.assertIn('部分沿用旧端点', self.app.log.text)
        self.assertTrue(any('逐轴校验未通过' in message
                            for _, message in self.app.recent_events))
        self.assertEqual(self.app.calibration_status, 'running')
        self.app._emit(self.app.generation, 'error', 'left_gripper 校验失败')
        self.app._emit(self.app.generation, 'done', '本次未确认新标定保存。')
        self.app.poll()
        self.assertEqual(self.app.calibration_status, 'failed')
        # The stage/progress reset once the run is no longer running, while the
        # first failing axis reason stays visible in red.
        self.assertFalse(self.app.calibration_stage_frame.visible)
        self.assertFalse(self.app.calibration_progress_bar.visible)
        self.assertTrue(self.app.calibration_outcome_label.visible)
        self.assertEqual(self.app.calibration_outcome_label.options['style'],
                         'OutcomeFault.TLabel')
        outcome = self.app.calibration_outcome_text.get()
        self.assertIn('标定未通过', outcome)
        self.assertIn('逐轴校验未通过', outcome)
        self.assertIn('left_gripper', outcome)
        self.assertIn('标定 ID/方向与当前电机模型不一致', outcome)
        self.assertTrue(self.app.calibration_outcome_label.options['wraplength'] > 0)

    def test_calibration_progress_updates_stage_and_resets_when_done(self):
        self.app.mode.set('真机遥操（ROS）')
        self.app._begin('calibration', lambda **_: Mock(), lambda _: None)
        # Before the first progress event the reference still shows a stage.
        self.assertEqual(self.app.calibration_stage_text.get(), '准备标定')
        self.assertTrue(self.app.calibration_stage_frame.visible)
        self.assertFalse(self.app.calibration_progress_bar.visible)
        phases = (('prepare', '确认机身', 1), ('connect', '连接标定驱动', 2),
                  ('save', '校验并保存', 4), ('done', '本机标定完成', 5))
        for stage, label, step in phases:
            self.app._emit(self.app.generation, 'calibration_progress', {
                'stage': stage, 'label': label, 'detail': f'{label}细节。',
                'step': step, 'total': 5})
            self.app.poll()
            self.assertEqual(self.app.calibration_stage_text.get(),
                             f'阶段 {step}/5 · {label}')
            self.assertEqual(self.app.calibration_progress_bar.options['value'], step)
            self.assertEqual(self.app.calibration_progress_bar.options['maximum'], 5)
            self.assertIn(f'{label}细节', self.app.calibration_detail_text.get())
            self.assertTrue(self.app.calibration_detail_label.visible)
        self.app._emit(self.app.generation, 'calibration_prompt', 'waiting')
        self.app.poll()
        self.app._emit(self.app.generation, 'done', '本轮标定已结束。')
        self.app.poll()
        self.assertFalse(self.app.calibration_stage_frame.visible)
        self.assertFalse(self.app.calibration_progress_bar.visible)
        self.assertFalse(self.app.calibration_detail_label.visible)
        self.app.worker.alive = False
        self.app.poll()
        self.assertFalse(self.app.calibration_stage_frame.visible)
        self.assertFalse(self.app.calibration_progress_bar.visible)

    def test_quick_gripper_note_reports_reuse_capture_and_mixed(self):
        self.app.mode.set('真机遥操（ROS）')
        self.app.calibration_method.set('自然下垂姿态快速标定')
        self.app._begin('calibration', lambda **_: Mock(), lambda _: None)
        self.app._emit(self.app.generation, 'calibration_grippers', {
            'mode': 'capture', 'grippers': [
                {'name': 'left_gripper', 'source': 'captured'},
                {'name': 'right_gripper', 'source': 'captured'}]})
        self.app.poll()
        self.assertIn('同场采集两个夹爪闭合端', self.app.calibration_gripper_text.get())
        self.assertTrue(self.app.calibration_gripper_label.visible)
        self.app._emit(self.app.generation, 'calibration_grippers', {
            'mode': 'mixed', 'grippers': [
                {'name': 'left_gripper', 'source': 'reused'},
                {'name': 'right_gripper', 'source': 'captured'}]})
        self.app.poll()
        note = self.app.calibration_gripper_text.get()
        self.assertIn('左爪沿用旧端点', note)
        self.assertIn('右爪本次采集闭合端', note)
        self.app._emit(self.app.generation, 'calibration_grippers', {
            'mode': 'reuse', 'grippers': []})
        self.app.poll()
        self.assertIn('沿用本机已通过校验的旧端点', self.app.calibration_gripper_text.get())
        # Without a grippers event the result payload is the fallback source.
        self.app.calibration_grippers = None
        self.app._emit(self.app.generation, 'calibration_result', {
            'ok': False, 'message': '逐轴校验未通过', 'axis': [],
            'gripper_mode': 'mixed', 'grippers': []})
        self.app.poll()
        self.assertIn('部分沿用旧端点', self.app.calibration_gripper_text.get())

    def test_successful_calibration_status_and_summary(self):
        self.app.mode.set('真机遥操（ROS）')
        self.app._begin('calibration', lambda **_: Mock(), lambda _: None)
        self.app._emit(self.app.generation, 'calibration_result', {
            'ok': True, 'message': '16 轴标定和序列号已核对。', 'axis': []})
        self.app._emit(self.app.generation, 'done',
                       '16 轴标定和序列号已核对。标定文件：/tmp/calibration.yaml。')
        self.app.poll()
        self.assertEqual(self.app.calibration_status, 'succeeded')
        self.assertIn('16 轴标定和序列号已核对', self.app.status.get())
        self.assertTrue(any('16 轴标定和序列号已核对' in message
                            for _, message in self.app.recent_events))
        self.assertFalse(self.app.calibration_stage_frame.visible)
        self.assertFalse(self.app.calibration_progress_bar.visible)
        self.assertTrue(self.app.calibration_outcome_label.visible)
        self.assertEqual(self.app.calibration_outcome_text.get(),
                         '16 轴标定和序列号已核对。')
        self.assertEqual(self.app.calibration_outcome_label.options['style'],
                         'OutcomeGood.TLabel')
        self.app.worker.alive = False
        self.app.poll()
        self.assertTrue(self.app.calibration_outcome_label.visible)

    def test_scan_result_payload_is_logged_and_kept(self):
        session = Mock()
        self.app._begin('scan', lambda **_: session, lambda _: None)
        payload = {
            'run': 'scan-20261209-160000-abcd', 'time': '2026-12-09T16:00:00+0800',
            'attempted': True, 'hardware_ok': True, 'expected_total': 16,
            'confirmed_total': 16,
            'summary': ['can0 已发现 [11 12]；缺失 []；多余 []',
                        'can1 已发现 [21 22]；缺失 []；多余 []'],
            'buses': []}
        self.app._emit(self.app.generation, 'scan_result', payload)
        self.app.poll()
        self.assertEqual(self.app.scan_result['run'], payload['run'])
        self.assertIn('can0 已发现', self.app.log.text)
        self.assertIn('缺失 []', self.app.log.text)
        self.assertTrue(any('can1 已发现' in message
                            for _, message in self.app.recent_events))

    def _scan_buses(self):
        return [
            {'name': 'can0', 'bus': 'can0', 'side': 'left', 'role': '左臂',
             'serial': '3A7F21C4', 'method': '查询电机型号和 ID',
             'expected': [11, 12, 13, 14, 15, 16, 17, 18],
             'found': [11, 12, 13, 14, 15, 16, 17, 18],
             'missing': [], 'extra': [], 'scan_state': 'complete', 'ok': True,
             'scan_error': ''},
            {'name': 'can1', 'bus': 'can1', 'side': 'right', 'role': '右臂',
             'serial': '5B9C0D12', 'method': '查询电机型号和 ID',
             'expected': [21, 22, 23, 24, 25, 26, 27, 28],
             'found': [21, 22, 23, 24, 25, 26, 27, 29],
             'missing': [28], 'extra': [29], 'scan_state': 'complete', 'ok': False,
             'scan_error': ''},
        ]

    def test_scan_section_renders_structure_before_first_scan(self):
        self.assertIn('尚未扫描电机。', self.app.scan_text.text)
        self.assertTrue(self.app.scan_section.visible)
        self.assertEqual(self.app.scan_text.options['height'], 1)

    def test_scan_result_shows_can_rows_and_badges(self):
        # A normal-height window keeps the detailed two-block report.
        self.app._workflow_height = self.app._px(700)
        self.app._begin('scan', lambda **_: Mock(), lambda _: None)
        self.app._emit(self.app.generation, 'scan_result', {
            'run': 'scan-20261209-160000-abcd', 'attempted': True,
            'hardware_ok': False, 'expected_total': 16, 'confirmed_total': 15,
            'buses': self._scan_buses(),
            'summary': ['can0 已发现 [11 12]；缺失 []；多余 []',
                        'can1 已发现 [21 22]；缺失 [28]；多余 [29]']})
        self.app.poll()
        text = self.app.scan_text.text
        for token in ('电机扫描结果', '预期回包 15 / 16', '硬件通信待处理',
                      '左臂 can0', '串号 3A7F21C4', '通过',
                      '右臂 can1', '串号 5B9C0D12', 'ID 不匹配',
                      '预期 CAN ID 11 12 13 14 15 16 17 18',
                      '已发现 11 12 13 14 15 16 17 18',
                      '缺失 28', '多余 29'):
            self.assertIn(token, text)
        self.assertTrue(self.app.scan_section.visible)
        self.assertEqual(self.app.scan_text.options['height'], 10)

    def test_scan_error_bus_shows_error_detail_and_wrapped_cell(self):
        self.app._workflow_height = self.app._px(700)
        self.app._begin('scan', lambda **_: Mock(), lambda _: None)
        error = ('CAN 发送缓冲区已满（No buffer space available），'
                 'bus stats: rx=0 tx=0 rx_dropped=0 tx_failed=8')
        buses = self._scan_buses()
        buses[1].update(scan_state='error', ok=False, missing=None, extra=None,
                        found=[], scan_error=error)
        self.app._emit(self.app.generation, 'scan_result', {
            'run': 'scan-20261209-160001-abcd', 'attempted': True,
            'hardware_ok': False, 'expected_total': 16, 'confirmed_total': 8,
            'buses': buses, 'summary': ['can1 扫描出错']})
        self.app.poll()
        text = self.app.scan_text.text
        self.assertIn('扫描出错', text)
        self.assertIn('未收到有效 ID', text)
        self.assertIn('未核实', text)
        self.assertIn(error, text)
        self.assertTrue(self.app.scan_section.visible)

    def test_scan_section_collapses_on_short_layouts(self):
        # The 600x400 minimum and the low-height web-style narrow window keep
        # the read-only scan pane hidden; the log still carries the detail.
        self.app._run_layout = (False, True, True)
        self.app._workflow_height = 260
        self.app._place_scan_result()
        self.assertFalse(self.app.scan_section.visible)
        self.app._workflow_height = 360
        self.app._place_scan_result()
        self.assertTrue(self.app.scan_section.visible)
        self.assertEqual(self.app.scan_text.options['height'], 1)
        self.app._emit(self.app.generation, 'scan_result', {
            'run': 'scan-20261209-160000-abcd', 'attempted': True,
            'hardware_ok': True, 'expected_total': 16, 'confirmed_total': 16,
            'buses': self._scan_buses(), 'summary': []})
        self.app.poll()
        compact = self.app.scan_text.text
        self.assertIn('预期回包 16 / 16', compact)
        self.assertIn('左臂 can0', compact)
        self.assertIn('通过', compact)
        self.assertNotIn('预期 CAN ID', compact)
        self.assertEqual(self.app.scan_text.options['height'], 3)

    def test_calibration_stage_buttons_are_exclusive_and_waiting_rejects_input(self):
        session = Mock()
        session.control.return_value = True
        self.app._begin('calibration', lambda **_: session, lambda _: None)
        phase_actions = ('pose_ready', 'gripper_sampling', 'sampling')
        for phase in phase_actions:
            self.app._emit(self.app.generation, 'calibration_prompt', phase)
            self.app.poll()
            for action in phase_actions:
                button = self.app.calibration_buttons[action]
                expected = 'normal' if action == phase else 'disabled'
                self.assertEqual(button.options['state'], expected)
                self.assertEqual(button.visible, action == phase)
            self.assertEqual(self.app.calibration_buttons['all'].options['state'], 'disabled')
            self.assertEqual(self.app.calibration_entry.options['state'], 'disabled')
            self.assertEqual(self.app.calibration_send.options['state'], 'disabled')
            self.app.calibration_buttons[phase].options['command']()
            self.assertEqual(session.control.call_args.args, ('',))
            self.assertEqual(self.app.prompt, 'waiting')
            before = session.control.call_count
            self.app.send_calibration('1')
            self.assertEqual(session.control.call_count, before)
            self.assertEqual(self.app.calibration_entry.options['state'], 'disabled')
        self.app._emit(self.app.generation, 'calibration_prompt', 'closed')
        self.app.poll()
        self.assertTrue(all(button.options['state'] == 'disabled'
                            for button in self.app.calibration_buttons.values()))

    def test_arms_only_menu_disables_grippers_but_supports_retry_and_expert_ids(self):
        self.app.robot_mode.set('arms')
        session = Mock()
        session.control.return_value = True
        self.app._begin('calibration', lambda **_: session, lambda _: None)
        self.app._emit(self.app.generation, 'calibration_prompt', 'menu')
        self.app.poll()
        self.assertEqual(self.app.calibration_buttons['grippers'].options['state'], 'disabled')
        self.assertEqual(self.app.calibration_buttons['retry'].options['state'], 'normal')
        self.assertTrue(self.app.calibration_buttons['retry'].visible)
        self.assertEqual(self.app.calibration_entry.options['state'], 'disabled')
        self.assertEqual(self.app.calibration_send.options['state'], 'disabled')
        self.app.calibration_buttons['retry'].options['command']()
        session.control.assert_called_once_with('r')
        self.app._emit(self.app.generation, 'calibration_prompt', 'can_ids')
        self.app.poll()
        self.assertIn('空白仅返回保存菜单，不写入文件', self.app.prompt_status.get())
        self.assertEqual(self.app.calibration_entry.options['state'], 'normal')
        self.assertEqual(self.app.calibration_send.options['state'], 'normal')
        self.assertTrue(self.app.calibration_input_label.visible)
        self.assertTrue(self.app.calibration_entry.visible)
        self.assertTrue(self.app.calibration_send.visible)
        self.assertTrue(all(button.options['state'] == 'disabled'
                            for button in self.app.calibration_buttons.values()))
        self.assertTrue(all(not self.app.calibration_buttons[name].visible
                            for name in ('all', 'arms', 'grippers', 'ids', 'retry', 'discard')))
        self.app.send_calibration('')
        self.assertEqual(session.control.call_args.args, ('',))

    def test_close_waits_for_cleanup_and_keeps_failure_visible(self):
        session = Mock()
        self.app._begin('teleop', lambda **_: session, lambda _: None)
        self.app._emit(self.app.generation - 1, 'error', 'old failure')
        self.app._emit(self.app.generation, 'error', 'current failure')
        self.app._emit(self.app.generation, 'done', 'stopped')
        self.app.poll()
        self.assertEqual(self.app.status.get(), 'current failure')
        self.app.close()
        self.app.poll()
        self.assertFalse(self.root.destroyed)
        self.app.worker.alive = False
        self.app.poll()
        self.assertTrue(self.root.destroyed)
        session.stop.assert_called_once_with('GUI 关闭控制台')

    def test_headset_loss_while_running_stops_teleop_with_reported_cause(self):
        self.app.headset_owner = Mock()
        session = Mock()
        self.app._begin('teleop', lambda **_: session, lambda _: None)
        self.app._headset_event('headset_lost', self.app.headset_owner, 'PC-Service 已退出')
        session.stop.assert_called_once_with('头显连接丢失：PC-Service 已退出')

    def test_exit_signal_is_distinguished_from_closing_the_window(self):
        root, console = Mock(), Mock()
        console.worker = console.session = None
        with patch('vr_gui.tk.Tk', return_value=root), \
                patch('vr_gui.TeleopGui', return_value=console), \
                patch('vr_gui.signal.signal') as install:
            def deliver_term():
                handler = next(c.args[1] for c in install.call_args_list
                               if c.args[0] == gui.signal.SIGTERM)
                handler(gui.signal.SIGTERM, None)

            root.mainloop.side_effect = deliver_term
            self.assertEqual(gui.graphical(), 0)
        console.close.assert_called_once_with('收到退出信号 SIGTERM')

    def test_status_updates_label_without_filling_console_and_keeps_important_events(self):
        previous = self.app.log.text
        for index in range(80):
            self.app._emit(self.app.generation, 'status', f'follow state {index}')
        self.app.poll()
        self.assertEqual(self.app.status.get(), 'follow state 79')
        self.assertEqual(self.app.log.text, previous)
        for kind, text in (('stage', 'connecting'), ('error', 'real fault'),
                           ('status', 'follow recovered'), ('done', 'cleaned up')):
            self.app._emit(self.app.generation, kind, text)
        self.app.poll()
        self.assertEqual(self.app.status.get(), 'real fault')
        for text in ('connecting', 'real fault', 'cleaned up'):
            self.assertIn(text, self.app.log.text)
            self.assertIn(text, self.app.event_log.text)
        self.assertNotIn('follow recovered', self.app.log.text)
        self.assertNotIn('follow recovered', self.app.event_log.text)

    def test_recent_events_show_ten_latest_without_consecutive_duplicates(self):
        for sequence in range(12):
            for _ in range(2):
                self.app._emit(self.app.generation, 'stage', f'阶段 {sequence}')
        self.app.poll()
        self.assertEqual([message for _, message in self.app.recent_events],
                         [f'阶段 {n}' for n in range(11, 1, -1)])
        self.assertIn('阶段 0', self.app.log.text)
        self.assertNotIn('阶段 0', self.app.event_log.text)


if __name__ == '__main__':
    unittest.main()


def test_every_parameter_lands_in_a_purposeful_group():
    """A parameter that falls into the catch-all bucket is easily missed."""
    from vr_profile import PARAMETER_FIELDS
    groups = {field.key: gui.parameter_group(field.key) for field in PARAMETER_FIELDS}
    arm_gains = [key for key in groups if key.startswith(('arm_stiffness_', 'arm_damping_'))]
    assert len(arm_gains) == 14
    assert {groups[key] for key in arm_gains} == {'真机跟随'}
    assert groups['return_arrival_tolerance_rad'] == '分段回零'
    assert groups['simulation_max_joint_speed'] == '仿真响应'
    assert groups['ik_posture_weight'] == '姿态偏好'
