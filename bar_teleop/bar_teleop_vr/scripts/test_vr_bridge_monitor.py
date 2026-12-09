"""Regression checks for ownership, fresh measurements and rollback in the v2 bridge."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from robstride_msgs.srv import SetMode

from vr_bridge_monitor import BridgeMonitor, COMMAND_TOPIC


@pytest.fixture
def monitor():
    instance = BridgeMonitor.__new__(BridgeMonitor)
    instance.bridge = SimpleNamespace(
        protocol=SetMode.Request.PROTOCOL_MIT, mode=1, active_controller='hold_controller',
        controller_active=True, tracking_loaded=True, hold_loaded=True,
        source_names=['teleop'], joint_names=['left_shoulder_pitch'], safety_level=0)
    instance.joints = ('left_shoulder_pitch',)
    instance.driver_sources = {'lite_driver/left', 'lite_driver/right'}
    instance.safety = dict.fromkeys(instance.driver_sources, 0)
    instance._verify_motion_feedback = Mock()
    instance.engaged = False
    return instance


@pytest.mark.parametrize('bad', ['missing_driver', 'missing_source', 'safety', 'mode', 'joints'])
def test_start_requires_real_driver_status_and_bridge_inventory(monitor, bad):
    if bad == 'missing_driver':
        del monitor.safety['lite_driver/left']
    elif bad == 'missing_source':
        monitor.bridge.source_names = []
    elif bad == 'safety':
        monitor.safety['lite_driver/right'] = 2
    elif bad == 'mode':
        monitor.bridge.mode = 2
    else:
        monitor.bridge.joint_names = []
    monitor._verify_core = Mock()
    monitor._refresh_robot = Mock()
    monitor._set_mode = Mock()
    with pytest.raises(RuntimeError):
        monitor.control('start')
    monitor._set_mode.assert_not_called()


def test_another_writer_while_engaged_rolls_back(monitor):
    monitor.engaged = True
    monitor._refresh_robot = Mock()
    monitor._cancel_guard = Mock()
    monitor._core_count = lambda: 1
    owner = SimpleNamespace(node_name='vr_teleop', node_namespace='/')
    monitor.node = SimpleNamespace(get_publishers_info_by_topic=lambda topic:
                                   [owner, owner] if topic == COMMAND_TOPIC else [owner])
    monitor._damp = Mock()
    with pytest.raises(RuntimeError, match='唯一的运动命令发布者'):
        monitor.control('start')
    monitor._damp.assert_called_once()


def test_stop_releases_source_even_when_hold_fails(monitor):
    monitor.engaged = True
    monitor._set_mode = Mock(side_effect=RuntimeError('HOLD failed'))
    monitor._verify_core = Mock()
    monitor._enable = Mock()
    monitor._source = Mock()
    with pytest.raises(RuntimeError, match='HOLD failed'):
        monitor._damp_uninterrupted(3., False)
    assert not monitor.engaged
    monitor._enable.assert_called_once_with(False)
    monitor._source.assert_called_once_with(False)


def test_cleanup_can_confirm_hold_after_core_exit(monitor):
    monitor._set_mode = Mock()
    monitor._core_count = lambda: 0
    monitor._enable = Mock()
    monitor._source = Mock()
    assert monitor._damp_uninterrupted(3., True)[0]
    monitor._set_mode.assert_called_once_with(1)
    monitor._enable.assert_not_called()
    monitor._source.assert_called_once_with(False)
