"""Fresh Quest logcat input, adapted from Apache-2.0 oculus_reader.

Source: Lite-teleop quest3-quest3s-v1, cb0fdf01fbbf8daf9612989c495db449e7013c32,
deps/oculus_reader/oculus_reader/{reader,buttons_parser}.py. See LICENSE.oculus_reader.
Changes: timestamp each actual log line, validate packets, select one USB serial,
do not automatically install APKs, and close the socket on bounded shutdown.
"""

from __future__ import annotations

import math
import re
import socket
import subprocess
import threading
import time
from typing import Any, Callable

from bar_teleop_vr.devices import (
    DeviceSample, HeadSample, PoseSample, matrix_quaternion, quaternion_matrix,
    quest_buttons, robot_pose,
)
import numpy as np


PACKAGE = 'com.rail.oculus.teleop'
ACTIVITY = PACKAGE + '/' + PACKAGE + '.MainActivity'
TAG = 'wE9ryARX'
ADB_TIMEOUT_S = 2.0


def parse_buttons(text: str) -> dict[str, Any]:
    """Decode the pinned Oculus application's comma-separated button schema."""
    tokens = text.split(',')
    buttons: dict[str, Any] = {}
    for marker, keys in (
        ('L', ('X', 'Y', 'LThU', 'LJ', 'LG', 'LTr')),
        ('R', ('A', 'B', 'RThU', 'RJ', 'RG', 'RTr')),
    ):
        if marker in tokens:
            tokens.remove(marker)
            buttons.update({key: False for key in keys})
    for key in tuple(buttons):
        if key in tokens:
            buttons[key] = True
            tokens.remove(key)
    for token in tokens:
        parts = token.split()
        if len(parts) >= 2:
            try:
                buttons[parts[0]] = tuple(float(part) for part in parts[1:])
            except ValueError:
                continue
    return buttons


def parse_packet(text: str) -> tuple[dict[str, tuple[list[float], list[float]]], dict[str, Any]]:
    """Parse l/r head-relative hands and optional h tracking-origin headset."""
    transforms_text, buttons_text = text.split('&', 1)
    poses = {}
    for pair in transforms_text.split('|'):
        side, separator, values = pair.partition(':')
        if not separator or side not in ('l', 'r', 'h'):
            continue
        try:
            matrix = np.asarray([float(value) for value in values.split()]).reshape(4, 4)
            poses[{'l': 'left', 'r': 'right', 'h': 'head'}[side]] = robot_pose(matrix)
        except (ValueError, TypeError):
            continue
    return poses, quest_buttons(parse_buttons(buttons_text))


class QuestPacketBuffer:
    """Only receiving a valid source line advances sequence and arrival time."""

    def __init__(
        self, clock_ns: Callable[[], int], device_epoch_now: Callable[[], float] | None = None,
        cutoff_epoch: float = 0.0, timeout_s: float = 0.25, clock_uncertainty_s: float = 0.01,
    ) -> None:
        self._clock_ns = clock_ns
        self._device_epoch_now = device_epoch_now
        self._cutoff_epoch = cutoff_epoch
        self._timeout_s = timeout_s
        self._clock_uncertainty_s = clock_uncertainty_s
        self._last_source_epoch = cutoff_epoch
        self._lock = threading.Lock()
        self._sample: DeviceSample | None = None
        self._sequence = 0

    def accept_line(self, line: str) -> bool:
        match = re.search(r'\b' + TAG + r'(?:\(\s*\d+\))?\s*:\s*(.*)', line)
        if match is None:
            return False
        # Receipt timestamp is captured once, before parsing, never on polling.
        acquired_ns = self._clock_ns()
        source_epoch = None
        if self._device_epoch_now is not None:
            event = re.match(r'^\s*(\d{9,}\.\d+)\s', line)
            if event is None:
                return False
            source_epoch = float(event.group(1))
            age_s = self._device_epoch_now() - source_epoch
            # Clock synchronization yields an interval, not an exact offset.
            # Use the oldest possible acquisition time for both TTL and header;
            # otherwise asymmetric ADB latency can make stale poses look fresh.
            age_upper_s = age_s + self._clock_uncertainty_s
            if (source_epoch <= self._last_source_epoch or not math.isfinite(age_s) or
                    age_upper_s > self._timeout_s or age_s < -self._clock_uncertainty_s):
                return False
            # Map device log event time onto the local ROS clock. A delayed ADB
            # backlog cannot obtain a fresh header simply by arriving now.
            acquired_ns -= math.ceil(max(0.0, age_upper_s) * 1_000_000_000)
        try:
            poses, buttons = parse_packet(match.group(1))
        except (ValueError, TypeError):
            return False
        with self._lock:
            if source_epoch is not None:
                self._last_source_epoch = source_epoch
            self._sequence += 1
            head = HeadSample(acquired_ns, self._sequence, poses.pop('head', None))
            tracking_poses: dict[str, PoseSample] = {}
            if head.pose is not None:
                tracking_poses['head'] = head
                tracking_head = np.eye(4)
                tracking_head[:3, :3] = quaternion_matrix(head.pose[1])
                tracking_head[:3, 3] = head.pose[0]
                for side, pose in poses.items():
                    relative_hand = np.eye(4)
                    relative_hand[:3, :3] = quaternion_matrix(pose[1])
                    relative_hand[:3, 3] = pose[0]
                    # All poses already use robot axes. Compose the same-log
                    # head-relative hand into tracking space exactly once;
                    # keep sample.poses untouched for existing hand control.
                    tracking_hand = tracking_head @ relative_hand
                    tracking_poses[side + '_hand'] = PoseSample(
                        acquired_ns, self._sequence,
                        (tracking_hand[:3, 3].tolist(),
                         matrix_quaternion(tracking_hand[:3, :3]).tolist()),
                        head.reference_epoch,
                    )
            self._sample = DeviceSample(
                acquired_ns, self._sequence, poses, buttons, head=head,
                tracking_poses=tracking_poses,
            )
        return True

    def snapshot(self) -> DeviceSample | None:
        with self._lock:
            return self._sample


class QuestReader:
    """Read the installed Oculus APK's live ADB log stream without stale replay."""

    def __init__(
        self, clock_ns: Callable[[], int], serial: str = '', keep_awake: bool = True,
        source_timeout_s: float = 0.25,
    ) -> None:
        from ppadb.client import Client as AdbClient

        class BoundedAdbClient(AdbClient):
            def create_connection(self, timeout=None):
                return super().create_connection(
                    timeout=ADB_TIMEOUT_S if timeout is None else timeout)

        subprocess.run(['adb', 'start-server'], check=True, timeout=10, capture_output=True)
        client = BoundedAdbClient(host='127.0.0.1', port=5037)
        devices = client.devices()
        if serial:
            devices = [device for device in devices if device.serial == serial]
        else:
            devices = [device for device in devices if ':' not in device.serial
                       and not device.serial.startswith('emulator-')
                       and not device.serial.rstrip('.').endswith('._adb-tls-connect._tcp')]
        if len(devices) != 1:
            raise RuntimeError(
                'Select one authorized Quest with the serial ROS parameter '
                '(USB serial or the connected wireless ADB address)')
        self.device = devices[0]
        if not self.device.is_installed(PACKAGE):
            raise RuntimeError('Quest reader APK is not installed; see bar_teleop_quest/README.md')
        before = time.monotonic()
        raw_epoch = self.device.shell('date +%s.%N').strip()
        after = time.monotonic()
        try:
            device_epoch = float(raw_epoch)
            if not math.isfinite(device_epoch) or device_epoch <= 0:
                raise ValueError
        except ValueError as exc:
            raise RuntimeError(
                'Quest Android date must provide epoch nanoseconds for source freshness') from exc
        midpoint = 0.5 * (before + after)
        uncertainty = 0.5 * (after - before) + 0.01
        if uncertainty >= source_timeout_s:
            raise RuntimeError(
                'Quest ADB clock query is too slow to establish safe source freshness')
        self.buffer = QuestPacketBuffer(
            clock_ns, device_epoch_now=lambda: device_epoch + time.monotonic() - midpoint,
            cutoff_epoch=device_epoch, timeout_s=source_timeout_s,
            clock_uncertainty_s=uncertainty,
        )
        self.error = ''
        self._running = threading.Event()
        self._running.set()
        self._connection = None
        if keep_awake:
            self.wake()
        self.device.shell('am start -n ' + ACTIVITY +
                          ' -a android.intent.action.MAIN -c android.intent.category.LAUNCHER')
        self._thread = threading.Thread(target=self._run, name='quest-logcat', daemon=True)
        self._thread.start()

    def wake(self) -> None:
        self.device.shell('input keyevent KEYCODE_WAKEUP')

    def _run(self) -> None:
        try:
            # Reject the initial tail line and old/delayed source events using
            # their epoch timestamps, rather than relying on -T 0 semantics.
            self.device.shell('logcat -T 1 -v epoch -s ' + TAG + ':I', self._read_stream)
        except Exception as exc:
            if self._running.is_set():
                self.error = str(exc)
        finally:
            self._running.clear()

    def _read_stream(self, connection: Any) -> None:
        self._connection = connection
        # Only the ADB connection/command handshake has a finite timeout. The
        # live stream waits for new source lines and stop() interrupts its socket.
        connection.socket.settimeout(None)
        stream = connection.socket.makefile('rb')
        try:
            while self._running.is_set():
                line = stream.readline()
                if not line:
                    if self._running.is_set():
                        self.error = (
                            'Quest ADB log stream closed; reconnect and restart the input node')
                    break
                self.buffer.accept_line(line.decode('utf-8', errors='replace').strip())
        finally:
            stream.close()
            connection.close()

    def stop(self) -> None:
        self._running.clear()
        if self._connection is not None:
            try:
                self._connection.socket.shutdown(socket.SHUT_RDWR)
            except (OSError, AttributeError):
                pass
            self._connection.close()
        self._thread.join(timeout=1.0)
