#!/usr/bin/env python3
import argparse
import math
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from bar_msgs.msg import MITCommand
from controller_manager_msgs.srv import ListControllers
from controller_manager_msgs.srv import SwitchController


JOINTS = [
    'left_shoulder_pitch', 'left_shoulder_roll', 'left_shoulder_yaw',
    'left_elbow_pitch', 'left_wrist_yaw', 'left_wrist_roll', 'left_wrist_pitch',
    'right_shoulder_pitch', 'right_shoulder_roll', 'right_shoulder_yaw',
    'right_elbow_pitch', 'right_wrist_yaw', 'right_wrist_roll', 'right_wrist_pitch',
    'left_gripper', 'right_gripper',
]


SLAVE_NAMESPACE = '/slave'
GRIPPER_MIN_POSITION_M = 0.0
GRIPPER_MAX_POSITION_M = 0.047
DEFAULT_MAX_SPEED_M_PER_S = 2.0 * (GRIPPER_MAX_POSITION_M - GRIPPER_MIN_POSITION_M)


class SingleLiteGripperMirror(Node):
    def __init__(self, args):
        super().__init__('single_lite_gripper_mirror')
        self.args = args
        self.positions = {}
        self.remote_active = False
        self.stop_requested = False
        self.right_cmd = None

        self.joint_states_topic = f'{SLAVE_NAMESPACE}/lite/joint_states'
        self.command_topic = f'{SLAVE_NAMESPACE}/remote_policy_controller/command'
        self.controller_manager = f'{SLAVE_NAMESPACE}/controller_manager'

        self.pub = self.create_publisher(MITCommand, self.command_topic, 4)
        self.create_subscription(JointState, self.joint_states_topic, self.on_joint_state, 10)
        self.switch_client = self.create_client(
            SwitchController, f'{self.controller_manager}/switch_controller')
        self.list_client = self.create_client(
            ListControllers, f'{self.controller_manager}/list_controllers')

    def on_joint_state(self, msg):
        for name, position in zip(msg.name, msg.position):
            self.positions[name] = float(position)

    def wait_for_joint_state(self):
        deadline = time.monotonic() + self.args.state_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if 'left_gripper' in self.positions and 'right_gripper' in self.positions:
                self.right_cmd = self.positions['right_gripper']
                return
        raise RuntimeError(
            f'timed out waiting for {self.joint_states_topic} gripper positions')

    def controller_state(self, name):
        if not self.list_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(
                f'{self.controller_manager}/list_controllers is unavailable')
        future = self.list_client.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=8.0)
        if not future.done():
            raise RuntimeError('list_controllers timed out')
        response = future.result()
        if response is None:
            raise RuntimeError('list_controllers returned no response')
        for controller in response.controller:
            if controller.name == name:
                return controller.state
        return None

    def switch(self, activate, deactivate):
        if not self.switch_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(
                f'{self.controller_manager}/switch_controller is unavailable')
        request = SwitchController.Request()
        request.activate_controllers = list(activate)
        request.deactivate_controllers = list(deactivate)
        request.strictness = SwitchController.Request.STRICT
        request.activate_asap = True
        request.timeout.sec = 5
        request.timeout.nanosec = 0
        future = self.switch_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=8.0)
        if not future.done():
            raise RuntimeError('controller switch timed out')
        response = future.result()
        if response is None or not response.ok:
            message = '' if response is None else response.message
            raise RuntimeError(f'controller switch failed: {message}')
        if 'remote_policy_controller' in activate:
            self.remote_active = True
        if 'remote_policy_controller' in deactivate:
            self.remote_active = False

    def publish_command(self, right_position, right_velocity=0.0, kp=None, kd=None):
        msg = MITCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = list(JOINTS)
        n = len(JOINTS)
        msg.position = [0.0] * n
        msg.velocity = [0.0] * n
        msg.effort = [0.0] * n
        msg.stiffness = [0.0] * n
        msg.damping = [0.0] * n

        i = JOINTS.index('right_gripper')
        msg.position[i] = self.clamp_opening(right_position)
        msg.velocity[i] = float(right_velocity)
        msg.stiffness[i] = float(self.args.kp if kp is None else kp)
        msg.damping[i] = float(self.args.kd if kd is None else kd)

        self.pub.publish(msg)

    def run(self):
        self.wait_for_joint_state()
        self.get_logger().info(
            f'start left={self.positions["left_gripper"]:.4f} '
            f'right={self.positions["right_gripper"]:.4f}; '
            f'{self.command_topic}: slave left gripper passive, '
            'slave right gripper mirrors slave left')

        for _ in range(5):
            self.publish_command(self.positions['right_gripper'], kp=0.0, kd=0.0)
            rclpy.spin_once(self, timeout_sec=0.02)

        remote_state = self.controller_state('remote_policy_controller')
        if remote_state == 'active':
            self.remote_active = True
            self.get_logger().warn(
                'remote_policy_controller was already active; will restore zero_torque_controller on exit')
        else:
            self.switch(['remote_policy_controller'], ['zero_torque_controller'])
            self.get_logger().info('remote_policy_controller active')

        period = 1.0 / self.args.rate
        last_left = self.positions['left_gripper']
        next_log = 0.0
        start = time.monotonic()
        last_tick = start
        try:
            while rclpy.ok() and not self.stop_requested:
                loop_start = time.monotonic()
                dt = max(1e-4, loop_start - last_tick)
                last_tick = loop_start
                rclpy.spin_once(self, timeout_sec=0.0)

                left = self.clamp_opening(self.positions.get('left_gripper', last_left))
                if self.args.invert:
                    target = GRIPPER_MIN_POSITION_M + GRIPPER_MAX_POSITION_M - left
                else:
                    target = left

                previous_cmd = self.right_cmd if self.right_cmd is not None else target
                if self.args.max_speed <= 0.0:
                    step = target - previous_cmd
                else:
                    max_step = self.args.max_speed * dt
                    step = max(-max_step, min(max_step, target - previous_cmd))
                self.right_cmd = self.clamp_opening(previous_cmd + step)
                velocity = step / dt if dt > 0.0 else 0.0
                self.publish_command(self.right_cmd, velocity)

                now = time.monotonic()
                if now - start >= next_log:
                    right = self.positions.get('right_gripper', math.nan)
                    self.get_logger().info(
                        f'left={left:.4f} target={target:.4f} '
                        f'right_cmd={self.right_cmd:.4f} right={right:.4f}')
                    next_log += self.args.log_period

                last_left = left
                sleep_s = period - (time.monotonic() - loop_start)
                if sleep_s > 0.0:
                    time.sleep(sleep_s)
        finally:
            self.restore_zero_torque()

        if self.stop_requested:
            raise KeyboardInterrupt

    def restore_zero_torque(self):
        hold = self.positions.get('right_gripper', self.right_cmd or 0.0)
        for _ in range(10):
            self.publish_command(hold, kp=0.0, kd=0.0)
            rclpy.spin_once(self, timeout_sec=0.01)
        if self.remote_active:
            self.switch(['zero_torque_controller'], ['remote_policy_controller'])
            self.get_logger().info('zero_torque_controller restored; remote_policy_controller inactive')

    def request_stop(self):
        self.stop_requested = True

    @staticmethod
    def clamp_opening(value):
        return float(max(GRIPPER_MIN_POSITION_M, min(GRIPPER_MAX_POSITION_M, value)))


def parse_args():
    parser = argparse.ArgumentParser(
        description='Slave Lite gripper teleop: passive left gripper drives right gripper.')
    parser.add_argument('--rate', type=float, default=100.0)
    parser.add_argument('--kp', type=float, default=10.0)
    parser.add_argument('--kd', type=float, default=1.0)
    parser.add_argument('--max-speed', type=float, default=DEFAULT_MAX_SPEED_M_PER_S,
                        help='max right-gripper opening speed in m/s; 0 disables software slew limiting')
    parser.add_argument('--log-period', type=float, default=0.25)
    parser.add_argument('--state-timeout', type=float, default=5.0)
    parser.add_argument('--invert', action='store_true',
                        help='drive right_gripper to 1 - left_gripper')
    return parser.parse_args()


def main():
    args = parse_args()
    if args.rate <= 0.0:
        print('--rate must be positive', file=sys.stderr)
        return 2

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = SingleLiteGripperMirror(args)

    def handle_signal(signum, _frame):
        node.get_logger().warn(f'received signal {signum}; restoring zero torque')
        node.request_stop()

    old_sigint = signal.signal(signal.SIGINT, handle_signal)
    old_sigterm = signal.signal(signal.SIGTERM, handle_signal)
    try:
        node.run()
    except KeyboardInterrupt:
        node.get_logger().warn('interrupted')
        try:
            node.restore_zero_torque()
        except Exception as exc:
            node.get_logger().error(f'failed to restore zero torque after interrupt: {exc}')
        return 130
    except Exception as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        signal.signal(signal.SIGINT, old_sigint)
        signal.signal(signal.SIGTERM, old_sigterm)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
