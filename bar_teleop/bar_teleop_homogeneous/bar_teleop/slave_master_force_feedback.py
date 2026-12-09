#!/usr/bin/env python3
"""
Slave-to-master force feedback bridge for dual Lite teleop.

The existing master_slave_bridge sends master positions to the slave. This
node sends slave measured effort back to the master's RemotePolicyController
as effort-only MIT commands. The default joint set is the two grippers, but
the implementation is joint-list driven so full-body feedback can be enabled
later by configuration.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
import time

from bar_msgs.msg import MITCommand
from bar_teleop.master_slave_bridge import TELEOP_JOINTS
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile
from sensor_msgs.msg import JointState


DEFAULT_FEEDBACK_JOINTS: tuple[str, ...] = ("left_gripper", "right_gripper")
RUNTIME_FLOAT_PARAMETERS = frozenset((
    "feedback_scale",
    "feedback_sign",
    "max_effort",
    "effort_deadband",
    "lowpass_cutoff_hz",
    "master_damping",
    "effort_slew_rate",
    "slave_state_timeout_ms",
    "master_state_timeout_ms",
))


@dataclass(frozen=True)
class ForceFeedbackConfig:
    joint_names: tuple[str, ...] = TELEOP_JOINTS
    feedback_joints: tuple[str, ...] = DEFAULT_FEEDBACK_JOINTS
    feedback_scale: float = 1.0
    feedback_sign: float = -1.0
    max_effort: float = 0.25
    effort_deadband: float = 0.04
    lowpass_cutoff_hz: float = 2.0
    master_damping: float = 0.6
    effort_slew_rate: float = 0.8
    slave_state_timeout_s: float = 0.1
    master_state_timeout_s: float = 0.1

    def __post_init__(self) -> None:
        if not self.joint_names:
            raise ValueError("joint_names must be non-empty")
        duplicates = sorted({
            name for name in self.joint_names if self.joint_names.count(name) > 1
        })
        if duplicates:
            raise ValueError(f"joint_names contains duplicates: {duplicates}")
        missing = [name for name in self.feedback_joints if name not in self.joint_names]
        if missing:
            raise ValueError(f"feedback_joints not present in joint_names: {missing}")
        if self.feedback_scale < 0.0:
            raise ValueError("feedback_scale must be non-negative")
        if self.max_effort < 0.0:
            raise ValueError("max_effort must be non-negative")
        if self.effort_deadband < 0.0:
            raise ValueError("effort_deadband must be non-negative")
        if self.lowpass_cutoff_hz < 0.0:
            raise ValueError("lowpass_cutoff_hz must be non-negative")
        if self.master_damping < 0.0:
            raise ValueError("master_damping must be non-negative")
        if self.effort_slew_rate < 0.0:
            raise ValueError("effort_slew_rate must be non-negative")
        if self.slave_state_timeout_s < 0.0:
            raise ValueError("slave_state_timeout_s must be non-negative")
        if self.master_state_timeout_s < 0.0:
            raise ValueError("master_state_timeout_s must be non-negative")


class LowpassEffortMapper:
    def __init__(self, config: ForceFeedbackConfig) -> None:
        self._config = config
        self._filtered: dict[str, float] = {
            name: 0.0 for name in config.feedback_joints
        }
        self._last_output: dict[str, float] = {
            name: 0.0 for name in config.feedback_joints
        }

    @property
    def config(self) -> ForceFeedbackConfig:
        return self._config

    @property
    def filtered(self) -> dict[str, float]:
        return dict(self._filtered)

    def update_config(self, config: ForceFeedbackConfig) -> None:
        self._config = config
        for name in config.feedback_joints:
            self._filtered.setdefault(name, 0.0)
            self._last_output.setdefault(name, 0.0)
        stale = [name for name in self._filtered if name not in config.feedback_joints]
        for name in stale:
            del self._filtered[name]
            del self._last_output[name]

    def reset(self) -> None:
        for name in self._filtered:
            self._filtered[name] = 0.0
            self._last_output[name] = 0.0

    def map_efforts(
        self,
        slave_efforts: dict[str, float],
        dt: float | None,
    ) -> dict[str, float]:
        out: dict[str, float] = {}
        for name in self._config.feedback_joints:
            raw = float(slave_efforts.get(name, 0.0))
            if not math.isfinite(raw):
                raw = 0.0
            if abs(raw) < self._config.effort_deadband:
                raw = 0.0

            filtered = self._apply_lowpass(name, raw, dt)
            effort = (
                self._config.feedback_sign *
                self._config.feedback_scale *
                filtered
            )
            effort = clamp(effort, -self._config.max_effort, self._config.max_effort)
            effort = self._apply_slew_limit(name, effort, dt)
            out[name] = effort
        return out

    def _apply_lowpass(self, name: str, value: float, dt: float | None) -> float:
        cutoff = self._config.lowpass_cutoff_hz
        if cutoff <= 0.0 or dt is None or dt <= 0.0:
            self._filtered[name] = value
            return value

        rc = 1.0 / (2.0 * math.pi * cutoff)
        alpha = dt / (rc + dt)
        alpha = clamp(alpha, 0.0, 1.0)
        filtered = self._filtered[name] + alpha * (value - self._filtered[name])
        self._filtered[name] = filtered
        return filtered

    def _apply_slew_limit(self, name: str, value: float, dt: float | None) -> float:
        slew_rate = self._config.effort_slew_rate
        previous = self._last_output.get(name, 0.0)
        if slew_rate <= 0.0 or dt is None or dt <= 0.0:
            self._last_output[name] = value
            return value

        max_step = slew_rate * dt
        limited = previous + clamp(value - previous, -max_step, max_step)
        self._last_output[name] = limited
        return limited


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def build_effort_command(
    joint_names: tuple[str, ...],
    master_positions: dict[str, float],
    feedback_efforts: dict[str, float],
    stamp,
    feedback_damping: dict[str, float] | None = None,
) -> MITCommand:
    msg = MITCommand()
    msg.header.stamp = stamp
    msg.joint_names = list(joint_names)
    n = len(joint_names)
    msg.position = [float(master_positions.get(name, 0.0)) for name in joint_names]
    msg.velocity = [0.0] * n
    msg.effort = [float(feedback_efforts.get(name, 0.0)) for name in joint_names]
    msg.stiffness = [0.0] * n
    msg.damping = [
        float((feedback_damping or {}).get(name, 0.0)) for name in joint_names
    ]
    return msg


class SlaveMasterForceFeedback(Node):
    def __init__(self) -> None:
        super().__init__("slave_master_force_feedback")

        self.declare_parameter("slave_joint_states_topic", "/slave/lite/joint_states")
        self.declare_parameter("master_joint_states_topic", "/master/lite/joint_states")
        self.declare_parameter(
            "master_command_topic", "/master/remote_policy_controller/command")
        self.declare_parameter("publish_rate_hz", 50.0)
        self.declare_parameter("joint_names", list(TELEOP_JOINTS))
        self.declare_parameter("feedback_joints", list(DEFAULT_FEEDBACK_JOINTS))
        self.declare_parameter("feedback_scale", 1.0)
        self.declare_parameter("feedback_sign", -1.0)
        self.declare_parameter("max_effort", 0.25)
        self.declare_parameter("effort_deadband", 0.04)
        self.declare_parameter("lowpass_cutoff_hz", 2.0)
        self.declare_parameter("master_damping", 0.6)
        self.declare_parameter("effort_slew_rate", 0.8)
        self.declare_parameter("slave_state_timeout_ms", 100)
        self.declare_parameter("master_state_timeout_ms", 100)

        joint_names = tuple(str(v) for v in self.get_parameter("joint_names").value)
        feedback_joints = tuple(
            str(v) for v in self.get_parameter("feedback_joints").value)
        self._config = ForceFeedbackConfig(
            joint_names=joint_names,
            feedback_joints=feedback_joints,
            feedback_scale=float(self.get_parameter("feedback_scale").value),
            feedback_sign=float(self.get_parameter("feedback_sign").value),
            max_effort=float(self.get_parameter("max_effort").value),
            effort_deadband=float(self.get_parameter("effort_deadband").value),
            lowpass_cutoff_hz=float(self.get_parameter("lowpass_cutoff_hz").value),
            master_damping=float(self.get_parameter("master_damping").value),
            effort_slew_rate=float(self.get_parameter("effort_slew_rate").value),
            slave_state_timeout_s=(
                float(self.get_parameter("slave_state_timeout_ms").value) * 1e-3
            ),
            master_state_timeout_s=(
                float(self.get_parameter("master_state_timeout_ms").value) * 1e-3
            ),
        )
        self._mapper = LowpassEffortMapper(self._config)

        slave_topic = self.get_parameter(
            "slave_joint_states_topic").get_parameter_value().string_value
        master_state_topic = self.get_parameter(
            "master_joint_states_topic").get_parameter_value().string_value
        master_command_topic = self.get_parameter(
            "master_command_topic").get_parameter_value().string_value
        rate_hz = float(self.get_parameter("publish_rate_hz").value)

        self._joint_index = {
            name: index for index, name in enumerate(self._config.joint_names)
        }
        self._slave_efforts: dict[str, float] = {}
        self._master_positions: dict[str, float] = {}
        self._last_slave_state: float | None = None
        self._last_master_state: float | None = None
        self._last_filter_update: float | None = None
        self._warned_slave_stale = False
        self._warned_master_stale = False
        self.add_on_set_parameters_callback(self._on_parameter_update)

        self.create_subscription(
            JointState, slave_topic, self._on_slave_joint_state, QoSProfile(depth=10))
        self.create_subscription(
            JointState, master_state_topic, self._on_master_joint_state, QoSProfile(depth=10))
        self._pub = self.create_publisher(MITCommand, master_command_topic, QoSProfile(depth=4))

        period = 1.0 / max(rate_hz, 1.0)
        self.create_timer(period, self._publish_feedback)

        self.get_logger().info(
            f"Force feedback: {slave_topic} effort -> {master_command_topic} "
            f"@ {rate_hz:.1f} Hz joints={list(self._config.feedback_joints)} "
            f"scale={self._config.feedback_scale} sign={self._config.feedback_sign} "
            f"max_effort={self._config.max_effort} "
            f"master_damping={self._config.master_damping}")

    def _on_slave_joint_state(self, msg: JointState) -> None:
        effort_by_name = dict(zip(msg.name, msg.effort, strict=False))
        for name in self._config.feedback_joints:
            self._slave_efforts[name] = float(effort_by_name.get(name, 0.0))
        self._last_slave_state = time.monotonic()

    def _on_master_joint_state(self, msg: JointState) -> None:
        for name, position in zip(msg.name, msg.position, strict=False):
            if name in self._joint_index:
                self._master_positions[name] = float(position)
        self._last_master_state = time.monotonic()

    def _publish_feedback(self) -> None:
        now = time.monotonic()
        if not self._states_fresh(now):
            self._mapper.reset()
            self._last_filter_update = None
            return

        dt = None if self._last_filter_update is None else now - self._last_filter_update
        self._last_filter_update = now
        feedback_efforts = self._mapper.map_efforts(self._slave_efforts, dt)
        feedback_damping = {
            name: self._config.master_damping for name in self._config.feedback_joints
        }
        msg = build_effort_command(
            self._config.joint_names,
            self._master_positions,
            feedback_efforts,
            self.get_clock().now().to_msg(),
            feedback_damping,
        )
        self._pub.publish(msg)

    def _on_parameter_update(
        self, parameters: list[Parameter]
    ) -> SetParametersResult:
        static_parameters = {
            "slave_joint_states_topic",
            "master_joint_states_topic",
            "master_command_topic",
            "publish_rate_hz",
            "joint_names",
            "feedback_joints",
        }
        changed_static = sorted(
            param.name for param in parameters if param.name in static_parameters
        )
        if changed_static:
            return SetParametersResult(
                successful=False,
                reason=(
                    "Changing static force-feedback parameters at runtime is "
                    f"not supported: {changed_static}"
                ),
            )

        values: dict[str, float] = {}
        for param in parameters:
            if param.name in RUNTIME_FLOAT_PARAMETERS:
                if param.type_ not in (
                    Parameter.Type.DOUBLE,
                    Parameter.Type.INTEGER,
                ):
                    return SetParametersResult(
                        successful=False,
                        reason=f"{param.name} must be numeric",
                    )
                values[param.name] = float(param.value)

        if not values:
            return SetParametersResult(successful=True)

        try:
            config = replace(
                self._config,
                feedback_scale=values.get(
                    "feedback_scale", self._config.feedback_scale),
                feedback_sign=values.get(
                    "feedback_sign", self._config.feedback_sign),
                max_effort=values.get("max_effort", self._config.max_effort),
                effort_deadband=values.get(
                    "effort_deadband", self._config.effort_deadband),
                lowpass_cutoff_hz=values.get(
                    "lowpass_cutoff_hz", self._config.lowpass_cutoff_hz),
                master_damping=values.get(
                    "master_damping", self._config.master_damping),
                effort_slew_rate=values.get(
                    "effort_slew_rate", self._config.effort_slew_rate),
                slave_state_timeout_s=(
                    values.get(
                        "slave_state_timeout_ms",
                        self._config.slave_state_timeout_s * 1000.0,
                    ) * 1e-3
                ),
                master_state_timeout_s=(
                    values.get(
                        "master_state_timeout_ms",
                        self._config.master_state_timeout_s * 1000.0,
                    ) * 1e-3
                ),
            )
        except ValueError as exc:
            return SetParametersResult(successful=False, reason=str(exc))

        self._config = config
        self._mapper.update_config(config)
        self.get_logger().info(
            "Updated force feedback tuning: "
            f"scale={config.feedback_scale:.4g} "
            f"sign={config.feedback_sign:.4g} "
            f"max_effort={config.max_effort:.4g} "
            f"deadband={config.effort_deadband:.4g} "
            f"lowpass={config.lowpass_cutoff_hz:.4g}Hz "
            f"master_damping={config.master_damping:.4g} "
            f"slew={config.effort_slew_rate:.4g}")
        return SetParametersResult(successful=True)

    def _states_fresh(self, now: float) -> bool:
        slave_fresh = self._stamp_is_fresh(
            self._last_slave_state, now, self._config.slave_state_timeout_s)
        master_fresh = self._stamp_is_fresh(
            self._last_master_state, now, self._config.master_state_timeout_s)

        if not slave_fresh:
            if not self._warned_slave_stale:
                self.get_logger().warn(
                    "Slave joint state effort is missing or stale; suppressing feedback.")
                self._warned_slave_stale = True
        else:
            self._warned_slave_stale = False

        if not master_fresh:
            if not self._warned_master_stale:
                self.get_logger().warn(
                    "Master joint state position is missing or stale; suppressing feedback.")
                self._warned_master_stale = True
        else:
            self._warned_master_stale = False

        return slave_fresh and master_fresh

    @staticmethod
    def _stamp_is_fresh(stamp: float | None, now: float, timeout: float) -> bool:
        if stamp is None:
            return False
        return timeout <= 0.0 or (now - stamp) <= timeout


def main() -> None:
    rclpy.init()
    try:
        node = SlaveMasterForceFeedback()
    except Exception:
        rclpy.shutdown()
        raise

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
