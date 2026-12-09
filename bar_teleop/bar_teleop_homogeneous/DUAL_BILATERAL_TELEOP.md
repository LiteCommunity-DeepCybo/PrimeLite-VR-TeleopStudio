# Lite 双机同构主从遥操

本文档是双机同构主从遥操的技术参考和操作入口。所有路径均从工作区根目录开始。

最后验证状态：主从跟随可用；从臂低频振动仍作为后续控制优化项。

## 1. 目标

在同一台主控 PC 上连接两台 BAR Lite，实现单边位置主从映射：

- master: 操作者拖动主臂，最终控制器为 `zero_torque_controller`。
- slave: 从臂通过 `remote_policy_controller` 跟随 master 的 ROS 控制坐标。

默认桥接只做 master position 到 slave MIT position command 的实时映射。
可选夹爪力反馈模式会增加 slave effort 到 master MIT effort command 的反向
通道；v1 只反馈双夹爪，但 joint list 参数可扩展到更多关节。

## 2. 硬件拓扑

当前双 Lite 映射：

| Role | Namespace | Left CAN | Right CAN | Hardware profile | Local calibration |
|---|---|---|---|---|---|
| master | `/master` | `can0` | `can1` | `src/bar_ros2/lite_config/lite_hardware_master.yaml` | `src/bar_ros2/lite_config/calibration_master.yaml` |
| slave | `/slave` | `can2` | `can3` | `src/bar_ros2/lite_config/lite_hardware_slave.yaml` | `src/bar_ros2/lite_config/calibration_slave.yaml` |

Motor ID ranges with grippers installed:

| Side | Arm joints | Gripper |
|---|---:|---:|
| Left arm bus | `11..17` | `18` |
| Right arm bus | `21..27` | `28` |

Read-only discovery:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run bar_robstride robstride_discover --iface can0 --scan-from 11 --scan-to 18
ros2 run bar_robstride robstride_discover --iface can1 --scan-from 21 --scan-to 28
ros2 run bar_robstride robstride_discover --iface can2 --scan-from 11 --scan-to 18
ros2 run bar_robstride robstride_discover --iface can3 --scan-from 21 --scan-to 28
```

## 3. Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select \
  bar_bringup_lite \
  bar_teleop \
  bar_robstride \
  lite_urdf
source install/setup.bash
```

## 4. Standard Startup

Use two terminals.

Terminal A - CAN, controller stacks, and bridge:

```bash
sudo -v
src/bar_ros2/bar_bringup_lite/scripts/setup_can_dual.sh
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch bar_bringup_lite dual_bilateral.launch.py start_bridge:=true
```

To enable gripper force feedback, add `start_force_feedback:=true`:

```bash
ros2 launch bar_bringup_lite dual_bilateral.launch.py \
  start_bridge:=true \
  start_force_feedback:=true
```

Force feedback is intentionally opt-in. Start without it for a baseline
master-to-slave position test, then enable it after the grippers are calibrated
and the normal command stream is stable.

力反馈默认关闭。建议先验证基础 master-to-slave 位置跟随，再在夹爪标定和命令
流稳定后启用 `start_force_feedback:=true`。

Terminal B - verify controllers and run the looping gated FSM:

```bash
src/bar_ros2/ops/lite/scripts/verify_dual_controllers.sh
src/bar_ros2/ops/lite/scripts/bilateral_fsm_ready.sh --valid-segments-to-collect 10
```

Omit `--valid-segments-to-collect` for an infinite collection loop.

For a single saved-segment validation pass:

```bash
src/bar_ros2/ops/lite/scripts/bilateral_fsm_ready.sh --valid-segments-to-collect 1
```

The FSM sequence repeats until the target number of valid saved segments or
**[Ctrl+C]**:

```text
reset before every segment:
  master: <any mode> -> zero_torque -> damping
  slave : <any mode> -> zero_torque -> damping

master: damping -> standby
slave : damping -> standby
wait until both standby_controller/state topics report is_finished: true
wait for keyboard **[Enter]** to START
check freshness of fixed recorder inputs and runtime-discovered subscriptions
TELEOP_START_DELAY_SEC countdown, default 3s
master: standby -> zero_torque
slave : standby -> remote_policy

with force feedback enabled:
  master: standby -> remote_policy
  slave : standby -> remote_policy

publish:
  /to_robodriver/start_collect  = true
  /to_robodriver/finish_collect = false

wait for keyboard **[Enter]** to FINISH this segment
publish:
  /to_robodriver/start_collect  = false
  /to_robodriver/finish_collect = true

wait for keyboard **[Y/y]** or **[N/n]** to affirm this segment
publish:
  /to_robodriver/affirm_to_collect = true   # **[Y/y]**
  /to_robodriver/affirm_to_collect = false  # **[N/n]**
update saved-segment counter:
  **[Y/y]** increments the counter
  **[N/n]** does not increment the counter

loop back immediately; the next segment again starts with
  <any mode> -> zero_torque -> damping -> standby

on valid saved segment target completion or **[Ctrl+C]**:
  publish finish_collect=true if the segment is still collecting
  master/slave -> damping
  sleep 5 seconds
  master/slave -> zero_torque
```

At the beginning of every segment, the FSM deliberately forces both robots through
`zero_torque_controller` and then `damping_controller`, even if they were
already in damping. This re-triggers the damping preset motion so each data
segment starts from a more repeatable posture. The FSM waits at standby until
the operator presses **[Enter]** to start. Before opening the recorder window,
it checks the fixed required recorder inputs and any extra subscriptions
discovered from `/deepcybo_lite_ros2_driver` at runtime. The fixed list covers
the head, left-wrist, and right-wrist compressed camera streams,
`/slave/lite/joint_states`, and `/slave/remote_policy_controller/command`. If a
topic has no fresh sample within 5 seconds, it prints a WARNING to check node
health and hardware connections. The warning does not block the operator. Then
the FSM starts teleop after the countdown so the operator can put hands back on
the master arm during that countdown. Press **[Enter]** again when the current
collection segment should
end; the FSM publishes the finish event, waits for a case-insensitive
**[Y/y]** or **[N/n]** quality decision, publishes that decision, and then
immediately begins preparing the next standby gate unless the number of saved
segments has reached `--valid-segments-to-collect`. Use **[Ctrl+C]** to leave
the loop. Normal target completion and **[Ctrl+C]** both perform the same
graceful exit: damping for 5 seconds, then zero torque.

Operator prompts default to Chinese. Use `--language en` or
`BILATERAL_FSM_LANGUAGE=en` for English output. Important choices are colored by
default: **[Y/save]** is green and **[N/discard]** is red. Use `--no-color`,
`NO_COLOR=1`, or `BILATERAL_FSM_NO_COLOR=1` for plain logs.

操作员提示默认中文。需要英文输出时使用 `--language en` 或
`BILATERAL_FSM_LANGUAGE=en`。关键选择默认带颜色：**[Y/保存]** 为绿色，
**[N/丢弃]** 为红色。如需纯文本日志，使用 `--no-color`、`NO_COLOR=1` 或
`BILATERAL_FSM_NO_COLOR=1`。

The successful saved-segment counter is printed prominently in bold green and
only increases after **[Y/y]** confirmation.

成功保存段数会以绿色加粗醒目显示，并且只在输入 **[Y/y]** 确认保存后累计。

Undefined keyboard input reprints the same prompt at every gate until a valid
key is entered: an empty **[Enter]** line for start/finish gates, and exact
single-character **[Y/y]** or **[N/n]** input for the quality decision.

所有键盘 gate 中，未定义输入都会重新打印同一个输入提示，直到输入合法按键：
开始/结束 gate 为空行 **[Enter]**，质量确认 gate 为精确的单字符 **[Y/y]**
或 **[N/n]**。

To verify recorder handshakes, echo these topics while running the FSM:

```bash
ros2 topic echo /to_robodriver/start_collect std_msgs/msg/Bool
ros2 topic echo /to_robodriver/finish_collect std_msgs/msg/Bool
ros2 topic echo /to_robodriver/affirm_to_collect std_msgs/msg/Bool
```

Recorder-side integration details are in
`src/bar_ros2/ops/lite/ROBODRIVER_HANDOFF.md`.

## 5. Data Flow

```text
/master/lite/joint_states
  -> bar_teleop/master_slave_bridge
  -> /slave/remote_policy_controller/command
  -> /slave/remote_policy_controller

/slave/lite/joint_states effort
  -> bar_teleop/slave_master_force_feedback
  -> /master/remote_policy_controller/command
  -> /master/remote_policy_controller
```

Bridge defaults:

| Parameter | Default |
|---|---:|
| `master_joint_states_topic` | `/master/lite/joint_states` |
| `slave_command_topic` | `/slave/remote_policy_controller/command` |
| `publish_rate_hz` | `50.0` |
| `stiffness` | `20.0` |
| `damping` | `2.0` |
| `wrap_to_pi` | `true` |

Arm joints are wrapped to `(-pi, pi]`. Gripper positions are clamped to
the URDF prismatic opening range in meters (`0.0` to `0.047`).

Force-feedback defaults:

| Parameter | Default |
|---|---:|
| `slave_joint_states_topic` | `/slave/lite/joint_states` |
| `master_joint_states_topic` | `/master/lite/joint_states` |
| `master_command_topic` | `/master/remote_policy_controller/command` |
| `feedback_joints` | `["left_gripper", "right_gripper"]` |
| `feedback_scale` | `1.0` |
| `feedback_sign` | `-1.0` |
| `max_effort` | `0.25` |
| `effort_deadband` | `0.04` |
| `lowpass_cutoff_hz` | `2.0` |
| `master_damping` | `0.6` |
| `effort_slew_rate` | `0.8` |

The feedback node publishes full `MITCommand` messages with `stiffness=0`; the
configured feedback joints receive nonzero effort and damping.

Runtime-tunable feedback parameters can be adjusted without restarting the
launch:

```bash
ros2 param set /slave_master_force_feedback feedback_scale 0.15
ros2 param set /slave_master_force_feedback max_effort 0.20
ros2 param set /slave_master_force_feedback effort_deadband 0.06
ros2 param set /slave_master_force_feedback lowpass_cutoff_hz 1.5
ros2 param set /slave_master_force_feedback master_damping 0.03
ros2 param set /slave_master_force_feedback effort_slew_rate 0.5
```

`feedback_joints`, topic names, and publish rate are static; change them in the
launch parameters and restart.

## 6. Runtime Checks

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 control list_controllers --controller-manager /master/controller_manager
ros2 control list_controllers --controller-manager /slave/controller_manager
ros2 topic hz /master/lite/joint_states
ros2 topic hz /slave/lite/joint_states
ros2 topic hz /slave/remote_policy_controller/command
ros2 topic hz /master/remote_policy_controller/command   # force feedback only
```

Expected active controllers during active teleop:

| Stack | Expected active controllers |
|---|---|
| `/master` | `joint_state_broadcaster`, `zero_torque_controller` |
| `/slave` | `joint_state_broadcaster`, `remote_policy_controller` |

With `start_force_feedback:=true`, expected active controllers during active
teleop are:

| Stack | Expected active controllers |
|---|---|
| `/master` | `joint_state_broadcaster`, `remote_policy_controller` |
| `/slave` | `joint_state_broadcaster`, `remote_policy_controller` |

Expected active mode controllers at the START gate:

| Stack | Expected active mode controller |
|---|---|
| `/master` | `standby_controller` |
| `/slave` | `standby_controller` |

## 7. Calibration

Calibration files are local and ignored by Git. Each physical robot should keep
its own measured file:

- `src/bar_ros2/lite_config/calibration_master.yaml`
- `src/bar_ros2/lite_config/calibration_slave.yaml`

Generate them one robot at a time:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select \
  bar_bringup_lite \
  bar_teleop \
  bar_robstride \
  lite_urdf
source install/setup.bash
sudo -v

# Bring up the CAN links needed by the hardware profile being calibrated.
src/bar_ros2/bar_bringup_lite/scripts/setup_can_dual.sh

ros2 launch bar_bringup_lite calibrate.launch.py \
  mode:=arms_grippers \
  hardware_config:=src/bar_ros2/lite_config/lite_hardware_master.yaml \
  output:=src/bar_ros2/lite_config/calibration_master.yaml

ros2 launch bar_bringup_lite calibrate.launch.py \
  mode:=arms_grippers \
  hardware_config:=src/bar_ros2/lite_config/lite_hardware_slave.yaml \
  output:=src/bar_ros2/lite_config/calibration_slave.yaml
```

Gripper endpoint invariant:

```text
closed_position > open_position
```

The bridge does not read calibration YAML directly. It consumes already
calibrated ROS control coordinates from `/master/lite/joint_states`.

The calibration tool always overwrites the output YAML with this run's sampled
values. If it warns about low sweep or missing samples, re-run calibration
before bilateral teleop.

## 8. Stop Cleanly

Prefer **[Ctrl+C]** in the launch terminal. If stale processes keep CAN busy:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
pkill -INT -f 'ros2 launch|ros2 run|dual_bilateral.launch.py|real.launch.py|ros2_control_node|master_slave_bridge|slave_master_force_feedback|robot_state_publisher|mode_manager|joy_node|(^|[ /])spawner([ ]|$)' 2>/dev/null || true
sleep 2
pkill -TERM -f 'ros2 launch|ros2 run|dual_bilateral.launch.py|real.launch.py|ros2_control_node|master_slave_bridge|slave_master_force_feedback|robot_state_publisher|mode_manager|joy_node|(^|[ /])spawner([ ]|$)' 2>/dev/null || true
ros2 daemon stop 2>/dev/null || true
ros2 daemon start
ros2 node list
```

Do not start a new hardware stack while old `/master` or `/slave` nodes remain.

## 9. Troubleshooting

| Symptom | Likely cause | Check |
|---|---|---|
| CAN open fails on `canN` | Interface is down or profile points at the wrong bus | `ip -br link show type can`; run `setup_can_dual.sh` |
| Slave does not follow | FSM has not switched slave to `remote_policy_controller` | `ros2 control list_controllers --controller-manager /slave/controller_manager` |
| Command stream stale | Bridge is not publishing fast enough | `ros2 topic hz /slave/remote_policy_controller/command` should be near 50 Hz |
| No force feedback on master gripper | Feedback node is not running or master is not in `remote_policy_controller` | Use `start_force_feedback:=true`; check `/master/remote_policy_controller/command` |
| Force feedback feels too strong | Scale or cap is high for the current gripper | Lower `feedback_scale` or `max_effort` with `ros2 param set /slave_master_force_feedback ...` |
| Force feedback chatters | Effort signal is noisy or slew limit is too loose | Increase `effort_deadband`, lower `lowpass_cutoff_hz`, or lower `effort_slew_rate` |
| Master/slave roles swapped | CAN mapping or hardware profile is wrong | Check `lite_hardware_master.yaml` and `lite_hardware_slave.yaml` |
| Gripper opens when commanded closed | Local gripper endpoints are swapped | Check `closed_position > open_position` |
| Low-frequency vibration | Current fixed K/D and 50 Hz step command can excite the mechanism | Try lower bridge K/D or command filtering in a follow-up |


## 10. Gripper Force Feedback Configuration

The `slave_master_force_feedback` node reads left/right gripper opening from
the slave and injects opposing effort into the master gripper command stream.
All numeric parameters listed below can be adjusted at runtime without restart.

### 10.1 Runtime Tuning (CLI)

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

| Parameter | Default | Effect | When to adjust |
|---|---|---|---|
| `feedback_scale` | `1.0` | Multiplier on feedback effort. Higher = stiffer resistance. | Too weak → raise; too aggressive → lower. |
| `feedback_sign` | `-1.0` | Direction sign. Usually `-1.0` so closing the gripper receives opposing effort. | Swap if feedback direction feels reversed. |
| `max_effort` | `0.25` | Absolute cap on feedback effort per joint. | Chunky gripper -> raise; delicate gripper -> lower. |
| `effort_deadband` | `0.04` | Effort magnitude below which feedback is zeroed. | Eliminates tiny force jitter near open. |
| `lowpass_cutoff_hz` | `2.0` | First-order lowpass cutoff on the raw effort signal. | Smoother feel → lower (e.g. 1.0); snappier → higher (e.g. 5.0). |
| `master_damping` | `0.6` | Damping gain per feedback joint injected into the master command stream. | Oscillation → raise; sluggish → lower. |
| `effort_slew_rate` | `0.8` | Per-second max feedback effort change. Prevents torque spikes. | Jerky transitions -> lower; not responsive enough -> raise. |

Examples:

```bash
# Make feedback feel heavier
ros2 param set /slave_master_force_feedback feedback_scale 1.5

# Suppress oscillation
ros2 param set /slave_master_force_feedback master_damping 0.8
ros2 param set /slave_master_force_feedback lowpass_cutoff_hz 1.0

# Check current values
ros2 param dump /slave_master_force_feedback | grep -E 'feedback_scale|master_damping|max_effort|effort_deadband|lowpass_cutoff|effort_slew'
```

### 10.2 Changing Defaults Permanently

Two files hold the defaults. Update both to keep them in sync.

**File 1 — `bar_teleop/bar_teleop_homogeneous/bar_teleop/slave_master_force_feedback.py`**

Dataclass fields (lines ~46–52):

```python
feedback_scale: float = 1.0
feedback_sign: float = -1.0
max_effort: float = 0.25
effort_deadband: float = 0.04
lowpass_cutoff_hz: float = 2.0
master_damping: float = 0.6
effort_slew_rate: float = 0.8
```

`declare_parameter` calls (lines ~204–210) — keep defaults identical:

```python
self.declare_parameter("feedback_scale", 1.0)
self.declare_parameter("feedback_sign", -1.0)
self.declare_parameter("max_effort", 0.25)
self.declare_parameter("effort_deadband", 0.04)
self.declare_parameter("lowpass_cutoff_hz", 2.0)
self.declare_parameter("master_damping", 0.6)
self.declare_parameter("effort_slew_rate", 0.8)
```

**File 2 — `bar_bringup_lite/launch/dual_bilateral.launch.py`**

Node parameters dict (lines ~99–106):

```python
'feedback_scale': 1.0,
'feedback_sign': -1.0,
'max_effort': 0.25,
'effort_deadband': 0.04,
'lowpass_cutoff_hz': 2.0,
'master_damping': 0.6,
'effort_slew_rate': 0.8,
```

After editing, rebuild:

```bash
cd ~/Desktop/bar_ws
colcon build --symlink-install --packages-select bar_teleop bar_bringup_lite
```

### 10.3 Verification

After changing defaults, restart the dual-bilateral launch with force feedback
enabled and confirm the new values are active:

```bash
ros2 param get /slave_master_force_feedback feedback_scale
ros2 param get /slave_master_force_feedback master_damping
```

The node also prints a one-line config summary on startup:

```
[slave_master_force_feedback] scale=1 sign=-1 deadband=0.04 ...
```

## 11. Related Documents
