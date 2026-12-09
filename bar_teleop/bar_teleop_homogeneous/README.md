# bar_teleop

Teleoperation utilities for BAR Lite.

All paths below are relative to the workspace root.

## Executables

| Executable | Purpose |
|---|---|
| `master_slave_bridge` | Publishes `/slave/remote_policy_controller/command` from `/master/lite/joint_states` |
| `slave_master_force_feedback` | Publishes slave gripper effort back to `/master/remote_policy_controller/command` |
| `single_lite_gripper_mirror` | Slave-side gripper mirror test tool |

## Documents

| Topic | Path |
|---|---|
| Dual-Lite bilateral teleop technical reference | `src/bar_ros2/bar_teleop/bar_teleop_homogeneous/DUAL_BILATERAL_TELEOP.md` |
| Single-Lite bringup and gripper mirror operation | `src/bar_ros2/bar_bringup_lite/README.md` |

## Bridge

Typical dual-Lite startup launches the bridge through:

```bash
ros2 launch bar_bringup_lite dual_bilateral.launch.py start_bridge:=true
```

Manual bridge startup:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run bar_teleop master_slave_bridge
```

Default data flow:

```text
/master/lite/joint_states
  -> master_slave_bridge
  -> /slave/remote_policy_controller/command

/slave/lite/joint_states effort
  -> slave_master_force_feedback
  -> /master/remote_policy_controller/command
```

`slave_master_force_feedback` is optional. It is enabled by
`ros2 launch bar_bringup_lite dual_bilateral.launch.py start_force_feedback:=true`
and is meant for the two-gripper maintenance flow.

`slave_master_force_feedback` 为可选节点。通过
`ros2 launch bar_bringup_lite dual_bilateral.launch.py start_force_feedback:=true`
启用，主要用于双夹爪维护流程。
