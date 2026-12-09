# Lite VR ROS 2 共享核心开发参考

PICO 4 Ultra、PICO 5 与 Meta Quest 3 / 3S 共用这一套 ROS 2 重定向、限位、RViz 运动学仿真和命令桥。
仓库的 `bar_teleop/` 下并列放置同构源码目录 `bar_teleop_homogeneous/` 和 VR 分类目录
`bar_teleop_vr/`。VR 分类内包含 `bar_teleop_pico/`、`bar_teleop_quest/`、
`bar_teleop_ik/` MoveIt 2 运动学包和共享核心
源码目录 `bar_teleop_vr_core/`；核心 ROS 包名仍为 `bar_teleop_vr`，同构 ROS 包名仍为
`bar_teleop`。设备适配器只采集 VR 数据；真机 CAN、标定、控制器和模式切换
由现有 Lite ROS 栈负责。

客户环境准备、安装、启动和操作统一使用 [VR 操作入口](../README.md)：
[环境准备](../README.md#prepare)、[PICO 设置](../README.md#pico)、
[Quest 设置](../README.md#quest)、[数据验收](../README.md#verify)、
[日常操作与退出](../README.md#daily)、[断流恢复与复位](../README.md#recover)、
[故障排查](../README.md#troubleshooting)、[真机接入摘要](../README.md#hardware)。
本页记录共享核心的模型、开发和真机操作步骤；对外消息、坐标、TF2、服务、
参数与设备协议统一见 [VR 接口文档](../INTERFACE.md)。

完整 VR launch 默认已经启动所选设备的输入节点，不要另起 `pico_input` 或
`quest_input`。开发独立输入源时设置 `start_device:=false`，确保同一输入话题
只有一个采集源；不同节点会话交替发布会触发参考系变更保护。

```text
PICO SDK / Quest ADB
  -> bar_teleop_pico / bar_teleop_quest
  -> vr/input (bar_msgs/VRState)
  -> bar_teleop_vr/vr_teleop
       -> 同进程 bar_teleop_ik / Lite 微分 IK + MoveIt 2 模型 (当前 Lite URDF)
       -> vr/preview_joint_states -> 独立 TF -> RViz
       -> lite_bridge/motion_command (hardware 模式，显式启用后)
```

VR 路径不依赖 MuJoCo、旧版直接 CAN 控制程序或 pickle UDP。RViz 在硬件模式显示
经当前标定换算的实测诊断姿态，在仿真/预览模式显示内部目标状态；不进行物理仿真
或重力补偿。X/A 跟随加载全身碰撞模型，对实际关节步做采样检查；
Y/B 回零沿用分段关节路线，不使用这层检查。
独立的 MuJoCo bringup
仍可用于原有仿真任务。

## MoveIt 2 运动学与模型

`bar_teleop_ik` 使用官方 [MoveIt 2](https://github.com/moveit/moveit2) 的
RobotModel / RobotState 和 `kdl_kinematics_plugin/KDLKinematicsPlugin`。
共享核心在 50 Hz 遥操循环中直接调用其 C++ 绑定，无需启动额外求解节点或
进行服务往返；该包另提供独立 `ik_solver` 节点，以标准
`moveit_msgs/srv/GetPositionIK` 和 `GetPositionFK` 服务供外部程序复用。
默认不开启独立服务；在任一 VR 启动入口添加 `start_ik_service:=true` 即可启用。
对外调用约定见 [统一接口文档](../INTERFACE.md)，构建与算法开发见
[独立 IK 包说明](../bar_teleop_ik/README.md)。

本次固定的 PICO / Quest 上游 Demo 使用 MuJoCo + mink + daqp。
默认连续跟随由 Lite 微分 IK 和本仓库限幅适配层定义；精确 IK/FK 服务仍使用
MoveIt 2 KDL 插件。可在配置中设置 `ik_backend: moveit` 对照旧跟随器。
这里使用 ROS launch 传入的当前 `robot_description`，不加载上游 MJCF。
例如当前右肘范围为 `[0,2.356199] rad`，上游模型为负角度范围；两者的基座、
肩关节零位和夹爪 TCP 也不同，不能直接搬入上游初始关节角或自动回零轨迹。

主线 STANDBY 默认采用原位接管：捕获有效实测位置并缓慢建立保持增益，
LOAD 不再自动执行 T-pose → 钢琴准备姿态序列。保留的显式姿态序列中，
右肘目标为符合当前 URDF 的 `+1.7 rad`；该序列不用于默认 VR 接入流程。

MoveIt 2 提供运动学计算，RViz 提供显示。本次接入不启动完整 move_group，
当前回零路径不做自碰撞检查，也不加载外部环境场景；独立 IK 服务不提供
碰撞检查。X/A 跟随的全身模型检查也不能替代机器人实机验收。

## 模式与操作

普通入口默认是预览，须显式使能后才跟手；仿真使用内部运动学闭环，不依赖 CAN
或真实反馈；真机模式通过实际反馈认证后才向远程控制器输出。
仿真可在新鲜输入、松键和恢复条件满足后自动就绪，预览与真机始终要求显式使能。
手动禁用、异常或回零停止后的恢复按 [操作手册](../README.md#recover) 执行。

左 X / 右 A 控制各臂跟随，松开保持、重新按下重建锚点。左 Y / 右 B 请求对应臂
分段回零，双臂请求可同时开始；X/A 只取消同侧回零。夹爪独立由 Trigger / Grip
操作。完整手柄操作和验收流程见 [操作手册](../README.md#verify)。

回零使用原程序的收肘、向外侧展、侧面放下、合拢路线，每段按时间插值并由
实测位置与速度判断是否完成。超时、无进展或反馈不足时进入 SAFE_HOLD，
需要排除原因后重新发起；它不是碰撞认证。刚度过低可能导致负载下静态误差
超过到位判据，调参原理见 [关节增益说明](../README.md#gains)。

模型和关节布局在启动时确定，不能在运行中切换。参数、使能/复位服务的完整
契约只维护在 [统一接口文档](../INTERFACE.md)。

## 接入真机

常规硬件会话由统一启动器接通 `lite_bringup` 和 `lite_bridge`。臂关节以弧度、夹爪开度以米表示。驱动将新夹爪的电机角映射到 0 至 0.047 m。按电机 ID、方向和行程核验标定后，用户通过 GUI 或终端执行同一套 START/STOP。实际反馈、标定和操作步骤见[真机操作手册](../README.md#hardware)。

集成其他启动器时，机器人的 `modes` 控制器采用 `control_mode:=mit source_names:=teleop`。在新鲜 VR 输入和带原生 CAN 年龄、序号的测量到齐后，调用 `/vr_teleop/enable`（SetBool，true）。进入 `prepared` 时，唯一的遥操命令发布者以 50 Hz 发送当前实测关节位置、零速度、零前馈和零增益。每次 `MotionCommand` 的 `source` 为 `teleop`，`mode` 为 `MODE_MIT`，有效期 100 ms。

启动器用桥的服务确认 teleop 的新鲜命令、源授权和 MIT TRACKING 后，调用 `/vr_teleop/start_ramp`（Trigger）。`/vr_teleop/hardware_phase`（String，transient local）依次显示 `disabled`、`prepared`、`ramping`、`active`。五秒内以采样的姿态逐步施加设定的 Kp、Kd。只有 `active` 接受跟随、回零和夹爪操作。启动中按下控制键、输入过期或反馈中断需要松键并重新准备。STOP 调用 `/vr_teleop/enable`（false），再通过桥回到安全模式、释放源。GUI/终端的监视器负责这些交接。

## 可选的 ABC 末端策略源

独立部署 Lite Move Controller 时可显式使用 `mode:=policy`。该模式用真实 CAN 反馈建立两臂跟随基准，每次产生有效跟随目标时在 `vr/policy_follow_targets` 发布带原时间戳的 TFMessage，硬件关节命令由外部运控负责。RViz 可以继续观察隔离的 `vr_preview/tf`。普通 GUI 硬件模式在核心内做 Lite 微分 IK，保留分段回零和夹爪功能。ABC 接口的动作是末端位置（m）及四元数（xyzw），适用于跟随。

```bash
source bar_teleop/bar_teleop_vr/scripts/env.sh
# 已另行启动外部运控并加载其 move_msgs 后，在单独终端启动
ros2 launch bar_teleop_vr vr.launch.py mode:=policy device:=pico
ros2 run bar_teleop_vr vr_policy_source
# 确认已收到 VR、真实反馈并松开所有控制键后准备策略源
ros2 service call /vr_teleop/enable std_srvs/srv/SetBool '{data: true}'
```

`vr_policy_source` 使用随附的 `dcpolicy` 库并检查实际 ROS 订阅。外部运控 main 的公开 `/lite_move_controller/task_target` 接收 MoveTargetArray；`tf2_task_target` 版本接收同话题的 TFMessage，其父帧为 `world_root`，子帧为 `gripper_left`、`gripper_right`。这些帧在专用目标话题中传输。策略源只在下游 MoveStatus 新鲜、授权且处于 TRACKING 的运行/驻留状态时发送。默认需左右同帧，设置 `-p require_both_arms:=false` 可仅发送当拍有目标的一侧。两种格式都保留采样时间。不同版本的运控参考[main 接口](https://github.com/TeamLite-DeepCybo/Lite_move_controller/tree/a8830b1c0c6099a90725280e8a9da5e0312c5290)和[TF 接口](https://github.com/TeamLite-DeepCybo/Lite_move_controller/blob/3fd400c3d427d4de55413519ad68462a2c2b6fde/lite_move_controller/scripts/task_target_adapter.py)。

## 开发与验证

共享核心通过同进程运动学库计算有界运动，每轮在求解前后检查输入和反馈的新鲜度。
受限时保留锚点，区分尚有进展的跟随滞后与无法继续求解；不得用重复发布旧输入
掩盖断流。算法开发与回归范围见 [运动学包](../bar_teleop_ik/README.md)。

开发时优先修改 `config/vr.yaml` 和对应参数校验，再同步
[唯一接口文档](../INTERFACE.md)。不要在本 README 另维护话题表、消息布局、
TF 树或参数默认值。运行中的日志位置与诊断阅读方法见
[操作手册](../README.md#diagnostics)。

可先进行无设备启动检查：

```bash
ros2 launch bar_teleop_vr vr.launch.py start_device:=false rviz:=false
```

此时不连接设备，也不发布硬件命令。构建后测试命令见
[IK 包的验证章节](../bar_teleop_ik/README.md#验证)，使用相同的
`build-vr/` / `install-vr/` 目录；这些测试不要求头显或机器人。
完成的检查和适用边界统一见 [验证记录](../../../VALIDATION.md)。

## 来源与许可

交付源码来源和文件校验统一记录在 [SOURCE_MANIFEST.json](../../../SOURCE_MANIFEST.json)。
设备代码未把旧版硬件输出或 MuJoCo 模型带入当前 ROS 控制路径；
各包及第三方源码的许可继续以对应 LICENSE / NOTICE 文件为准。
