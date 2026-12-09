# VR 对外接口：PICO、Quest、TF2 与机器人接入

本页描述 Prime Lite VR TeleopStudio v2.2.0 的 ROS 2 接口。安装、GUI、操作和故障恢复见
[操作手册](README.md)；团队迁移目录结构见 [独立交付说明](../../README.md)。
以下名称均为默认值；相对话题、节点和服务随 ROS namespace 解析，以 `/` 开头的话题覆盖值保持绝对名称。

<a id="nodes"></a>

## 1. 组件与启动入口

- `bar_teleop_pico/pico_input`：PICO SDK 原子快照 → 双手控制输入、头显位姿、设备 tracking TF。
- `bar_teleop_quest/quest_input`：Quest APK 的 ADB/logcat 源记录 → 同样三类输出。
- `bar_teleop_vr/vr_teleop`：消费 `VRState`，在进程内调用运动学，输出预览或真机命令；不订阅设备 TF 来驱动双臂。
- `bar_teleop_ik/ik_solver`：可选独立 IK/FK 服务；不发布机器人命令，也不连接 CAN。
- `preview`：无真机命令，需显式使能；`simulation`：无真机命令，默认根据新鲜、已松键的输入自动使能；`hardware`：需有效硬件反馈和显式使能。

```bash
# 从项目根目录执行
source bar_teleop/bar_teleop_vr/scripts/env.sh
# 完整链路，二选一
ros2 launch bar_teleop_vr vr.launch.py device:=pico mode:=simulation
ros2 launch bar_teleop_vr vr.launch.py device:=quest mode:=simulation quest_serial:=QUEST_SERIAL
# 或仅采集，不启动核心、RViz或机器人；不要与完整链路重复启动
ros2 run bar_teleop_pico pico_input
ros2 run bar_teleop_quest quest_input --ros-args -p serial:=QUEST_SERIAL
```

`pico.launch.py` / `quest.launch.py` 是统一 launch 的设备包装；各自的 `*_sim.launch.py` 固定为 simulation。
同一 `vr/input` 只保留一个源；同一 TF 子帧前缀也只能有一个发布源。

<a id="topics"></a>

## 2. 设备输出与 VRState

两采集节点均发布以下接口，不提供自定义订阅、服务或 Action：

- `vr/input`：[`bar_msgs/msg/VRState`](../../dependencies/bar_msgs/msg/VRState.msg)，双手控制位姿、有效位、按钮，以及头显快照。
- `vr/head_pose`：`geometry_msgs/msg/PoseStamped`，独立的新鲜有效头显 6DoF；无效或断流时停止发布。
- `/tf`：`tf2_msgs/msg/TFMessage`，默认启用的动态 tracking TF；不发布设备 `/tf_static`。
- 两个位姿话题使用 sensor-data QoS：BEST_EFFORT、VOLATILE、KEEP_LAST depth 5。当前 Jazzy TF 广播器使用 RELIABLE、VOLATILE、KEEP_LAST depth 100。

<a id="vrstate"></a>

`VRState` 字段：

- `header`：双手控制样本的 ROS 时间与参考标识；不能用它解释头显。
- `left_pose` / `right_pose`：`geometry_msgs/Pose`；`left_valid` / `right_valid` 决定是否可用。
- `left_follow` / `right_follow`：左 X / 右 A 当前按钮电平，按住跟随，松开保持；重新按下建立新锚点。
- `left_reset` / `right_reset`：左 Y / 右 B 当前按钮电平；核心自行识别上升沿，触发对应侧分段回零。
- `left_trigger` / `right_trigger`、`left_grip` / `right_grip`：有限的 `[0,1]` 模拟量。
- `head_pose`：完整头显位置和姿态；`head_valid` 决定其是否可用；`head_header` 独立描述该头显采样的时间和 tracking frame。

无效手柄侧的按钮设 false、模拟量置零，消费者必须忽略其 pose；不得把缺失姿态填成有效的零位目标。
无效头显同样必须忽略 pose。内部序号用于去重，不是 ROS 消息字段。
头显字段是 `VRState` 发布时可用的快照；需要独立连续头显数据时订阅 `vr/head_pose`。
PICO 仅头显更新不重发旧手柄样本；Quest 的仅含 `h:` 数据包可发布新的 `VRState`，但双手均无效。
不能仅凭总 `header.stamp` 前进判断手柄仍有效。

按钮执行约定：

- Trigger 达到 `0.5` 开爪，Grip 达到 `0.5` 合爪；二者同时达到阈值或均未达到时保持。无需按 X/A。
- Y/B 回零是两侧独立请求，可同时开始；X/A 优先并只取消同侧回零。回零期间非回零手臂及夹爪保持。
- 当前回零使用原程序的分段关节路线和反馈到位判断，不提供碰撞检查或轨迹规划保证。
- 摇杆、Menu、电量、速度、加速度、人体肘部坐标不在该输入接口中。

<a id="coordinates"></a>

## 3. 控制坐标、tracking 坐标与 TF2

所有对外位姿采用 **X 左、Y 后、Z 上**，平移单位米，四元数顺序 ROS `xyzw`。
原始设备 X 右、Y 上、Z 后坐标按 `p_out = B p_raw`、`R_out = B R_raw Bᵀ` 换轴：

```text
B = [[-1, 0, 0], [0, 0, 1], [0, 1, 0]]
```

这只统一轴向，不把设备追踪原点变成机器人 `world_root`。控制 pose 与 tracking TF 必须区分：

- PICO 默认 `world_frame=false`：未按该侧 X/A 时，有效头显可用则采用当前头显相对位姿，否则采用 tracking 原点；按下时冻结该侧参考帧，整个持握期间不再随头转动。
  `head_yaw_only=true` 仅让冻结帧的旋转保留 yaw，平移仍取当时头显位置；未持握时仍使用完整当前头显帧。
  按下时无有效头显则该次持握使用原始 tracking 系，追踪恢复也不在中途切换。
- PICO 左右手分别冻结，可能拥有不同原点；`VRState.header.frame_id` 是控制参考的会话标识，不表示两手共享一个可直接挂 TF 的刚体帧。
  `world_frame=true` 才令双手控制 pose 直接使用 tracking 原点；普通按下/松开并不递增 epoch。
- Quest 默认 `head_reference_mode=latched`：用同一源记录的 `h * l/r` 恢复 tracking 手柄，在每侧 X/A 按下时冻结头显位置和水平 yaw 参考。控制 pose 为 `inverse(T_tracking_frozen_yaw) * T_tracking_hand`；跟随期间头部转动或移动不再改变固定手柄的控制 pose，头显俯仰不再把前移混成升降。
  未按键时采用当前水平头参考；左右手独立冻结，控制 header 同样只是会话标识。有效头显是此模式的必要输入；丢失头显或该侧手柄时该侧无效，按住期间不自动改用旧动态头坐标，追踪恢复后需先松键。
  只有显式 `head_reference_mode=dynamic` 才保留旧 `inverse(T_tracking_head) * T_tracking_hand` 控制方式；此方式会随完整头姿变化，旧版无 `h:` 数据仍可输入双手。
- 头显 `head_pose` / `vr/head_pose` 始终在 tracking 原点下，保留完整 roll、pitch、yaw，不受手柄冻结参数影响。

<a id="tf2"></a>

设备 TF 的父帧精确等于 `head_header.frame_id`，默认 `vr_head_tracking/session_<uuid>/epoch_<n>`。
子帧默认为 `pico/head`、`pico/left_hand`、`pico/right_hand`，Quest 对应 `quest/...`。
`namespace:=robot1` 时默认子帧为 `robot1/pico/...` 或 `robot1/quest/...`；设备 TF 仍在全局 `/tf`，不是 `/robot1/tf`。

- PICO 手柄 TF 来自各自原始 tracking 采样，不使用冻结后的控制 pose；头显无效时，有效手柄仍可广播。
- Quest 用同一源记录中的 `T_tracking_head * T_head_hand` 恢复手柄 tracking 位姿；缺少有效 `h:` 时不发布任何设备 tracking TF。旧版手柄控制输入仅在显式 `dynamic` 模式可用。
- TF 每侧保留自己的源时间，PICO 三者可不同步。组合变换时需确认所需共同时间可用，不能假定三次 latest 查询来自同一帧。
- `publish_tf=false` 仅关闭设备 TF，不关闭位姿话题。TF 由采集节点产生；仅发布自定义 `VRState` 不会令核心自动生成头显话题或设备 TF。
- 无效/过期时停止广播；TF Buffer 的 latest 查询仍可能返回旧值。消费者须检查返回 `header.stamp` 的年龄，查询成功不等于仍有追踪。
- 接到机器人世界系时需标定并发布真实刚体变换，不能用默认单位变换把设备树接到 `world_root`。

**在机器人上显示实时跟随目标 TF**

通过 `./start_vr.sh` 勾选「同时开启 RViz 模型窗口」，或统一 launch 使用默认
`rviz:=true`。显示项 `Hand follow targets and robot head` 显示双手遥操目标和
机器人自身头部的 RGB 坐标轴及名称，其他机器人关节坐标轴隐藏。PICO、Quest 均适用。

- 双手子帧为 `vr_preview/follow/left_hand`、`vr_preview/follow/right_hand`，
  父帧为 `vr_preview/<base_link>`，默认 `vr_preview/world_root`。
  核心直接发布本轮求解使用的 `desired_pose`：沿用每侧 X/A 的跟随原点、
  `position_scale`、相对旋转和低通滤波；没有额外显示偏移或第二套坐标映射。
  按下 X/A 时从当前控制末端建立原点，之后随该侧手柄更新。
- 这是机器人坐标系中的**跟随目标**，在笛卡尔单步限速和 IK 之前；受限或跟随滞后时，
  目标轴可以与模型实际末端分开。机器人模型在真机模式仍显示实测反馈。
- 目标由 `vr_teleop` 发布到 `/<namespace>/vr_preview/tf`，无 namespace 时为
  `/vr_preview/tf`；时间戳为本轮控制计算完成时间。只有使能且该侧有效跟随、
  IK 完成后的输入与反馈新鲜度复核通过时才发布。松键、回零、停用或失效时停止更新，
  RViz `Frame Timeout` 为 1 秒；TF latest 查询仍须检查时间。
- 头部直接显示模型的 `vr_preview/head_camera_link`，由 URDF 的固定关节提供，
  固定在机器人头部。它不是头显追踪姿态，也不表示机器人头部正在随头显运动。
- 目标 TF 与上文设备 tracking TF 是独立接口：`publish_tf=false` 只关闭采集节点的
  公共 tracking TF。自定义 `VRState` 输入通过核心跟随后也会产生目标 TF；
  `rviz=false` 只关闭窗口。公共 `/tf`、原始头显/手柄 tracking 数据和控制算法不变。

```bash
# 查看机器人坐标系中的右手跟随目标；有 namespace 时修改重映射话题
ros2 run tf2_ros tf2_echo vr_preview/world_root vr_preview/follow/right_hand \
  --ros-args -r /tf:=/vr_preview/tf -r /tf_static:=/vr_preview/tf_static
```

```bash
# 查看原始设备 tracking TF：先读取真实父帧；有 namespace 时修改话题和子帧
ros2 topic echo /vr/head_pose geometry_msgs/msg/PoseStamped \
  --field header.frame_id --once --qos-reliability best_effort
TRACKING_FRAME='vr_head_tracking/session_替换为实际值/epoch_0'
ros2 run tf2_ros tf2_echo "$TRACKING_FRAME" pico/head
ros2 run tf2_ros tf2_echo "$TRACKING_FRAME" pico/left_hand
ros2 run tf2_ros tf2_echo "$TRACKING_FRAME" pico/right_hand
```

<a id="freshness"></a>

## 4. 时间、新鲜度与参考系变更

时间戳是本机 ROS 时间上的源年龄估计，不能把设备单调时钟直接填入 ROS header，不能轮询时重戳缓存。

- PICO 控制 header 为本地观察时间减去有效手柄中最大的 native 接收年龄；有效双手共同源时间未前进时不重复发布控制样本。
  头显、左右手 tracking TF 分别按自己的源时间去重和接收年龄回推，因此其中一侧继续更新不会刷新另一侧。
- PICO 单侧超过 `source_timeout_s`、非法/零四元数、非有限位姿或显式质量位失效时无效。
  仅轮询也会让过期头显/原始手柄样本失效，不给它们生成新的有效时间戳。
- Quest 对每条实际 logcat 行记录一次源时间；丢弃启动前记录、重复/倒序和过期积压。
  header 回推 logcat 事件年龄及 ADB 对时误差上界。同一行头显与双手共享该行时间/内部序号，但有效性和参考系仍分开。
- 核心默认 `input_timeout_s=0.15`，独立于 PICO 默认 `0.15` / Quest 默认 `0.25` 的采集超时。
  缺失、过期或非递增控制 stamp 被拒绝；通常立即停止跟随并使能失效，而不是等待看门狗。
  重复/倒序、过期归为可恢复源超时；仿真在已停用的恢复阶段可忽略这些旧帧，等待新鲜松键输入。
  时间戳不存在或领先本机超过 50 ms 属异常；自定义源应始终发布严格递增、不过期的实际采样时间。

控制 header 默认前缀 PICO `vr_tracking`、Quest `vr_head_latched`（显式旧模式为 `vr_head_dynamic`）；头显/TF 默认前缀 `vr_head_tracking`。
节点重启产生新 session。PICO 控制 epoch 在已知源重启、断流后恢复、单侧失跟踪，以及共同源停滞时发生控制边沿等保护事件中递增；
头显和原始 TF 的 epoch 只跟随 native epoch/源重启，不随普通 clutch 或手柄单侧失效变化。
native 层将不超过 1 s 的整包源时间回退当乱序丢弃，较大回退或断连建立新 epoch。

Quest 固定参考模式在已知追踪失效、控制源间断等参考连续性失效事件中递增控制 epoch，使消费者即使漏收无效帧也能发现参考失效；普通按下/松开不递增。真机核心停用后仍需显式重新使能。
epoch 不能检测全部重新居中事件。Quest 协议不含 recenter/session 事件，头显/TF 的源 epoch 仍为 0；PICO 也不能保证识别所有原点变化。
设备重新居中、父 frame 改变或重新连接后，应重启采集、重建标定，并清除消费者旧 TF Buffer 或重启消费者。
稳定子帧名不代表参考原点永久不变；不同设备/session 的 tracking 原点不能直接叠加。

<a id="parameters"></a>

## 5. 采集参数、源协议与版本

采集参数在构造时读取；运行中 `ros2 param set` 不会重建 reader、定时器或 TF 广播器，应修改启动参数后重启。
两设备共有参数：

- `input_topic=vr/input`、`head_pose_topic=vr/head_pose`；统一 launch 同名暴露。
- `frame_id`：PICO 默认 `vr_tracking`；Quest 默认空，按参考模式自动取 `vr_head_latched` 或 `vr_head_dynamic`，也可显式覆盖。统一 launch 无该参数。
- `head_frame_id=vr_head_tracking`：统一 launch 同名；是前缀，不自动加 namespace，实际附加 session/epoch。
- `publish_tf=true`、`tf_frame_prefix=''`：统一 launch 同名；空前缀取 namespace/设备，显式值为完整前缀，仅去掉首尾 `/`。
  TF frame 的非空组件可用 ASCII 字母、数字、`_`、`.`、`-`；head_frame_id 不可带前导 `/`，同源前缀不可冲突。禁用 TF 时仍校验名称，但不广播设备变换。
- `poll_rate_hz=90.0`：有限的 `1..500`；`source_timeout_s` 必须有限且大于零。轮询频率不保证源数据率。

PICO 特有参数及 launch 映射：

- `sdk_module=xrobotoolkit_sdk` → `pico_sdk_module`；`world_frame=false` → `pico_world_frame`。
- `head_yaw_only=true` → `pico_head_yaw_only`；`poll_rate_hz=90.0` → `pico_poll_rate_hz`。
- `source_timeout_s=0.15` → `pico_source_timeout_s`；用于独立源年龄检查及控制断流保护。

<a id="device-protocol"></a>

PICO 要求增强扩展 `SNAPSHOT_API_VERSION >= 1`，调用 `init()`、`get_snapshot()`、`close()`；旧分字段 getter 不支持。
快照含 `sequence`、`epoch`、`source_timestamp_ns` 及 `head/left/right`；每侧含
`pose=[x,y,z,qx,qy,qz,qw]`、`valid`、`source_timestamp_ns`、`age_s`、`primary/secondary/trigger/grip`。
原生位姿尚未换轴；每侧只在实际更新时刷新接收时间。显式 isActive/isTracked/valid/poseValid 等假值会过滤位姿，但不对外发布质量或置信度字段。
缺少质量标志时，协议无法区分“设备持续发送带新时间戳的合理缓存”与静止设备。
Swan 企业采集格式的每侧手柄还提供布尔值 `hasPose` 和独立的 `timeStampNs`。
扩展会丢弃 `hasPose=false` 的占位位姿，用该侧传感器的有效纳秒时间戳判断数据是否更新。
携带 `hasPose` 的手柄需要同时报告设备、主副键、扳机和握把有效才能产生控制输入；仅有有效位姿时仍可发布该手柄的 tracking TF。
企业采集与 UnityXR 格式互切会建立新的追踪参考 epoch。随附的 1.1.1 APK 继续使用原有数据格式。[上游字段定义](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/blob/93c6072912788277e1341c32a4020467e5a93830/Assets/Scripts/Network/TcpHandler.cs#L564-L597)
运行依赖同 Python 解释器的增强扩展及 PC-Service；头显应开启 Head/Controller/Send。源码见 [SDK 实现](bar_teleop_pico/vendor/xrobotoolkit_sdk/include/snapshot.hpp)。

Quest 特有参数及 launch 映射：

- `serial=''` → `quest_serial`：启动器按所选型号识别 USB、无线 IP:端口或 ADB mDNS 端点，将匹配的序列号传给采集节点。多台同型号需明确选择。
- `head_reference_mode=latched` → `quest_head_reference_mode`：`latched` 默认固定水平头参考；`dynamic` 显式恢复旧完整动态头参考。两模式不应在一次跟随期间切换；修改需重启采集。
- `keep_awake=true` → `quest_keep_awake`；`wake_interval_s=20.0`，有限非负，0 只禁用周期唤醒，keep_awake=true 时仍启动唤醒一次。
- `source_timeout_s=0.25`、`poll_rate_hz=90.0`、`wake_interval_s` 未在统一 launch 暴露；需用自定义 launch 或直接运行节点传参。

Quest 包/Activity 为 `com.rail.oculus.teleop` / `com.rail.oculus.teleop.MainActivity`，日志标签 `wE9ryARX`。
协议为 `l:<16 floats>|r:<16 floats>|h:<16 floats>&<buttons>`，矩阵行优先；缺失字段代表不可用。
`l/r` 是头显相对手柄矩阵，`h` 是原始 tracking 头显矩阵；仅当头显位置/方向均 tracked 且 valid 时发送 h。
默认固定参考控制、头显与 tracking TF 都需要 `teleop-head-debug.apk`，版本 `1.1-head-pose`、versionCode 2，且头显保持有效追踪；旧 APK 仅能在显式 `dynamic` 模式发手柄，无头显/设备 TF。
GUI 会检查版本并按需覆盖更新；单独输入节点只启动已安装应用，不负责安装。
APK、校验和与构建说明见 [Quest 应用](../../dependencies/quest_headset_app/README.md) 和 [固定校验文件](../../dependencies/quest_headset_app/APK_SHA256SUMS)。

<a id="launch"></a>

## 6. 统一 launch 与核心配置

[vr.launch.py](bar_teleop_vr_core/launch/vr.launch.py) 的其余接入参数：

- `device=pico`（pico/quest）、`mode=preview`（preview/simulation/hardware/policy）、`namespace=''`。
- `start_device=true`、`start_ik_service=false`、`rviz=true`；自定义输入源必须 `start_device=false`。
- `config_file` 默认包内 [vr.yaml](bar_teleop_vr_core/config/vr.yaml)，须含 `/**: ros__parameters:`；与包默认配置合并，主要作用于核心，不会自动把任意键传给设备节点。
- `simulation_auto_enable=''` 默认沿用配置 true，显式 true/false 可覆盖；仅仿真生效。仿真 launch 强制 `use_sim_time=false`，不需要 `/clock`。
- `model` 默认 `lite_urdf/urdf/lite.urdf.xacro`，`robot_mode=arms_grippers` 可改 arms；`hardware_config=''` 可从目标硬件 YAML 读取关节清单/顺序。
- `input_topic`、`joint_states_topic`、`dynamic_joint_states_topic`、`command_topic`、`preview_topic` 默认空覆盖值，沿用配置中的话题；`rviz_config` 默认包内预览配置。

核心所有声明参数为只读，须启动时设置。除 topic 和模型外，接入常用参数为
`base_link=world_root`、`left_tip=left_gripper_tip_middle_link`、`right_tip=right_gripper_tip_middle_link`、
`joint_names`、`preview_positions`、`publish_rate_hz=50.0`（允许 30..200）。
`enabled=true` 不绕过显式使能；不得用它自动启动真机。

以下为统一 launch 加载 vr.yaml 后的响应默认值，单位按名称所示；直接构造核心的库默认值可能不同：

```yaml
input_timeout_s: 0.15
state_timeout_s: 0.15
max_joint_speed: 3.0             # rad/s
max_translation_speed: 1.0       # m/s
max_rotation_speed: 5.0          # rad/s
max_gripper_speed: 0.03          # m/s
max_position_jump: 0.15          # m
max_rotation_jump: 0.8           # rad
position_scale: 1.0
filter_tau_s: 0.01
ik_posture_weight: 0.1
elbow_swivel_left: 0.0           # deg，范围 -60..60
elbow_swivel_right: 0.0
max_return_joint_speed: 3.0
return_acceleration: 1.6
return_duration_s: 5.0
return_side_abduct_deg: 80.0
return_arrival_tolerance_rad: 0.13962634015954636
return_arrival_velocity_tolerance_rad_s: 0.08726646259971647
return_final_tolerance_rad: 0.05235987755982988
return_final_velocity_tolerance_rad_s: 0.02617993877991494
return_stall_timeout_s: 1.0
return_stall_grace_s: 0.8
return_stall_velocity_tolerance_rad_s: 0.013962634015954637
return_progress_epsilon_rad: 0.017453292519943295
return_phase_timeout_s: 3.0
return_final_timeout_s: 5.0
```

仿真独立使用 `simulation_` 前缀的 max_joint_speed/filter_tau_s/max_translation_speed/max_rotation_speed/
max_return_joint_speed/return_acceleration/return_duration_s，默认依次为 `3.1/0.01/1.5/7.0/3.0/4.0/3.0`，不传给真机。
<a id="gains"></a>

手臂增益名为 `arm_stiffness_<suffix>` / `arm_damping_<suffix>`，左右同值：
shoulder_pitch `90/5`、shoulder_roll `70/4`、shoulder_yaw `45/3`、elbow_pitch `70/4`、wrist_yaw/wrist_roll/wrist_pitch 均 `35/2`。
`gripper_stiffness/gripper_damping=20/2`；增益须有限且非负。核心实际命令采用这些逐关节增益，不用通用 stiffness/damping 替代。
完整参数和验证逻辑见 [vr.yaml](bar_teleop_vr_core/config/vr.yaml)、[Settings](bar_teleop_vr_core/bar_teleop_vr/safety.py) 与 [核心节点](bar_teleop_vr_core/bar_teleop_vr/vr_teleop.py)。

<a id="core-topics"></a>

## 7. 核心输出、真机反馈与控制服务

- 订阅 `vr/input`：VRState，BEST_EFFORT、VOLATILE、KEEP_LAST depth 1。
- hardware 与 policy 订阅 `joint_states`：`sensor_msgs/msg/JointState`，sensor-data QoS depth 5。
  新底层 `lite_driver` 只导出 `position`/`velocity`/`effort` 三个 state interface，由 `joint_state_broadcaster` 汇总发布 `/joint_states`；真机新鲜度由 header 时间戳与发布者 GID 认证，不再依赖 DynamicJointState 的序列/年龄元数据。
- 仅 hardware 发布 `lite_bridge/motion_command`，类型为 [`robstride_msgs/msg/MotionCommand`](../../dependencies/lite_motor_controller/robstride_msgs/msg/MotionCommand.msg)，RELIABLE、VOLATILE、depth 1。
- 发布 `vr/preview_joint_states`：`sensor_msgs/msg/JointState`，RELIABLE、VOLATILE、depth 1。
  preview/simulation 是目标/模拟状态；hardware 和 policy 是认证 CAN 实测诊断姿态，header.frame_id 为 `hardware_measured_diagnostic`，过期后停止刷新。
- 发布 `vr/status`：`std_msgs/msg/String`，RELIABLE、VOLATILE、depth 1；状态变化时或约每秒一次，是诊断文本，不是固定字段的机器状态协议。

<a id="services"></a>

- `vr_teleop/enable`：`std_srvs/srv/SetBool`，true 请求使能、false 停用；检查响应 success/message。使能要求新鲜输入、至少一侧有效、X/A/Y/B 松开，hardware 还需完整新鲜反馈。
- 仅 simulation 提供 `vr_teleop/reset_simulation`：`std_srvs/srv/Trigger`，回到本次初始预览姿态，清理控制状态并等待新输入。
  服务使用 ROS 默认 services QoS；核心不提供 Action。

仿真首次自动使能要求新鲜有效输入且所有控制松开；可恢复失跟踪/源超时后需包括 Trigger/Grip 在内中性状态约 0.3 s。
手动停用或锁定故障不会自动恢复，`simulation_auto_enable=false` 时也需显式调用服务。

<a id="feedback"></a>

真机反馈每个受控关节须提供有限的 `position`；`velocity`/`effort` 缺省按 0 处理。
名称不得重复，须覆盖完整控制清单。新鲜度由 `sensor_msgs/JointState` 的 header 时间戳认证：
过期、回退或重复的时间戳都会被拒绝；发布者 GID 变化（驱动/广播器重启）需重启 VR 会话。
详情见 [反馈验证](bar_teleop_vr_core/bar_teleop_vr/feedback.py)。

直接控制真机使用 MIT 协议。VR 核心是会话内唯一的关节命令发布者，消息含 `header`、`source=teleop`、`mode=MODE_MIT`、`joint_names` 和等长的 `position/velocity/effort/kp/kd`。默认每侧七个角关节的顺序为 shoulder_pitch、shoulder_roll、shoulder_yaw、elbow_pitch、wrist_yaw、wrist_roll、wrist_pitch，左臂在前。含夹爪的配置另附 left_gripper、right_gripper。角关节使用 rad，夹爪使用 m（0 到 0.047），velocity 和 effort 设为零。

启动器从 `/lite_bridge/get_status` 读取实际协议、控制器、关节及数据源状态，同时检查左右驱动的 `/safety_status` 和逐关节 CAN 反馈。操作员按 START 后，启动器确认 HOLD，调用 `/vr_teleop/enable` 准备实测姿态下的零增益目标，再通过 `/lite_bridge/set_source` 锁定 teleop。读取 `/lite_bridge/set_mode` 的 TRACKING 确认后，调用 `/vr_teleop/start_ramp`（Trigger）。核心用单调时钟在五秒内逐关节提高增益。阶段由 `/vr_teleop/hardware_phase`（String，TRANSIENT_LOCAL）发布，依次为 `disabled / prepared / ramping / active`。输入、反馈或控制状态失效需要重新显式 START。停止跟随切回 HOLD 纯阻尼、关闭核心并释放源锁。会话将桥层 teleop 超时配置为 100 ms。单独的 VR launch 需要另行提供合适的驱动与桥层，完整 GUI/CLI 启动器会启动本次会话的底层。

预览 robot_state_publisher 的 TF 在 `<namespace>/vr_preview/tf` 与 `tf_static`，描述话题为 `vr_preview/robot_description`。
这是隔离的机器人模型树，不是设备 `/tf`，也不替代真机 bringup 的实际机器人 TF。

诊断日志 `VR_DIAGNOSTICS` 每秒聚合一次实际尝试。每侧 `latest_sample` 保存窗口中最新一次尝试，
`last_limited` 只保存最后一次受限尝试；正常 IK 动作也会保留可回放的目标和关节快照。
`command_q` 为七关节指令，真机另有 `measured_q` 和 `measured_worst_joint`；
`controller_pose`、`controller_origin_pose`、`robot_origin_pose` 分别为本帧控制位姿、按键时的手柄原点和机器人原点。
`desired_pose` / `command_pose` 的误差属于目标追赶误差；`measured_*_error_*` 属于实测跟踪误差。
这些是诊断字段，不是控制话题；GUI 隐藏聚合 JSON，但完整会话文件保留它。

<a id="ik-fk"></a>

## 8. 跟随 IK 与独立 IK/FK 服务

连续跟随默认使用 `ik_backend=lite_differential`。在 GUI「运行参数」可选择 `moveit` 对照，两者都以本次展开 URDF 的轴、限位与末端为准，普通跟随检查自碰撞。IK 的集成提交、上游提交及组件范围见 [版本记录](../../SOURCE-VERSIONS.json)。

```bash
ros2 launch bar_teleop_ik ik.launch.py
# 或在现有VR launch中设 start_ik_service:=true；不要再重复启动同名服务
ros2 service type /ik_solver/compute_ik
ros2 service type /ik_solver/compute_fk
```

独立 launch 支持 namespace、model、robot_mode，以及 base_link/left_tip/right_tip（默认与核心相同）。
`compute_ik` 为 `moveit_msgs/srv/GetPositionIK`，`compute_fk` 为 `GetPositionFK`，均为节点私有服务，随 namespace 移动。
使用 ROS 默认 services QoS。只有 `error_code.val == 1`（SUCCESS）时可使用结果；失败不可转成运动命令。

- 所有请求 frame 必须精确等于配置的 base_link，不做隐式 TF 查询；目标平移 m、关节角 rad、ROS xyzw。
- RobotState 必须是完整显式数据（is_diff=false），关节名唯一且来自规范清单；包含请求侧全部七关节，可附其他臂/夹爪。
  position 与 name 等长、有限、在模型限位内；不接受附着碰撞物、多自由度状态。
- IK：group_name 仅 left_arm/right_arm；ik_link_name 留空或等于对应配置末端；ik_link_names、pose_stamped_vector 和约束数组为空。
  pose_stamped 有限，四元数单位范数误差不超过 1e-6；avoid_collisions 必须 false，true 返回 COLLISION_CHECKING_UNAVAILABLE。
  timeout 为零选默认 5 ms，非零须在 0..0.1 s；只求一侧完整目标，不是 VR 的渐进跟随策略。
- FK：fk_link_names 仅支持配置的左右末端，可一侧或两侧，不能重复；返回同一 base_link 下的 PoseStamped 数组及对应名称。
- 模型源为当前展开 URDF；不得直接复用旧 MJCF 的关节零位、符号、限位或 TCP。服务无规划场景、轨迹执行和 CAN 输出。

可复制的默认左臂 FK 查询：

```bash
ros2 service call /ik_solver/compute_fk moveit_msgs/srv/GetPositionFK '
header: {frame_id: world_root}
fk_link_names: [left_gripper_tip_middle_link]
robot_state:
  joint_state:
    name: [left_shoulder_pitch, left_shoulder_roll, left_shoulder_yaw, left_elbow_pitch, left_wrist_yaw, left_wrist_roll, left_wrist_pitch]
    position: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
'
```

将该 FK 结果作为 IK 目标可避免硬编码模型位姿。以下 Python 例子只查询服务，需已启动上述默认服务：

```python
import rclpy
from moveit_msgs.srv import GetPositionFK, GetPositionIK
rclpy.init()
n = rclpy.create_node('fk_ik_client')
try:
    fk = n.create_client(GetPositionFK, '/ik_solver/compute_fk')
    ik = n.create_client(GetPositionIK, '/ik_solver/compute_ik')
    assert fk.wait_for_service(timeout_sec=5) and ik.wait_for_service(timeout_sec=5)
    req = GetPositionFK.Request()
    req.header.frame_id = 'world_root'
    req.fk_link_names = ['left_gripper_tip_middle_link']
    req.robot_state.joint_state.name = ['left_' + s for s in (
        'shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow_pitch',
        'wrist_yaw', 'wrist_roll', 'wrist_pitch')]
    req.robot_state.joint_state.position = [0.0] * 7
    future = fk.call_async(req)
    rclpy.spin_until_future_complete(n, future, timeout_sec=5)
    assert future.done() and future.result().error_code.val == 1
    target = future.result().pose_stamped[0]
    query = GetPositionIK.Request()
    query.ik_request.group_name = 'left_arm'
    query.ik_request.robot_state = req.robot_state
    query.ik_request.pose_stamped = target
    query.ik_request.avoid_collisions = False
    future = ik.call_async(query)
    rclpy.spin_until_future_complete(n, future, timeout_sec=5)
    assert future.done() and future.result().error_code.val == 1
    print(future.result().solution.joint_state)
finally:
    n.destroy_node()
    rclpy.shutdown()
```

Python 进程内入口为 `bar_teleop_ik.kinematics.KinematicChain(urdf_xml, base_link, tip_link, joint_names)`：
`forward(q)` 返回 4×4 基座系位姿；`jacobian(q)` 返回 `[线速度;角速度]` 6×N 雅可比；
`solve(target, seed, ...)` 返回 IKResult，默认验收 2 mm/0.02 rad、搜索预算 5 ms，必须检查 success。
`track(target, seed, max_joint_step=..., ...)` 返回 TrackingResult，accepted 仅表示有界一步可用，不表示完整目标到达。
数组顺序遵循调用者 joint_names，姿态偏好不是人体肘部测量；完整签名与返回字段见 [库源码](bar_teleop_ik/bar_teleop_ik/kinematics.py)。

<a id="integration"></a>

## 9. 接入新包、查询与升级

只复用设备坐标时启动对应采集节点并订阅话题/TF；不必运行机器人核心。
复用真机闭环时需提供匹配的 bar_msgs、robstride_msgs、URDF 与 MIT 桥层，按第 7 节对齐关节、反馈元数据、源仲裁和命令超时。
自定义 VRState 源应 `start_device:=false`，独占 input_topic，按本页的有效位/按钮电平/源时间/session 规则发布；
头显字段可无效，但需要独立头显话题或 TF 时必须由自定义源另行实现，不能把左右冻结控制 pose 直接挂到 tracking 父帧。

```bash
ros2 launch bar_teleop_vr vr.launch.py device:=pico namespace:=robot1 \
  start_device:=false mode:=simulation input_topic:=operator/input
ros2 topic info /robot1/operator/input --verbose
ros2 topic echo /robot1/operator/input bar_msgs/msg/VRState --qos-reliability best_effort
ros2 topic echo /robot1/vr/status
ros2 service call /robot1/vr_teleop/enable std_srvs/srv/SetBool '{data: false}'
ros2 service call /robot1/vr_teleop/reset_simulation std_srvs/srv/Trigger '{}'
ros2 launch bar_teleop_vr vr.launch.py --show-args
```

`VRState` 的头显字段改变了生成的 ROS 消息类型，旧/新类型不能混用。
团队复制 bar_teleop 时应同步 [VRState.msg](../../dependencies/bar_msgs/msg/VRState.msg)，重建目标工作区所有依赖 bar_msgs 的包并重启全部发布/订阅者。
独立目录执行 `./build_vr.sh` 后在新终端加载 `scripts/env.sh`；完整检查入口与依赖迁移步骤见 [交付说明](../../README.md)。
软件测试覆盖解析、时间/有效性、ROS 消息、TF 查询与仿真；真实头显追踪和机器人动作仍按操作手册进行现场验收。

## 10. ABC 策略源与独立运控

使用单独部署的 Lite_move_controller 时，由外部运控拥有最终运动命令。完成外部运控、真实反馈及对应版本 `move_msgs` 的部署后，在已加载两个工作区环境的终端分别执行。确认运控已授权该源并允许跟随后，显式使能 VR 核心。

```bash
ros2 launch bar_teleop_vr vr.launch.py device:=pico mode:=policy
ros2 run bar_teleop_vr vr_policy_source
ros2 service call /vr_teleop/enable std_srvs/srv/SetBool "{data: true}"
```

policy 核心在 `vr/policy_follow_targets` 发布带采样时间的 `tf2_msgs/TFMessage`。策略源读取下游 MoveStatus 与实际订阅类型，向 `/lite_move_controller/task_target` 发送主线的 MoveTargetArray，或 TF 分支的 TFMessage（world_root 到 gripper_left/right）。默认为双臂同帧。失去追踪、授权或有效运控状态即停止输出。该接口表达末端跟随，普通 GUI 的关节 IK、夹爪和分段回零走独立的直接真机模式。部署细节与接口版本见 [核心说明](bar_teleop_vr_core/README.md)。
