# Lite MoveIt 2 运动学

## VR 使用新的 Lite 微分 IK

PICO 4 Ultra 和 Quest 3 / 3S 的设备输入共用 `vr_teleop`。默认的连续跟随求解器为
`ik_backend: lite_differential`，使用从桌面 `Lite_IK_node` 提取的阻尼最小二乘、
零空间避限位代码，在 VR 进程内用当前 `lite_urdf` 模型的 FK 和雅可比求解。
这样两侧手柄目标都经过同一求解路径，仿真和真机模式也使用同一后端。

每拍的候选解仍需通过原有的关节限位、速度预算和末端误差下降检查；微分 IK
无法前进时保持当前关节目标，下一拍继续尝试新 IK，不自动调用旧 KDL 跟随器。
若多步微分求解在限位附近没有有效进展，会在同一帧用 Lite 求解器尝试一次
更保守的单步微分解；已到硬限位的关节在这一步中锁定，让其余关节分担
末端运动，仍无进展才保持。手柄回到可解目标后继续跟随。
新后端的内部零空间目标是关节限位中部；在主任务求解后，还会将
`ik_posture_weight` / `elbow_swivel_*` 肩肘偏好投影到当前雅可比的零空间。
该次级调整会再经 FK 验证，不会调用旧 KDL 跟随器。回零和夹爪逻辑
仍由 VR 核心处理。独立 `ik_solver` ROS 服务继续提供原有精确 IK/FK 接口，
与连续跟随后端的选择无关。

跟随碰撞检查仍逐点检查原有密度的整机关节路径。路径起点和终点检查
全身碰撞对；中间点只计算涉及本次运动侧的碰撞对，静止侧之间的距离
已由起点的全身检查覆盖。

需要对照旧算法时，在自定义 `vr.yaml` 的 `/**/ros__parameters` 中设
`ik_backend: moveit`，然后重新启动 VR 会话。GUI 也可以选择 Lite 微分或 MoveIt，并在重新启动会话后应用。实际使用的是哪个后端，会写入 `vr_teleop` 启动日志。
新后端已用双臂模型做离线步进验证，仍需用真实头显和机器人现场验收。

实现复用了 `Lite_IK_node` 提交 `033f5f221a96caf82e9fa00ac2d491411b7179ae` 的三个 C++ 头文件；同步上游算法时，
需同时更新 `vendor/lite_ik_node/include/lite_ik_node/` 并重跑双臂跟随测试。

**连接头显的操作员请使用 [统一 VR 操作手册](../README.md)。**
本页面向运动学实现、构建和验证；对外调用约定统一见 [VR 接口文档](../INTERFACE.md)。
进行 VR 遥操不需要额外启动 IK 服务。

ROS 包 `bar_teleop_ik` 位于 `bar_teleop/bar_teleop_vr/`，与 PICO、Quest 和
共享遥操核心并列。它使用当前 Lite ROS URDF，提供双臂运动学库及独立 ROS
IK / FK 服务。本包只求解位姿与关节位置，不发布 MITCommand，不连接 CAN。

## 架构与范围

底层采用官方 [MoveIt 2](https://github.com/moveit/moveit2) 的 RobotModel、
RobotState 和
[KDL IK 插件](https://moveit.picknik.ai/main/doc/examples/kinematics_configuration/kinematics_configuration_tutorial.html#the-kdl-kinematics-plugin)。
插件名为 `kdl_kinematics_plugin/KDLKinematicsPlugin`，两组串联臂分别使用
`left_arm` / `right_arm`。共享 VR 核心通过 C++ Python 绑定在同一进程内调用
运动学库，50 Hz 遥操循环不经过 ROS 服务往返。

独立 `ik_solver` 节点与 VR 核心使用同一模型与求解库，无需头显、真实关节反馈
或真机控制器。服务和 Python 库的调用约束、错误处理、模型坐标与示例统一见
[VR 对外接口](../INTERFACE.md)。

连续跟随与精确位姿请求使用不同的求解路径。默认连续跟随使用前述 Lite
微分 IK；旧 KDL 速度 IK 可通过 `ik_backend: moveit` 选择。精确求解则按完整
目标验收，不使用 VR 的小步跟随策略。
算法详情以 `src/` 原生实现和 `bar_teleop_ik/kinematics.py` 为准。

本包不包含完整 move_group、环境规划场景或轨迹规划执行；独立 IK 服务不提供
碰撞检查。`FullBodyCollision` 用于 VR X/A 跟随的整机采样拦截；当前 VR 回零路径
仍不使用它，也没有环境模型或避障规划。实际载荷、环境障碍物与接触行为必须在现场验证。

当前 VR 与 IK 路径不依赖上游 Demo 的 MuJoCo、mink 或 daqp；KDL 权重不能与
上游参数数值等同。RViz 负责显示，当前求解流程也不是完整 MoveIt Servo 管线。

## 跟随开发注意事项

- 姿态偏好用于改善肩肘形态，没有人体肘位置输入，不是人体肘部跟踪。
- 跟随必须验收实际限速后的输出；位置和速度限位不能只在未限速候选上检查。
- 受限时保留锚点并在下一轮继续；无法取得进展不等于目标在全局不可达。
- 求解不是硬实时保证，VR 核心在求解结束后仍须检查输入与反馈是否过期。
- 修改算法后同时运行连续运动、微小目标、关节限位、姿态偏好与回程恢复回归。

## 依赖与构建

共享核心依赖本包，两设备依赖共享核心。构建设备包的依赖闭包会自动包含
本包；`rosdep` 根据各包的 `package.xml` 安装系统依赖，`colcon build`
负责构建工作区源码。

Jazzy 的主要系统依赖为：

```bash
sudo apt install ros-jazzy-moveit-core ros-jazzy-moveit-kinematics \
  ros-jazzy-moveit-msgs pybind11-dev
```

完整依赖和统一构建见 [首次准备](../README.md#prepare)，构建两设备闭包即包含
本包。仅开发独立 IK 服务时可将该命令的包选择改为 `--packages-up-to bar_teleop_ik`；
仍使用同一解释器、仓库根目录及 `build-vr/` / `install-vr/` 输出目录。
以下开发命令均假定已按操作手册加载环境。

## 启动

只向外部程序提供 IK / FK 服务：

```bash
ros2 launch bar_teleop_ik ik.launch.py
```

可通过 `ros2 launch bar_teleop_ik ik.launch.py --show-args` 查看当前可配置项。
服务发现、命名空间及调用示例统一见 [VR 对外接口](../INTERFACE.md)。

与 VR 一起启动时，在现有设备或共享核心入口添加 `start_ik_service:=true`：

```bash
ros2 launch bar_teleop_pico pico_sim.launch.py start_ik_service:=true
# 或
ros2 launch bar_teleop_quest quest_sim.launch.py start_ik_service:=true
# 无设备、无 RViz，只启动共享核心与求解服务
ros2 launch bar_teleop_vr vr.launch.py start_device:=false rviz:=false \
  start_ik_service:=true
```

`start_ik_service` 默认 `false`；是否启动服务不影响 VR 同进程运动学调用。

## 联调

先按上节启动服务，再按 [统一接口文档](../INTERFACE.md) 执行 FK → IK 回环示例。
该检查只调用运动学服务，不启用遥操或硬件输出。更换模型后应重新从该模型的
FK 结果生成测试目标，并运行下方回归，避免沿用其他模型的目标数值。

## 模型开发

模型来自当前 `lite_urdf` 或调用者指定的机器人描述。上游 MJCF 与当前 ROS 模型
的关节零位、方向和 TCP 不同；应从实际加载的模型读取限位和初始姿态，
不能直接复用上游自动回零轨迹。夹爪开合由遥操核心处理。
对外坐标与模型参数约定以 [统一接口文档](../INTERFACE.md) 为准。

## 验证

```bash
"$LITE_VR_PY" -m colcon --log-base log-vr test --build-base build-vr \
  --install-base install-vr \
  --packages-select bar_teleop_ik bar_teleop_vr bar_teleop_pico bar_teleop_quest
"$LITE_VR_PY" -m colcon test-result --test-result-base build-vr --verbose
```

无硬件验证覆盖当前 Lite 模型的 FK、关节顺序与限位、IK 可达性和失败处理，
以及两设备输入到 RViz JointState 的 ROS 链路。连续跟随回归还覆盖自由
Cartesian 往返目标、边界保持时的肘反转、逐关节速度重分配和回程恢复，
并在不提高原测试 2 rad/s 关节速度的条件下检查跟随误差。姿态回归覆盖同一
静止 TCP 下的 swivel 参考调整、5/20/50 µm 连续目标、乱序关节、禁用兼容性
及原种子总步幅。仿真采用独立的响应参数；其较高速度不传入真机模式。
这些验证不需要真实头显或机器人。
实际载荷下的跟踪性能、碰撞间隙和实机控制需现场验证。

已完成的检查与验证边界统一见 [验证记录](../../../VALIDATION.md)。
