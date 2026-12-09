# Lite 遥操

独立交付的安装和团队接入以 [独立目录 README](../README.md) 为准。
交付目录内的 `dependencies/` 集中提供模型、消息、真机驱动、控制器、bringup
及设备安装文件；`bar_teleop/` 保持为可单独复制的五个遥操 ROS 包。
整个 `bar_teleop_standalone/` 可构建并启动仿真或真机遥操；接入新工作区时，
只复制本目录到其 `src/`，由新工作区提供同名依赖及机器人控制接口，使用标准
`ros2 launch` / `ros2 run` 入口。根目录一键安装与 GUI 专用环境属于完整交付目录。

**PICO / Quest 实际接入与验收统一看 [VR 遥操操作手册](bar_teleop_vr/README.md)。**
首次安装、日常启动、两设备验证和断连恢复均在该页。
同构遥操继续使用 [原操作说明](bar_teleop_homogeneous/README.md)及
[双机操作参考](bar_teleop_homogeneous/DUAL_BILATERAL_TELEOP.md)。

所有遥操源码集中在本目录，按同构遥操和 VR 遥操分类：

```text
bar_teleop/
├── bar_teleop_homogeneous/      # 同构主从遥操，ROS 包名 bar_teleop
└── bar_teleop_vr/               # VR 分类目录
    ├── scripts/                # 合并 GUI、会话管理、ROS 状态与标定入口
    ├── bar_teleop_pico/         # PICO 4 Ultra V3
    ├── bar_teleop_quest/        # Meta Quest 3 / 3S V1
    ├── bar_teleop_ik/           # MoveIt 2 运动学库及标准 IK / FK 服务
    └── bar_teleop_vr_core/      # 共享核心，ROS 包名 bar_teleop_vr
```

- [PICO 开发参考](bar_teleop_vr/bar_teleop_pico/README.md)。
- [Quest 开发参考](bar_teleop_vr/bar_teleop_quest/README.md)。
- [统一接口文档：PICO / Quest、双手与头显、TF2、控制与 IK/FK](bar_teleop_vr/INTERFACE.md)。
- [共享核心与真机控制参考](bar_teleop_vr/bar_teleop_vr_core/README.md)。
- [MoveIt 2 运动学库与 ROS 服务](bar_teleop_vr/bar_teleop_ik/README.md)。

本目录及 `bar_teleop_vr/` 只用于组织源码，不包含 `package.xml`；
同构包和 VR 目录内的四个包各自拥有 `package.xml`。
从工作区执行 `colcon build` 会递归发现这五个包。已有 ROS 包名和可执行文件未改名，
例如 `ros2 run bar_teleop master_slave_bridge` 仍然有效。
独立交付已排除原仓库的历史归档 `bar_teleop.tar.gz`。

目录调整后若复用旧工作区，应删除曾移动的包各自的 `build/<包名>`、
`install/<包名>` 生成目录并重新构建，避免旧 symlink-install 路径残留。

VR 核心通过同进程 C++ 绑定调用 MoveIt 2 的 RobotModel、RobotState 和官方
KDL IK 插件；`bar_teleop_ik` 还提供独立的标准 ROS IK / FK 服务，供其他程序
复用。两条路径均采用当前 ROS URDF，不依赖 MuJoCo。构建设备包的依赖闭包
会同时构建 IK 包；MoveIt 2 系统依赖由 `rosdep` 安装。
