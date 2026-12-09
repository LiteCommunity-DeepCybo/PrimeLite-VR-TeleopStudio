# Prime Lite VR TeleopStudio v2.2.0 组件来源与许可

深度机智对其拥有权利的交付代码采用闭源授权。签署本产品相关协议的客户可依协议修改交付的自有源码，使用和分发范围以双方协议为准。随附第三方代码、资源和独立安装的软件沿用各自条款。完整的提交号、包版本、声明文件路径和 APK SHA-256 可在机器可读清单中查询。[交付许可](LICENSE) · [组件版本](SOURCE-VERSIONS.json)

## ROS 工作区与模型

ROS 工作区基于 `lite_ros2_teleop_VR` 的 `lite_ros2_releop_VR-v0.5` 分支（沿用上游拼写），基线为 `500aba73`。本地 Space Pro 工作分支基线为 `126631c8`。早期抽取的 `lite_ros2` 提交为 `8305fbb3`，其中 `lite_urdf` 子模块指向 `74a3e8bf`。模型文件及网格的包声明为 Proprietary。[ROS 基线](https://github.com/TeamLite-DeepCybo/lite_ros2_teleop_VR/tree/500aba7307f2042e17e7a0740b66840dba44e5b0) · [模型声明](dependencies/lite_urdf/package.xml) · [文件级来源](SOURCE_MANIFEST.json)

`bar_teleop`、`bar_teleop_ik`、`bar_teleop_vr`、`bar_msgs`、`bar_common`、`bar_bringup_lite`、`bar_controllers`、`bar_policy`、`bar_robstride` 和 `bar_socketcan` 的包声明均为 BSD-3-Clause。PICO 与 Quest 适配包保留 DeepCybo 的原许可，Quest 包同时声明 Apache-2.0。每个包的版本与实际 `package.xml` 路径见清单的 `ros_components`。[PICO 适配包许可](bar_teleop/bar_teleop_vr/bar_teleop_pico/LICENSE) · [Quest 适配包许可](bar_teleop/bar_teleop_vr/bar_teleop_quest/LICENSE) · [组件版本](SOURCE-VERSIONS.json)

## 电机控制七个 ROS 包

`dependencies/lite_motor_controller/` 取自 `lite_motor_controller/main@c921aaf8`。本交付在此快照上修改了反馈新鲜度、会话启动与 CAN 工具。上游快照未提供统一根许可，包声明和单文件声明分别记录。[上游快照](https://github.com/TeamLite-DeepCybo/lite_motor_controller/tree/c921aaf8d0156548a72fd61407346e7b3e7a061f) · [本地来源记录](dependencies/lite_motor_controller/UPSTREAM)

- `lite_driver`、`lite_controller` 声明 BSD-3-Clause。驱动包中部分工具、头文件和测试另带 Apache-2.0 声明。[驱动包声明](dependencies/lite_motor_controller/lite_driver/package.xml) · [控制器声明](dependencies/lite_motor_controller/lite_controller/package.xml) · [夹爪安全头文件](dependencies/lite_motor_controller/lite_driver/include/lite_driver/gripper_safety.hpp)
- `lite_calibration` 声明 Apache-2.0。`lite_bringup`、`lite_description` 声明 Proprietary。[标定包](dependencies/lite_motor_controller/lite_calibration/package.xml) · [启动包](dependencies/lite_motor_controller/lite_bringup/package.xml) · [描述包](dependencies/lite_motor_controller/lite_description/package.xml)
- `lite_bridge`、`robstride_msgs` 的上游包声明仍为 `TODO`，包级公开许可未确定。桥内 `safety_labels.hpp` 自带 Apache-2.0 声明；随附的 `joint_state_publisher` 2.4.3 参考副本自带 Willow Garage 的 BSD 三条款及版权声明。[桥包](dependencies/lite_motor_controller/lite_bridge/package.xml) · [消息包](dependencies/lite_motor_controller/robstride_msgs/package.xml) · [桥内头文件](dependencies/lite_motor_controller/lite_bridge/include/lite_bridge/safety_labels.hpp) · [ROS 参考文件](dependencies/lite_motor_controller/lite_bridge/reference/joint_state_publisher_2.4.3.py.bak)

## 微分 IK、ABC 与外部运控

- **Lite 微分 IK**。ROS 接入来自 `feat/vr-lite-ik-tested@3d8d775b`，该分支最初使用 `Lite_IK_node@85563b39`。本版本随附 `Lite_IK_node/main@033f5f22` 的三个 Apache-2.0 头文件，分别实现后端接口、运动学类型和微分求解器，保留文件头原声明。三个文件的交付哈希在版本清单中。[ROS 接入提交](https://github.com/TeamLite-DeepCybo/lite_ros2_teleop_VR/commit/3d8d775bb7eb97879fd0094ed6f54934b050f9ac) · [固定版本源码](https://github.com/TeamLite-DeepCybo/Lite_IK_node/tree/033f5f221a96caf82e9fa00ac2d491411b7179ae/include/lite_ik_node) · [本地引入说明](bar_teleop/bar_teleop_vr/bar_teleop_ik/vendor/lite_ik_node/README.md)
- **ABC 策略源**。ROS 适配取自 `refactor/abc-policy-source@99e6dc24`。随附的 Python 契约库 `dcpolicy` 0.1.0 取自 `lite_abstract_policy_source/main@302637fc`，其包声明为 Proprietary。[ROS 分支](https://github.com/TeamLite-DeepCybo/lite_ros2_teleop_VR/tree/99e6dc240436bfc0150f952c6234010a486466d3) · [契约库快照](https://github.com/TeamLite-DeepCybo/lite_abstract_policy_source/tree/302637fc184b71f82f4563a900e620e98129d0e0) · [本地包声明](dependencies/lite_abstract_policy_source/pyproject.toml)
- **外部运控接口**。`Lite_move_controller/main@a8830b1c` 对应 `MoveTargetArray` 和集成验证使用的 `move_msgs`。`tf2_task_target@3fd400c3` 对应 `TFMessage` 目标话题。两者均由使用该接口的部署方提供，其运控与消息包的 XML 声明记录在版本清单中。[MoveTargetArray 接口版本](https://github.com/TeamLite-DeepCybo/Lite_move_controller/tree/a8830b1c0c6099a90725280e8a9da5e0312c5290) · [TF 接口版本](https://github.com/TeamLite-DeepCybo/Lite_move_controller/tree/3fd400c3d427d4de55413519ad68462a2c2b6fde)

## PICO 与 Quest 输入

- **非 ROS 实现**。两条设备线的行为参考固定在 `Lite-teleop/pico4ultra-v3@29a859e6` 与 `quest3-quest3s-v1@cb0fdf01`。两者的手柄语义用于适配 ROS。PICO 绑定和 Quest 读写器还实际复用了分支中随附的第三方代码，各自来源记录如下。[PICO 分支快照](https://github.com/TeamLite-DeepCybo/Lite-teleop/tree/29a859e6fe2746e04ab7b47ce63129015e772f4f) · [Quest 分支快照](https://github.com/TeamLite-DeepCybo/Lite-teleop/tree/cb0fdf01fbbf8daf9612989c495db449e7013c32)
- **PICO 绑定与解析**。仓内 `xrobotoolkit_sdk` 1.0.2.post2 改编自上述 PICO 分支中的 XR Robotics MIT 原生绑定，并加入同帧快照与有效性处理。`nlohmann/json` 3.11.3 的 MIT 标记和版权保留在头文件内。[改动与原作者](bar_teleop/bar_teleop_vr/bar_teleop_pico/vendor/xrobotoolkit_sdk/NOTICE) · [绑定许可](bar_teleop/bar_teleop_vr/bar_teleop_pico/vendor/xrobotoolkit_sdk/LICENSE) · [JSON 文件声明](bar_teleop/bar_teleop_vr/bar_teleop_pico/vendor/xrobotoolkit_sdk/include/nlohmann/json.hpp)
- **PICO Android 客户端**。随附原版 `XRoboToolkit-PICO-1.1.1.apk`，SHA-256 与上游 v1.1.1 发布资产相同。Unity 客户端仓库根许可为 XR Robotics 的 MIT，仓内 PICO Unity Integration SDK 另有 PICO 自有条款，具体组件按其对应声明使用。Space Pro 的 SwanV1.0 企业采集示例只用于技术对照。[发布资产](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/v1.1.1) · [客户端源码许可](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/blob/9f775b535d781618bd2bb7ef8d6c414c0531387c/LICENSE.txt) · [Swan 示例](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/SwanV1.0) · [PICO SDK 条款](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/blob/9f775b535d781618bd2bb7ef8d6c414c0531387c/PICO%20Unity%20Integration%20SDK/LICENSE.md)
- **PICO PC-Service**。安装器按需下载 v1.0.0 的 Ubuntu 24.04 amd64 安装包，安装时提供主机服务与原生库。该版本上游源码根许可为 Apache-2.0，组件另见上游第三方声明。[发布资产](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/tag/v1.0.0) · [许可证](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/blob/6386009475369615fa984bca0a6e9902cd81eb2a/LICENSE) · [第三方声明](https://github.com/XR-Robotics/XRoboToolkit-PC-Service/blob/6386009475369615fa984bca0a6e9902cd81eb2a/THIRD_PARTY_NOTICE.txt)
- **Quest 读写器、APK 和资源**。接收器与 Android 发送端改编自 Quest 分支内的 `rail-berkeley/oculus_reader`，保留 Apache-2.0 许可。在 ROS 接入中增加头部姿态支持并构建 `teleop-head-debug.apk` 1.1-head-pose，同时保留旧 `teleop-debug.apk`。应用源码、Oculus Mobile SDK 1.50.0 的许可通知及第三方资源声明随本交付保存。重新构建使用的 SDK、NDK、Android 构建工具和 JDK 单独获取。[原项目](https://github.com/rail-berkeley/oculus_reader) · [适配说明](bar_teleop/bar_teleop_vr/bar_teleop_quest/NOTICE) · [原组件许可](dependencies/quest_headset_app/LICENSE.oculus_reader) · [SDK 许可通知](dependencies/quest_headset_app/LICENSE.oculus_mobile_sdk.txt) · [SDK 第三方声明](dependencies/quest_headset_app/THIRD_PARTY_NOTICES.oculus_mobile_sdk.txt) · [APK 构建记录](dependencies/quest_headset_app/build-info.json)

## 系统依赖

Ubuntu、ROS 2 Jazzy、MoveIt 2/KDL、ros2_control、RViz 2、Python、Tk、NumPy、SciPy、ADB 等由目标系统或安装器提供。具体构建和运行版本随部署环境确定，许可证与版权信息随对应系统包或 Python 包安装。安装器和 Python 依赖约束可用于核对部署环境。[安装脚本](install_vr.sh) · [Python 构建依赖](requirements-build.txt)
