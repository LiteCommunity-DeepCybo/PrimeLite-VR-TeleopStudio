# bar_teleop_pico 开发参考

PICO 4 Ultra 与 Space Pro Enterprise 的 ROS 2 输入包。位于 `bar_teleop/bar_teleop_vr/` 分类目录内，
与 `bar_teleop_quest/` 和共享核心源码目录 `bar_teleop_vr_core/` 平级。
同构遥操位于 `bar_teleop/bar_teleop_homogeneous/`；共享核心的 ROS 包名仍为 `bar_teleop_vr`。
基于 `TeamLite-DeepCybo/Lite-teleop` 的 `pico4ultra-v3`，固定源码版本
`29a859e6fe2746e04ab7b47ce63129015e772f4f`。

客户安装、启动和操作统一使用 [VR 操作入口](../README.md)：
[环境准备](../README.md#prepare)、[PICO 设置](../README.md#pico)、
[数据验收](../README.md#verify)、[日常操作与退出](../README.md#daily)、
[断流恢复与复位](../README.md#recover)、[故障排查](../README.md#troubleshooting)。
本页记录设备适配层的依赖、开发入口与验证方法。

完整 launch 默认已包含 `pico_input`，不要额外启动第二个采集节点。
开发独立输入源时，共享 launch 必须设置 `start_device:=false`，同一输入话题只保留一个采集源。

## SDK 与运行依赖

适配器依赖 PC-Service 原生 `libPXREARobotSDK.so`、配套头显 XRoboToolkit APK，
以及本包 `vendor/xrobotoolkit_sdk` 中的增强 Python 扩展。扩展必须使用构建和运行
ROS 节点的同一个 Python 解释器编译，不能跨 Python 版本复用二进制。
增强接口与源码布局见 [SDK 开发说明](vendor/xrobotoolkit_sdk/README.md)。
已安装节点不依赖 `Lite-teleop-pico` 下载工作树；本包不包含原生 SDK 二进制，
也不自动安装或启动 PC-Service。

## 开发与验证

消息、坐标、源时间、TF2、QoS、参数和 PICO 采集协议统一见
[VR 对外接口](../INTERFACE.md)。本页只保留设备适配层的构建和开发入口。
操作时按住 X/A 跟随、松开保持；完整操作与恢复流程按上方操作手册执行。

主要实现分工：`reader.py` 读取增强 SDK 原子快照，处理源新鲜度与手柄参考系；
`pico_input.py` 管理 ROS 节点和发布；共享核心中的 `devices.py`、`tracking_tf.py`
负责坐标填充和 TF2 广播。修改采集逻辑时应保留每个追踪对象的源采样记录，
并运行覆盖缓存、失效、重启和参考系变化的测试。

在完整交付目录加载环境后，可单独启动采集进行调试：

```bash
source bar_teleop/bar_teleop_vr/scripts/env.sh
ros2 run bar_teleop_pico pico_input
```

运行同一设备的完整 launch 前先停止该调试节点。无头显的采集层测试入口为
`test/test_pico_reader.py`、`test/test_native_snapshot.py` 和
`test/test_pico_head_publication.py`；统一测试命令见
[开发测试](../README.md#developer)。真实追踪、USB 连接和重新居中仍需现场验证。

## 来源与许可

本包许可见 [LICENSE](LICENSE)。增强 SDK 的来源、修改和第三方许可见
[NOTICE](vendor/xrobotoolkit_sdk/NOTICE) 与 [SDK LICENSE](vendor/xrobotoolkit_sdk/LICENSE)。

已完成的检查与验证边界统一见 [验证记录](../../../VALIDATION.md)。
