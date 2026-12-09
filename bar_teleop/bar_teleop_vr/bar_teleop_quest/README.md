# bar_teleop_quest 开发参考

Meta Quest 3 / Quest 3S 的原生 ROS 2 USB / ADB 输入包。位于
`bar_teleop/bar_teleop_vr/` 分类目录内，与 `bar_teleop_pico/` 和共享核心源码目录
`bar_teleop_vr_core/` 平级。同构遥操位于 `bar_teleop/bar_teleop_homogeneous/`；
共享核心的 ROS 包名仍为 `bar_teleop_vr`。设备协议来自 `TeamLite-DeepCybo/Lite-teleop` 的
`quest3-quest3s-v1`，固定源码版本 `cb0fdf01fbbf8daf9612989c495db449e7013c32`。

客户安装、启动和操作统一使用 [VR 操作入口](../README.md)：
[环境准备](../README.md#prepare)、[Quest 设置](../README.md#quest)、
[数据验收](../README.md#verify)、[日常操作与退出](../README.md#daily)、
[断流恢复与复位](../README.md#recover)、[故障排查](../README.md#troubleshooting)。
本页记录设备适配层的依赖、开发入口与验证方法。

完整 launch 默认已包含 `quest_input`，不要额外启动第二个采集节点。
开发独立输入源时，共享 launch 必须设置 `start_device:=false`，同一输入话题只保留一个采集源。

## ADB 与运行依赖

节点依赖主机 ADB、运行解释器中的 `pure-python-adb`，以及头显上安装的固定版本 APK。
默认固定水平参考的手柄控制及头显坐标均需安装交付目录 `dependencies/device_installers/teleop-head-debug.apk`
（版本 `1.1-head-pose`），并保持头显有效追踪。旧 APK 只可用于显式旧参考模式；
坐标、失效恢复和兼容参数统一见 [接口文档](../INTERFACE.md#coordinates)。
使用本包内的精简 Apache-2.0 ADB 读取器，已安装节点不依赖下载工作树。
节点不会安装、替换或卸载头显应用。设备节点的 `serial` 参数对应共享 launch 的
`quest_serial`；多设备时必须明确选择同一个序列号进行安装和采集。

## 开发与验证

消息、坐标、源时间、TF2、QoS、参数及 APK 数据协议统一见
[VR 对外接口](../INTERFACE.md)。本页只保留设备适配层的依赖和开发入口。
Quest 跟随期间应保持头部和身体朝向稳定，调整站姿前先松开 X/A；
完整操作与恢复流程按上方操作手册执行。

`reader.py` 负责 ADB 读取、对时和数据解析，`quest_input.py` 管理 ROS 节点与发布。
修改时重点验证启动前历史日志、积压/重复数据、时钟异常和连接断开，确保旧记录
不能成为新的有效输入。APK 源码和构建方法见
[Quest 发送端开发说明](../../../dependencies/quest_headset_app/README.md)。

在完整交付目录加载环境后，可选择一个已授权的 USB 设备单独启动采集：

```bash
source bar_teleop/bar_teleop_vr/scripts/env.sh
ros2 run bar_teleop_quest quest_input --ros-args -p serial:=QUEST_SERIAL
```

将 `QUEST_SERIAL` 替换为 `adb devices -l` 显示的序列号。运行同设备完整 launch 前
先停止该调试节点。无头显测试见 `test/test_quest_reader.py`、
`test/test_quest_contract.py`、`test/test_quest_head_publication.py`；统一测试命令见
[开发测试](../README.md#developer)。USB 重连后应按操作手册重启采集。

## 来源与许可

本包许可见 [LICENSE](LICENSE)。第三方读取器原始许可见
[LICENSE.oculus_reader](LICENSE.oculus_reader)，来源和修改见 [NOTICE](NOTICE)。

已完成的检查与验证边界统一见 [验证记录](../../../VALIDATION.md)。
