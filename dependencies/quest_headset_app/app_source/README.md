# Android 源码

此目录是 standalone 内的 Quest 头显与手柄发送端源码。使用上一级 [README.md](../README.md) 和 `build_apk.sh` 构建；分发 APK 位于 `../../device_installers/teleop-head-debug.apk`，重新构建的默认输出为 `../dist/teleop-head-debug.apk`。

手柄 `l` / `r` 保留原头显相对坐标；新增 `h` 为 VrApi 追踪空间中的真实头显姿态。构建、依赖版本、协议、追踪失效处理和许可详见上一级说明。

`Projects/Android` 中保留了原 Gradle 工程供开发者参考；提供的构建脚本直接使用 NDK 与 Android Build Tools，避免旧 Gradle 仓库依赖以及 SDK 的设备部署任务。
