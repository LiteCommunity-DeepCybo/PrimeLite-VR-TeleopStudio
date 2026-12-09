# Quest 头显坐标发送端

此目录提供已经构建的 Quest APK、对应 Android 源码和可重复执行的构建脚本。APK 保留原遥操程序的包名、Activity、日志标签和手柄协议，增加真实头显 6DoF 数据。

- 分发 APK：`../device_installers/teleop-head-debug.apk`（本地重新构建输出为 `dist/teleop-head-debug.apk`）
- 文件校验：`APK_SHA256SUMS`，在本目录执行 `sha256sum -c APK_SHA256SUMS`
- Android 包名：`com.rail.oculus.teleop`
- Activity：`com.rail.oculus.teleop.MainActivity`
- 版本：`versionCode=2`、`versionName=1.1-head-pose`
- 架构：`arm64-v8a`

沿用原公开调试签名，与旧 `teleop-debug.apk` 的证书一致，可覆盖更新。旧 APK 只发送左右手柄，不能提供真实头显坐标。本目录的构建脚本只生成和校验 APK，不会连接、安装或启动头显。需要安装时，使用 standalone 的设备安装步骤并选择新版 APK。

## ROS 接入与协议

APK 数据格式、跟踪有效性、坐标、ROS 消息和 TF2 契约统一见
[VR 对外接口](../../bar_teleop/bar_teleop_vr/INTERFACE.md)。安装与运行按
[Quest 操作步骤](../../bar_teleop/bar_teleop_vr/README.md#quest) 执行。
本页只维护发送端的版本、构建与许可信息。

## 从源码构建

已实际验证以下组合：Oculus Mobile SDK 1.50.0、Android NDK r21e、API 26、Android Build Tools 29.0.2、OpenJDK 11。全部工具可解压到临时目录，不要求系统安装 Android Studio。使用 SDK 自带 `ndk-build` 工程，再以官方 `aapt` / `javac` / `dx` / `zipalign` / `apksigner` 打包，不依赖 Gradle、已停用的 JCenter 或 SDK 中的设备部署任务。

先从官方来源下载并解压工具；下载包的 SHA256 记录在 `toolchain-downloads.sha256`：

- [Meta Oculus Mobile SDK 1.50.0](https://securecdn.oculus.com/binaries/download/?id=4643347799061523)
- [Google Android NDK r21e](https://dl.google.com/android/repository/android-ndk-r21e-linux-x86_64.zip)
- [Google Android API 26](https://dl.google.com/android/repository/platform-26_r02.zip)
- [Google Android Build Tools 29.0.2](https://dl.google.com/android/repository/build-tools_r29.0.2-linux.zip)
- JDK 11：可使用 Ubuntu 官方 `openjdk-11-jdk-headless` / `openjdk-11-jre-headless` 软件包，也可使用已有 JDK 11。

然后设置实际工具路径：

```bash
export OCULUS_MOBILE_SDK=/path/to/ovr_sdk_mobile_1.50.0
export ANDROID_NDK_HOME=/path/to/android-ndk-r21e
export ANDROID_BUILD_TOOLS=/path/to/build-tools/android-10
export ANDROID_PLATFORM_JAR=/path/to/platforms/android-8.0.0/android.jar
export JAVA_HOME=/path/to/jdk-11
./build_apk.sh
```

可选首个参数指定输出目录，例如 `./build_apk.sh /tmp/quest-apk`；`BUILD_JOBS=4` 可限制编译并发。脚本在临时目录复制 SDK 和源码，退出时清理临时产物，不修改输入 SDK。脚本只在输出目录生成 APK，并在终端打印本次构建的 SHA256；编译路径、工具版本和打包时间可能改变 APK 哈希，分发时应同步更新 `APK_SHA256SUMS`、`build-info.json` 和接收端安装脚本的固定哈希。

分发 APK 的构建、签名和包信息检查结果统一见 [验证记录](../../VALIDATION.md)。
本地重新构建后仍需校验新产物；真实追踪与设备兼容性需戴上头显后验证。

## 源码与许可

`app_source/` 来自本工作区原 `Lite-teleop-quest/deps/oculus_reader/app_source`，修改只在 standalone 内。新增采集位于 `Src/OculusTeleop.cpp`；Manifest 版本递增；Gradle settings 中 SampleFramework 路径修正为官方 SDK 1.50.0 的实际布局。原手柄计算与按钮逻辑保留。

保留 `LICENSE.oculus_reader`、`LICENSE.oculus_mobile_sdk.txt` 和 `THIRD_PARTY_NOTICES.oculus_mobile_sdk.txt`。SDK 工具链本身不随此目录打包。
