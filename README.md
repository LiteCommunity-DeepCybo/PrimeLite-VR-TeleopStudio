# 小卓Prime Lite具身智能教育机器人操作台

**Prime Lite VR TeleopStudio 小卓VR遥操平台 · v2.2.0**

默认打开网页控制台（`./start_vr.sh`，本机浏览器 `http://127.0.0.1:8766/`）；运行 `./start_vr.sh gui` 打开 Tk 控制台。两者共用同一状态机与同一份 `lite_config/vr_gui.json`。

> **本分支为「上层-only」发行版（`-dl`）**：只包含上层（`bar_teleop/` 遥操层、启动/构建脚本与文档），
> **不含底层 `dependencies/`**（电机控制层、ROS 包、设备安装器）。使用前请把底层目录放到本目录下，
> 命名为 `dependencies/`（与 `bar_teleop/` 同级）。参见下方「上层分支：与底层目录并列放置」。

## 上层分支：与底层目录并列放置（-dl）

本分支需要底层目录才能构建与运行。所需底层目录与完整版
`PrimeLite-VR-TeleopStudio-v2.2.0` 里的 `dependencies/` 完全一致（也可按
[SOURCE-VERSIONS.json](SOURCE-VERSIONS.json) 的固定 commit 从对应仓库获取）。

把底层目录与本目录**并列放置**后，二选一即可用：

```bash
# 方式一：软链（推荐，底层目录可在别处单独维护）
ln -s ../<你的底层目录名> dependencies

# 方式二：直接复制进本目录（与 bar_teleop/ 同级）
cp -a ../PrimeLite-VR-TeleopStudio-v2.2.0/dependencies ./dependencies
```

完成后照常使用：

```bash
./start_vr.sh            # 默认网页控制台
./start_vr.sh gui        # Tk 控制台
./install_vr.sh          # 首次一键安装依赖并编译
./build_vr.sh            # 更新源码后重建
```

未放置 `dependencies/` 前，`./start_vr.sh` / `./build_vr.sh` / `./install_vr.sh` 会因找不到底层包而报错。

使用 PICO 4 Ultra、PICO 5 Space Pro Enterprise、Meta Quest 3 或 Meta Quest 3S 的手柄，在 RViz 中操控虚拟 Lite，或通过 ROS 2 操控真实双臂与夹爪。图形界面和终端共用设备连接、参数校验、运动接入与停止流程。

真机标定与电机扫描已按参考数采端对齐：两种标定方式（上下极限全行程扫描 / 自然下垂姿态快速标定）都一次完成 16 轴并自动保存；扫描结果按每路 CAN 卡片显示“预期 / 已发现 / 缺失 / 多余”与状态。网页控制台与 Tk 控制台显示同一套方式、阶段和结果。

## 安装与启动

在本目录执行。部署基线为 Ubuntu 24.04 x86-64 和 ROS 2 Jazzy。（本分支需先放好底层 `dependencies/`，见上方说明。）安装器负责系统依赖、专用 Python 环境、工作区编译与检查。

```bash
./start_vr.sh
```

首次打开界面或从 v0.5 升级时，启动器自动安装所需依赖并编译。界面和 PICO 命令会准备 PC-Service；仅用 Quest 可直接运行 `./start_vr.sh quest3`。设备需开启开发者模式并授权 USB 调试。`./start_vr.sh --check` 和 `--help` 只读。已有依赖、更新了源码时运行 `./build_vr.sh`。

改了标定核心 `bar_teleop/bar_teleop_vr/bar_teleop_vr_core/bar_teleop_vr/calibration.py` 后要重新执行 `./build_vr.sh` 再标定：标定由 `install-vr` 安装的 ROS 节点 `calibrate_vr` 执行，重新构建可确保运行环境与源码一致。

网页控制台使用与 Tk 版相同的安装、自检和会话；同一时间只运行其中一个控制台。

```bash
./start_vr.sh web                            # 网页控制台，默认端口 8766，自动打开浏览器
./start_vr.sh web --port 8766 --no-browser   # 指定端口，不自动打开浏览器
```

网页控制台只监听 `127.0.0.1`。首次启动生成 `lite_config/web_token`（权限 0600），其他本机程序读取该文件并带请求头 `X-VR-Console-Token` 调用 `/api/*`。[路由表与调用示例](bar_teleop/bar_teleop_vr/INTERFACE-WEB.md)

## 终端操作

```bash
./start_vr.sh pico5 --mode simulation --connection usb
./start_vr.sh quest3s --mode simulation --connection wifi --serial 192.168.1.52:5555
./start_vr.sh hardware --help
```

第二行的地址替换为实际 Quest 地址。PICO Wi-Fi 可用已授权无线 ADB，自动匹配后头显应用连接 `127.0.0.1`；也可用 `--serial IP:端口` 指定。没有匹配的无线端点且地址留空时走原生局域网，头显应用连接电脑局域网 IP。终端四个型号键是 `pico4u`、`pico5`、`quest3`、`quest3s`。旧 `pico`、`quest` 入口继续可用。

真机首次使用先在「文件与配置」记录左右 CAN 端口绑定：点「读取 CAN 口」，按实际接线选择左右适配器并点
「记录左右端口」。本机配置保存左右 USB 串号，后续接口名变化时按串号重新匹配。之后准备总线、扫描电机、
校验或完成标定。扫描电机只向两路 CAN 的 ID 1–32 查询设备 ID，不使能电机；每路显示
“预期 / 已发现 / 缺失 / 多余”与状态（通过、ID 不匹配、扫描出错、未扫描）。标定有两种方式：默认
「上下极限全行程扫描」逐轴手动扫到两端机械限位；「自然下垂姿态快速标定」在空载双臂自然下垂、
双肘伸直、肩腕对齐中立标记时采集，夹爪优先复用已通过 ID/方向/行程校验的旧端点，否则同场只采闭合端
并按名义 330° 推算全开。两种方式都在一次采集中完成 16 轴并自动保存，没有独立的夹爪标定按钮；
保存前逐轴核对 ID/方向/行程和两路 CAN 适配器串号，任一项不通过则不写文件。以下示例使用已匹配本机的
配置文件。启动检查后在交互终端输入大写 `START` 缓升接入、`damp` 停止跟随、`stop` 结束整个会话。
图形界面提供相同操作。[操作手册与标定命令](bar_teleop/bar_teleop_vr/README.md#hardware)

```bash
./start_vr.sh pico5 --mode hardware --connection usb --hardware-config lite_config/can_ports.yaml --calibration-file lite_config/calibration.yaml
```

## 软件分层

- **遥操层**在 `bar_teleop/bar_teleop_vr/`。两款 PICO 共用 XRoboToolkit，Quest 共用 ADB 接收器，均输出 `bar_msgs/VRState`。跟随、回零、连续 IK 与 RViz 消费这一统一输入。默认使用 Lite 微分 IK，可在「运行参数」选择 MoveIt/KDL 进行对照。
- **标定与扫描**由 `bar_teleop_vr` 的 `calibrate_vr`、`lite_driver` 的只读 ID 查询和脚本层 `vr_robot_tools.py` 编排。两种标定方式都一次完成 16 轴并在保存前逐轴核对 ID/方向/行程与 CAN 串号；扫描只查询 ID、不使能电机。网页与 Tk 只渲染同一份结构化结果，参考接口见 [网页控制台 API](bar_teleop/bar_teleop_vr/INTERFACE-WEB.md)。改动 `calibration.py` 后需 `./build_vr.sh` 重建。
- **网页控制台层**在 `bar_teleop/bar_teleop_vr/scripts/` 的 `vr_web_console.py`、`vr_web_server.py` 与 `vr_web_ui/`。它把 Tk 控制台的同一状态机渲染成本机页面和 HTTP API，复用遥操层，不复制 ROS 逻辑；接口见 [网页控制台 API](bar_teleop/bar_teleop_vr/INTERFACE-WEB.md)。
- **电机控制层**在 `dependencies/lite_motor_controller/`。该层拥有 SocketCAN、标定换算、ros2_control 控制器与数据源仲裁。直接真机运行时，VR 核心只向 `/lite_bridge/motion_command` 发布关节目标。START、阻尼和数据源切换通过桥层服务进行。
- **ABC 策略接入**向单独部署的 Lite_move_controller 提供末端目标，依赖其相应版本的 `move_msgs` 和数据源授权。普通 GUI 和终端真机会话使用上面的电机关节通路。[ROS 接口与外部集成](bar_teleop/bar_teleop_vr/INTERFACE.md)
- **本机状态**保存在 `lite_config/` 和 `log-vr/launcher/`。左右 CAN 适配器的绑定、标定结果及 GUI 参数属于各台机器。每次会话保存 Git 版本、ROS 参数、运行日志和退出原因。

软件条款见 [LICENSE](LICENSE)。组件许可与版本见 [THIRD-PARTY.md](THIRD-PARTY.md) 和 [SOURCE-VERSIONS.json](SOURCE-VERSIONS.json)。已完成的测试与实机验证范围见 [VALIDATION.md](VALIDATION.md)。
