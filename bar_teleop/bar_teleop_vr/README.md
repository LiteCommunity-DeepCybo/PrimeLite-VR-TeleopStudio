# Prime Lite VR TeleopStudio 操作手册

适用于小卓VR遥操平台 v2.2.0。以下命令从含有 `start_vr.sh` 的项目根目录执行。

> 本分支（`-dl`）不含底层 `dependencies/`：请先按根目录 README「上层分支：与底层目录并列放置」放好
> 底层目录，再执行下面的安装/启动命令。

<a id="quickstart"></a><a id="prepare"></a><a id="install-oneclick"></a><a id="selfcheck"></a>

## 首次安装

```bash
./start_vr.sh
```

首次打开界面或从 v0.5 升级时，启动器自动调用安装器，准备 ROS 2、依赖、独立 Python 环境并编译。GUI 和 PICO 命令默认安装 x86-64 PC-Service，需网络和管理员权限。仅用 Quest 可以直接运行 `./start_vr.sh quest3`。用 `./start_vr.sh quest3 --check` 校验环境，用 `./start_vr.sh hardware --help` 查看工具；两者均不会安装软件。更新源码后执行 `./build_vr.sh`；改动标定核心 `bar_teleop_vr_core/bar_teleop_vr/calibration.py` 后同样要重新构建再标定，以保证 `install-vr` 与源码一致。

## 控制台导航

导航提供「设备接入」「运行参数」「文件与配置」和「全局日志」，窄窗口中位于顶部。在「设备接入」选择真机后，头显连接、CAN、标定、RViz 检查和会话控制在同一屏内操作。大小变化时按钮自动重新排列，标定过程中会在原面板显示当前阶段的确认、保存或重采操作；标定的现场阶段依次为确认机身（prepare）、连接标定驱动（connect）、标定采样（sample）、校验并保存（save）、本机标定完成（done），并显示 1–5 步进度、操作说明和失败原因。扫描电机后在 CAN 区显示每路 CAN 的“预期 / 已发现 / 缺失 / 多余”与状态（通过、ID 不匹配、扫描出错、未扫描），汇总行显示预期回包数与硬件通信是否通过。最小 600×400 窗口（100% 缩放）下扫描结果面板收起，结果只进控制台日志与事件；800×480 起显示紧凑汇总，更大窗口显示完整内容。硬件配置、标定文件和左右 CAN 端口绑定在「文件与配置」。

「运行参数」保留原有分组，每行随可用宽度显示一至三组参数名称、数值和单位。调整窗口大小时，正在编辑的数值会保留。

宽屏右侧的「简易日志」显示会话状态和最近 10 条事件。窄窗口的真机模式在底部显示当前状态，仿真模式可在顶部展开简易日志。打开「全局日志」可查看完整会话状态和约 1,800 行近期输出，磁盘记录保存在 `log-vr/launcher/`。切换页面后，底部仍可操作当前会话。

<a id="web-console"></a>

## 网页控制台

默认入口是网页控制台：在项目根目录直接运行 `./start_vr.sh`，浏览器打开 `http://127.0.0.1:8766/`；运行 `./start_vr.sh gui` 打开 Tk 控制台。安装与自检和 Tk 版相同；两个控制台使用同一状态机、同一套会话代码和同一份 `lite_config/vr_gui.json`，同一时间只运行其中一个。

```bash
./start_vr.sh web                            # 默认端口 8766，自动打开浏览器
./start_vr.sh web --port 8766 --no-browser   # 指定端口，不自动打开浏览器
```

- 页面导航与 Tk 版一致：设备接入、运行参数、文件与配置、全局日志；宽屏右侧是简易日志，窄屏收拢到顶部；底部始终是会话控制条（START、停止跟随、停止全部）。按钮可用状态由服务端能力位决定，禁用条件与 Tk 版相同。
- 操作流程与上文 Tk 版相同：连接头显、开启仿真或启动真机检查、标定、调参数、看日志。启动、停止和标定提示都显示在简易日志与底部状态行。
- 标定与电机扫描和 Tk 版同源：网页显示两种标定方式、`prepare→connect→sample→save→done` 阶段进度、现场确认按钮与每路 CAN 的扫描卡片；Tk 版显示同一套方式、阶段和结果，只是换成只读汇总与阶段行。网页读 `/api/status`，Tk 读同一份状态机事件，字段与文案一致，见 [网页控制台 API](INTERFACE-WEB.md)。
- 刷新页面或关闭标签都不会中断会话，机器人继续按后台状态运行，重新打开页面即可继续操作。只有点「停止全部」、调用 `POST /api/session/stop`，或在启动终端按 Ctrl+C 才会停止。
- 服务只监听 `127.0.0.1` 并校验本机 token 文件 `lite_config/web_token`；不要把该 token 写入仓库或日志。其他程序调用见 [网页控制台 API](INTERFACE-WEB.md)：路由表、`/api/status` 字段、游标语义与 curl/Python 示例。

操作提示：连接头显和开启会话需要数秒，先看简易日志的当前阶段再操作；真机启动检查后先对照 RViz 与实物姿态，再点 START。服务终端需保持打开，Ctrl+C 退出时会先停止会话并释放头显。

<a id="daily"></a><a id="pico"></a><a id="pico-connect"></a><a id="quest"></a>

## 连接头显

1. 在「设备接入」选择具体头显和有线或 Wi-Fi。USB 下控制台自动刷新 ADB 列表，显示匹配型号的序列号；多台同型号时可手动指定。头显第一次连电脑要允许 USB 调试。
2. 点「连接头显」。有线 PICO 会启动或复用 PC-Service、建立 USB 隧道并打开 XRoboToolkit。应用内使用 `127.0.0.1`，打开 Head、Controller、Send，关闭 Switch w/ A Button。
3. PICO Wi-Fi 可以使用无线 ADB 或原生局域网。已有唯一匹配型号的已授权无线 ADB 端点时会自动选中，多台时请在下拉框选择，也可填头显无线调试的 IP:端口。无线 ADB 会开启反向隧道，头显应用连接 `127.0.0.1`。没有匹配端点且地址留空时，控制台显示“原生局域网”，头显应用填写电脑同一网络下的 IPv4 地址。服务准备后，在启动 ROS 时核对追踪状态。
4. Quest 有线或无线都通过 ADB 使用同一头显应用。Wi-Fi 框可填已授权头显的 `IP:端口`。也可留空，先插入唯一一台对应型号、已授权的 USB Quest，在同一 Wi-Fi 下点连接；成功后可拔线。无线调试地址与 USB 序列号在界面中分别匹配。

## 先用仿真试手

选择「RViz 仿真」，点「连接并开启仿真」，戴好头显并松开所有按键。收到有效追踪、按键保持中性约 0.3 秒后仿真自动就绪。左 X / 右 A 按住跟随、松开保持，左 Y / 右 B 触发该侧分段回零。Trigger 开爪、Grip 合爪，同时按住两者停止夹爪。可暂停、继续或复位仿真。

<a id="hardware"></a><a id="hardware-gui"></a><a id="calibration"></a>

## 接入真机

1. 首次使用先记录 CAN 端口绑定。在「真机遥操 → 文件与配置」选择机器人的硬件配置、标定文件以及双臂或双臂加夹爪模式。点「读取 CAN 口」，根据实际接线选择左右适配器，点「记录左右端口」。本机配置保存左右 USB 串号，后续接口名变化时按串号重新匹配；没有记录串号时，网页版 CAN 区会提示先绑定并禁用「CAN UP」，Tk 版会在 CAN UP/扫描失败时于日志给出原因。
2. 回到「设备接入」，依次点「CAN UP · 准备总线」和「扫描电机」。扫描只向每侧 ID 1–32 查询设备 ID，不使能电机。结果按每路 CAN 显示“预期 / 已发现 / 缺失 / 多余”与状态：**通过**（ID 全部命中）、**ID 不匹配**（缺失或多余，列表标红）、**扫描出错**（显示原因）、**未扫描**；汇总行显示“预期电机回包 N / 16 · 硬件通信通过/待处理”。避免与其他占用相同 CAN 总线的控制程序同时运行。
3. 标定有两种方式，都通过零力矩 MIT 帧获取反馈、由操作员手动完成，并在一次采集中完成左右双臂与双夹爪共 16 轴、自动保存。**上下极限全行程扫描（默认）**：托稳各段，逐关节手动缓慢扫到两端机械限位（至少理论行程 95%），左右夹爪从微张轻合至闭合端。**自然下垂姿态快速标定**：空载双臂自然下垂、双肘伸直、肩部旋转和手腕对齐实体中立标记，稳定采集 1 秒；夹爪端点优先复用已通过 ID/方向/行程校验的旧标定，不合格时同场只采闭合端，全开端按名义 330° 行程推算。主界面没有独立的夹爪标定按钮；标定过程中显示阶段（确认机身 → 连接标定驱动 → 标定采样 → 校验并保存 → 本机标定完成）、1–5 步进度和现场确认按钮。保存前逐轴核对 ID/方向/行程（夹爪闭合到全开为 325°–335°）与两路 CAN 适配器串号，任一项不通过则不写文件，失败原因按轴显示；成功后显示“16 轴标定和序列号已核对”。
4. 扶稳双臂后点「开启 RViz / 启动检查」。这一步会使能真机驱动并进入零力矩。对照模型与实物位置。RViz 真机模式显示经过标定换算的实测关节角。核对后松开控制键，点 **START 5秒缓慢接入VR**。检测到有效追踪与反馈、核对初始目标、确认桥层切入 TRACKING 后，核心用五秒建立增益。就绪后按左右 X/A 跟随。
5. **停止跟随**切到 MIT HOLD（纯阻尼，双臂可能缓慢下落）。再次 START 可重新接入。**停止全部**结束此次会话并回收其进程。「显示 RViz」可将本次会话中被遮挡或最小化的窗口调回前台。X11 使用 Wnck，原生 Wayland 可用桌面窗口切换器。

<a id="manual"></a><a id="manual-env"></a>

## 终端使用相同流程

```bash
./start_vr.sh hardware ports
./start_vr.sh hardware bind --left can0 --right can1 --output lite_config/can_ports.yaml
./start_vr.sh hardware can-up --hardware-config lite_config/can_ports.yaml
./start_vr.sh hardware scan --hardware-config lite_config/can_ports.yaml
```

按现场接线替换示例中的左右接口名。扫描与标定只能真机模式运行；扫描只查询 ID，不使能电机。首次标定选下面前两种方式之一即可，两种都一次完成 16 轴并自动保存（`--joint-group all` 是默认值）：`--method range` 对应上下极限全行程扫描，`--method ii_pose` 对应自然下垂姿态快速标定。按终端提示确认姿态或手动扫程；快速标定中夹爪会复用已通过校验的旧端点，否则同场只采闭合端并按名义 330° 推算全开。浏览器/Tk 主界面不再有独立夹爪按钮，`--joint-group grippers` 仅作为只重采夹爪闭合端的高级维护入口。

```bash
# 上下极限全行程扫描（默认方式）：逐轴手动扫两端，16 轴一次完成并自动保存
./start_vr.sh hardware calibrate --hardware-config lite_config/can_ports.yaml --method range --joint-group all --output lite_config/calibration.yaml
# 自然下垂姿态快速标定：夹爪复用旧端点，或在同场只采闭合端后按 330° 推算全开
./start_vr.sh hardware calibrate --hardware-config lite_config/can_ports.yaml --method ii_pose --joint-group all --output lite_config/calibration.yaml
# 高级维护入口（主界面没有按钮）：只重采夹爪闭合端，双臂零位保留
./start_vr.sh hardware calibrate --hardware-config lite_config/can_ports.yaml --method range --joint-group grippers --output lite_config/calibration.yaml
```

```bash
./start_vr.sh pico5 --mode simulation --connection usb
./start_vr.sh quest3s --mode simulation --connection wifi
./start_vr.sh pico5 --mode hardware --hardware-config lite_config/can_ports.yaml --calibration-file lite_config/calibration.yaml
```

在真机交互终端依次使用 `START`、`damp`、`stop`。仿真支持 `pause`、`resume`、`reset` 与 `stop`。Ctrl-C 请求整个会话停止。单独打开 GUI 使用 `./start_vr.sh`。命令参数与优先级见 `./start_vr.sh --help`，可用 `--profile <JSON>` 复用保存的参数。

<a id="overview"></a><a id="technical"></a><a id="ik"></a><a id="gains"></a><a id="return"></a><a id="loop"></a>

## 参数与关节控制

「运行参数」按仿真响应、真机跟随、姿态偏好、分段回零、通用与夹爪分组。调好后保存或导出，下一次启动生效。载入旧参数时保留已保存的有效数值。缺少的字段使用新版默认值。默认连续跟随采用 Lite 微分 IK，可选 MoveIt/KDL 对照。仿真默认上限为 1.8 rad/s、1.5 m/s、7 rad/s；真机使用自己的限速、每关节 Kp/Kd。普通 X/A 跟随启用模型自碰撞检查；分段回零沿用既有路线，现场桌面等外部障碍物需要由操作者观察。

<a id="recover"></a><a id="diagnostics"></a><a id="troubleshooting"></a><a id="verify"></a><a id="limits"></a><a id="developer"></a>

## 识别和排查

- USB 无设备时检查线缆、开发者模式和头显授权；同一台电脑连接多台设备时核对型号与序列号。PICO 有线和无线 ADB 使用 `127.0.0.1`，原生局域网模式使用电脑局域网地址。
- START 未就绪时先看「简易日志」的会话状态，再打开「全局日志」查看详细原因。检查两侧 CAN 安全状态、真实反馈的新鲜度、标定范围、桥层控制器状态及头显按键是否释放。修复后重新显式 START。
- 电机扫描显示“ID 不匹配/扫描出错”时核对电机 ID 与左右适配器接线；提示未记录 CAN 串号时先回「文件与配置」记录左右端口绑定。标定未通过时看结果行的分轴原因（ID/方向/行程或两路 CAN 串号核对），处理后在真机上重新完整标定；网页版可在「全局日志」查看本次扫描与标定日志。
- 会话日志保存在 `log-vr/launcher/`，包括版本、参数 YAML、跟随诊断和退出原因。诊断分别记录目标与命令的末端误差，以及编码器实测和命令的偏差。
- 环境自检使用 `./start_vr.sh --check`。仿真、测试和真机验证的范围记录在 [VALIDATION.md](../../VALIDATION.md)。对接其他 ROS 项目见 [接口契约](INTERFACE.md)。
