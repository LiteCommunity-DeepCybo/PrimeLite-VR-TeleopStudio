# 独立运行与拆出集成验证

## 标定与电机扫描对齐（2026-12-09）

本轮把 VR 控制台的标定与电机扫描对齐参考项目 Prime-Lite-pi05-datacollection-v1.3.0。标定改为两种
方式，**上下极限全行程扫描（`full`，内部键 `range`）**与**自然下垂姿态快速标定（`quick`，内部键
`ii_pose`）**都一次完成左右双臂与双夹爪（含夹爪模式 16 轴）并自动保存，主界面删除独立“开始夹爪
标定”按钮。快速标定优先复用已通过 ID/方向/行程校验的旧夹爪端点，不合格时同场只采闭合端并按名义
330° 推算全开端；保存前逐轴核对 ID/方向/行程（夹爪闭合到全开 325°–335°）与两路 CAN 适配器 USB
串号绑定，任一项不通过则不写文件，并给出分轴原因。电机扫描结果改为按每路 CAN 的结构化结果：预期/
已发现/缺失/多余、状态（未扫描、扫描出错、通过、ID 不匹配）、汇总行与报告链接；网页与 Tk 使用
同一套方式、阶段和文案，HTTP API 通过 `/api/status` 的 `scan` 与 `calibration` 段向其他项目提供
同样的结构（见 [网页控制台 API](bar_teleop/bar_teleop_vr/INTERFACE-WEB.md#status)）。

**测试与构建。** 本轮实际执行：

```bash
source bar_teleop/bar_teleop_vr/scripts/env.sh
(cd bar_teleop/bar_teleop_vr/bar_teleop_vr_core && python -m pytest -q)
(cd bar_teleop/bar_teleop_vr/scripts && python -m pytest -q)
./build_vr.sh
```

- VR 核心：`745 passed, 2 skipped`（约 28.35 秒）。
- 脚本层全量（含 Tk GUI、Xvfb 布局、网页 console/HTTP 套件）：`579 passed`（约 11.34 秒）。
- `./build_vr.sh`：13 个包构建成功（约 6.32 秒），退出码 0。

**实机只读核对（本轮追加）。** 重新构建后以 `./start_vr.sh web --no-browser` 启动真实网页控制台，
切到真机模式后通过 `POST /api/motors/scan` 实跑一次只读电机扫描：`scan.report_state=ready`、
`hardware_ok=true`、`confirmed_total/expected_total=16/16`，两路卡片均为「通过」（can0 11–18、
can1 21–28）；扫描只读查询电机型号与 ID，未使能电机、未启动 ROS 遥操。`./start_vr.sh --check`
0 项失败。截图与归档：`log-vr/validation-v2.2.0/calibration-scan-20261209/`
（`web-scan-results-1600.png`、`web-calibration-sampling-1600.png`、`tk-calibration-*.png`）。

**界面核对。** 网页控制台用无头 Chrome 和 mock 数据在 1600×1000、1280×800 与 200% DPI 下渲染扫描
四类状态（未扫描/扫描出错/通过/ID 不匹配）、CAN 绑定提示、标定两种方式、`prepare→connect→sample→
save→done` 阶段、现场确认按钮、取消对话框和完成/失败汇总；截图保存在 `/tmp/vr-calib-ui-shots/`，
逐图检查记录在 `/tmp/vr-calib-ui-checks.json`（`jsErrors` 为空、无横向溢出，报告链接在
`report_url=null` 时降级为“查看本次扫描日志”）。Tk 版用 Xvfb 和 mock 扫描/标定数据渲染后截图，
保存在 `/tmp/tk1440-*.png`、`/tmp/t1280-*.png`、`/tmp/tk800-*.png`、`/tmp/tk600-*.png`、
`/tmp/tk200-*.png`、`/tmp/tk1600dpi200-*.png`（生成脚本 `/tmp/shot_tk.py`），并覆盖 600×400 最小
窗口与 100%/200% 缩放布局。以上截图使用模拟状态，不是真机会话。

**API 核对。** 在与启动脚本同源的临时服务（`127.0.0.1:8877`，只读、未启动 ROS）上用 `curl` 实跑：
`/api/constants` 返回 `calibration_methods`（含 `method`/`default`）、`calibration_stages`、
`calibration_prompt_choices`、`gripper_mode_notes`；`/api/status.scan` 在未扫描时为
`report_state=none`、`report_url=null`、`expected_total=16`、`binding_ready=false`（本机尚未记录
左右串号，`binding_message` 给出原因）；仿真模式下 `POST /api/calibration/start` 返回 400
“请先选择真机模式，再开始机器人标定。”，`method` 非法返回 400“标定方式必须是 full 或 quick”，
`group` 非法返回 400“标定范围只能是 all/arms/grippers”；切到真机模式后
`capabilities.calibrate=true`、`calibration_controls.start=true`，与源码一致。核对过程未启动会话、
CAN、电机或标定。

**未做与已知限制。**

- **未做真机标定**：标定需要操作员现场托稳双臂、完成自然下垂或全行程扫程确认，本轮未连接 CAN、
  电机或头显，未使能电机、未写入标定文件；真机扫描/标定仍需现场验收。
- **无 HTML 硬件报告**：`scan.report_url` 恒为 `null`，参考数采端的完整硬件报告页没有移植；网页在
  扫描后显示“查看本次扫描日志 ↗”跳到全局日志，集成方读取 `scan.buses` 与 `log`。
- **Tk 最小窗口**：600×400（100% 缩放）下扫描结果面板收起，摘要只进控制台日志与事件；800×480 起
  显示紧凑汇总，更大窗口显示完整内容。网页版按页面布局显示扫描卡片。
- 网页与 Tk 截图使用 mock 数据；真实 ROS 反馈、CAN 适配器与电机行为仍以现场验证为准。

## 网页控制台（2026-12-09）

新增与 Tk 控制台并列的网页控制台（`./start_vr.sh`，默认入口；`./start_vr.sh gui` 打开 Tk）。两者共用
`vr_web_console.py` 的同一状态机和同一份 `lite_config/vr_gui.json`，网页层只把状态渲染成页面并通过
`vr_web_server.py` 暴露本机 HTTP API；未改动 `vr_gui.py`、`vr_theme.py`。服务只监听 `127.0.0.1`，
默认端口 8766，token 保存在 `lite_config/web_token`（0600），所有 `/api/*` 需要请求头
`X-VR-Console-Token`。路由、字段与调用方式见
[网页控制台 API](bar_teleop/bar_teleop_vr/INTERFACE-WEB.md)。

**API 核对。** 在与启动脚本同源的临时服务（`127.0.0.1:8899`，token 读自同一文件）上用 `curl` 实跑：
缺少或错误 token 均为 401；`GET /api/constants`、`/api/status`、`/api/health` 与
`/api/manual`、`/manual` 正常返回；`events_after`/`log_after` 增量游标与非法游标 400；非本机 Host
返回 403；`POST /api/session/control` 缺 `action` 返回 400、当前状态不允许的动作返回 409；
无会话时 `POST /api/session/stop` 返回 200 且幂等；`/api/options` 在仿真与真机间切换后
`capabilities`（`can_up`、`scan_motors`、`calibrate_arms`、`calibrate_grippers`）、
`calibration.controls.start_arm/start_gripper`、`session.start_label` 与 `session.viewer` 随之变化；
`/api/devices/scan` 与 `/api/can/ports` 同步返回设备与 CAN 列表；`POST /api/session/stop` 在会话启动后
立即返回并结束任务。临时服务未加载 ROS 环境，`POST /api/session/start` 的环境检查按预期在
`session.status` 报告 FAIL（未 source ROS、缺 rclpy），未启动电机或真实 ROS 会话。头显连接、
文件选择对话框与真机流程未在本次命令行核对中触发。

**测试。** 本轮新增套件为 `scripts/test_vr_web_console.py`、`scripts/test_vr_web_server.py`，原有 Tk
套件保留。推荐入口：

```bash
source bar_teleop/bar_teleop_vr/scripts/env.sh
pytest bar_teleop/bar_teleop_vr/scripts/test_vr_web_console.py \
       bar_teleop/bar_teleop_vr/scripts/test_vr_web_server.py
pytest bar_teleop/bar_teleop_vr/scripts
```

本轮 pytest 结果：新增网页套件 37 项通过（`test_vr_web_console.py` 22 项、
`test_vr_web_server.py` 15 项）；在 `source bar_teleop/bar_teleop_vr/scripts/env.sh` 后全量
`pytest bar_teleop/bar_teleop_vr/scripts` 557 项通过（含原有 Tk GUI、Xvfb 布局与启动脚本测试），
耗时约 7 秒。另用 `./start_vr.sh web --no-browser --port 8766` 实跑入口：`/`、`/api/health`、
`/api/status` 正常返回，token 注入生效。无头 Chrome 在 1600×1000、1280×800 与 780×560
（200% 缩放）下截图核对四个页面，`capabilities` 驱动的按钮禁用状态与后端一致，页面无外链与 CDN
依赖，截图保存在 `log-vr/validation-v2.2.0/web-console/`。真实头显连接、原生文件对话框、
ROS 仿真/遥操会话与标定采样仍需在实机上验收。

## 网页/Tk 细节与 RViz 姿态、参数默认值（2026-12-09 晚）

- 网页与 Tk 同步：设备接入 hero 机器人图换成 900×600 高清素材；移除「收起/展开操作说明」，说明始终显示；
  运行模式（RViz 仿真 / 真机遥操）移出卡头、独立整行放大；全局日志可拖选/Ctrl+A 全选，并新增「复制全部」（网页）
  与「全选」（Tk）。
- 参数默认值更新为最新调参值：`position_scale=1.4`、`simulation_max_joint_speed=1.8`、`max_joint_speed=2.5`
  （`vr_profile.py` 的 `PARAMETER_FIELDS` 默认值，缺失字段/恢复默认即取该值）。
- RViz 双臂外展排查：本仓库 URDF 与数采项目 v1.3.0 模型逐字段/网格一致（非模型问题）。根因一是快速标定把竖直
  下垂的肩 roll 参考锚在 `DEMO_HOME` 的 ∓80°（真实竖直约 ∓90°），使真机显示外偏约 8–10°（指尖 8–10 cm）；根因
  二是仿真 preview 默认肩 roll 为 ∓1.0 rad（∓57°），比下垂更外展。已把仿真 preview 默认改为 ∓80°；真机修正
  建议用「上下极限全行程扫描」重标。详见 `log-vr/validation-v2.2.0/rviz-posture-20261209/report.md`。
- 测试与构建：VR 核心 `745 passed, 2 skipped`；脚本层 `588 passed`；`./build_vr.sh` 13 包成功。截图归档于
  `log-vr/validation-v2.2.0/rviz-posture-20261209/` 与 `/tmp/vr-ui-fix-shots/`、`/tmp/tk-ui-fix-shots/`。

## 真机单屏操作与参数布局（2026-12-08）

在隔离的 Tk 窗口按 100%、150%、200% 桌面缩放验证真机页的 738 组窗口、连接和阶段组合，覆盖普通桌面、矮屏、窄竖窗和最小 600×400 逻辑窗口。切换 USB、Wi-Fi、两种标定方法及采样、保存菜单、指定 CAN ID 等阶段后，核对当前按钮、输入框与提示的实际边界和点击位置。底部 START、停止跟随与停止全部在同一行。仿真与真机来回切换时复用同一组设备选择及连接控件。

按物理屏幕尺寸另做 90 组冷启动场景，覆盖 800×480、1024×600、1366×768、1280×720 和 1920×1080。1280×720 的 200% 缩放用例会自动调低窗口内的有效缩放，标定菜单和安全提示均完整显示。本机截图保存在 `log-vr/validation-v2.2.0/gui-single-screen/`。

「运行参数」在可用宽度变化时分别排成一、二、三列。100% 与 200% 下均验证输入未保存的数值后缩放窗口，数值和输入焦点保留。控制台及启动脚本共 520 项测试通过，包含独立 Xvfb 的真机页布局回归。此轮验证使用界面状态模拟，未驱动电机。

## 高分屏字号与按钮（2026-12-08）

本机 GNOME 桌面采用 200% 缩放。X11 默认报告 96 DPI，桌面字体资源 `Xft.dpi` 为 192。通过 `./start_vr.sh` 在操作员桌面打开新版控制台，窗口客户区为 2960×1860。

在隔离的 Tk 窗口分别按 100%、150%、200% 验证，连接头显、START 和停止按钮的实际高度分别为 56、80、103 像素。900×620 和 960×700 的标准缩放窗口中，真机页的 USB 与 Wi-Fi 连接按钮均完整出现在首屏。此次只验证界面，控制台与启动脚本的 518 项测试通过。

## 控制台布局复核（2026-12-08）

使用真实 Tk 窗口，在 1440×900、1280×800、960×700 三种尺寸下分别切换仿真与真机模式，核对「设备接入」的步骤卡、左侧导航和底部会话控制。在两种宽屏布局中，简易日志位于右侧。在 960×700 的窗口中，简易日志收拢到工作区顶部。窄屏展开简易日志后进入「全局日志」，顶部会话状态、控制台输出和底部操作区可同时查看。此次真机模式核对仅涉及界面，未启动电机。

通过 `./start_vr.sh` 在隔离的虚拟桌面打开控制台。USB 连接的 PICO 5 Space Pro Enterprise（B3110）自动匹配，序列号已填入设备页。启动环境自检通过，控制台与启动脚本的 514 项测试通过，其中包括 60 项 GUI 测试。

本机截图路径相对于项目根目录。

- 1440×900　[仿真](log-vr/validation-v2.2.0/gui-alignment/1440-simulation.png) · [真机](log-vr/validation-v2.2.0/gui-alignment/1440-hardware.png)
- 1280×800　[仿真](log-vr/validation-v2.2.0/gui-alignment/1280-simulation.png) · [真机](log-vr/validation-v2.2.0/gui-alignment/1280-hardware.png)
- 960×700　[仿真](log-vr/validation-v2.2.0/gui-alignment/960-simulation.png) · [真机](log-vr/validation-v2.2.0/gui-alignment/960-hardware.png) · [全局日志与展开的简易日志](log-vr/validation-v2.2.0/gui-alignment/960-expanded.png)

## v2.2.0 验证（2026-12-08）

**构建与接口。** Ubuntu 24.04 x86-64、ROS 2 Jazzy。在只加载系统 ROS 的空安装目录构建 13 个运行包，并用该目录完成 58 项自检。在实际工作区也重新执行了 `./build_vr.sh`、`./start_vr.sh --check` 和安装器 `--check-only`。首次安装、v0.5 升级、只读帮助/检查、安装失败重试及同目录并发启动，均用临时工作区和替身安装器验证。此次没有在裸机上重装 APT 依赖。ABC 的两种 ROS 传输格式使用真实消息类型和 DDS 通信测试，接收端模拟外部运控授权。使用固定 Quest 参考工程和外部 move_msgs 运行 GUI、终端、设备输入、IK、核心和标定的 Python 回归，1,640 项全部通过。电机控制层另有 5 组 C++ CTest 通过。

**头显和 RViz。** B3110 经 USB 被实际图形与终端入口识别。GUI 先连接头显再启动仿真，复用了同一隧道。首轮定时观察结束后，头显尝试连接已关闭的电脑服务，Unity 在 18:47:56 至 18:48:03 记录连接失败。重新启动并保持服务后，18:50:35 同一头显向同一地址 127.0.0.1:63901 建立 TCP 连接。在操作员桌面显示的真实 RViz 中完成了戴头显、按左右 X/A、移动手柄和关节预览的端到端验收。18:51:02 的快照包含 1,958 条 VRState，左右有效样本各 1,957 条，左 X 有效帧 166 条，右 A 有效帧 415 条。两侧按住期间均观察到对应的模型关节变化，模型共 16 个关节。独立合成输入复测中，双手各平移 3 cm，左右最大关节变化分别为 0.1454 和 0.1299 rad。两种仿真场景中真机运动命令发布者计数均为零。暂停、复位、停止及本会话 RViz 窗口识别也已通过。PICO 4 Ultra、Quest 3、Quest 3S 的型号分流与无线 ADB 在本次通过替身测试，未逐台做物理验收。

**五秒接管。** 在独立 ROS 域运行新版 lite_bringup 的 GenericSystem、真实 lite_bridge、VR 核心与操作台的 BridgeMonitor，输入使用带采样序号和年龄的模拟编码器反馈、两侧安全状态及 VRState。实测从零增益切入 TRACKING，肩关节 Kp 在约 4.99 s 达到 90。缓升途中请求停止，Kp 约为 18.44 时读回 hold_controller，核心回到 disabled。再次 START 可以完整接入，停止跟随后读回 MIT HOLD。另一次将左腕 roll 的模拟实测角设为 0.7081335 rad（模型上限 0.6981335 rad）。启动使用真实测量检查边界路径，259 条命令均保持在上限内，五秒缓升完成。GenericSystem 的底层驱动状态与测试注入的 CAN 话题分别产生，以上结果验证软件握手、目标和增益，不衡量真实电机响应。

**现场标定。** 只读枚举本机 CAN 接口并用新版模型校验已有标定。14 轴双臂通过，含夹爪模式报告 `left_gripper: 标定 ID/方向与当前电机模型不一致，请重新标定`。旧文件左右夹爪方向均为 +1，新版模型均为 −1。左夹爪旧端点折算约 321°，也未进入新的 325°–335° 校验范围。本次只读验收保留了原标定文件，也未执行实物 CAN UP、电机扫描、标定写入或电机使能。含夹爪模式须在这台机器上重新采集夹爪后，再做真机跟随与末端精度验收。旧 KDL 与 Lite 的离线对照及历史实测列在下文。

<a id="space-pro-enterprise"></a>
## PICO Space Pro Enterprise 有线输入（2026-12-08）

- 实机 USB 产品名为 `Space Pro Enterprise`，ADB 与 PICO CLI 1.0.0 均识别为 `swan / B3110`。固件 6.3.1，Android 16（API 36）。电脑为 Ubuntu 24.04 x86-64、ROS 2 Jazzy。
- 在头显安装仓库随附的 `XRoboToolkit-PICO-1.1.1.apk`，通过 ADB reverse 将头显 `127.0.0.1:63901` 接入电脑的 XRoboToolkit PC-Service。测试先使用原版 ROS 输入节点，独立订阅 `/vr/input` 与 `/vr/head_pose`。连续 40 秒收到 3,494 帧左右手均有效的输入（约 87 Hz）；头显及左右手位置均随实际移动变化。左右 follow、reset 都读到按下和松开，两侧 trigger、grip 都读到 0 和 1。
- USB 重新枚举时，ADB 序列号保持一致，端口映射消失。恢复映射、在头显重新连接后，ROS 收到连续输入。新工作区通过 `./start_vr.sh pico` 启动与 GUI 共用的会话及 RViz，显示双手跟踪、仿真已就绪。在该会话中移除测试端口映射，实测后台自动补回 `tcp:63901 → tcp:63901`，退出时清理该映射。全程使用隔离 ROS 域与 PC-Service 1.0.0.0，未启动 CAN 或真机控制器。
- 最终版本在虚拟显示器上实际打开统一 GUI，点击「连接并开启仿真」后显示「已就绪｜左：跟踪｜右：跟踪」，关闭窗口后采集节点、仿真核心及 RViz 均正常退出。13 个 ROS 包构建成功，环境自检 0 项失败。VR 核心、IK、PICO、Quest、GUI/会话脚本及随附 bringup 共 1,628 项测试通过，其中 Quest 对照测试使用固定版本的本地参考工程。
- 增加独立连接按钮后，在真实 USB 头显和 Tk 窗口中复测。序列号框自动显示 ADB 枚举出的 B3110 序列号；点击「连接头显」后，PC-Service 和 `63901` 隧道就绪、XRoboToolkit 在头显上运行，此时尚无 ROS 会话。随后点击仿真，ROS 复用同一连接并启动 `pico_input`。停止并断开后，本次建立的服务与端口映射均已释放。
- 旧 APK 的 `openVSTCamera` 在这台固件上报告 `libpxr_xrsdk_native` 加载失败。本次验收覆盖头显和手柄遥操输入；透视相机、全身追踪器及上游 `XRoboToolkit_Swan1.0.apk` 需分别验证。[Swan 专用采集示例](https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/tag/SwanV1.0) · [企业版 API](https://business.picoxr.com/cn/doc/SpaceProE-EnterpriseAPI-Intro)

### 17:45 真机会话与 KDL 跟随误差

2026-12-08 17:45 的会话使用 Space Pro Enterprise 和 MoveIt/KDL。日志记录的代码状态为 `500aba7` 加 20 项已跟踪文件修改。当时尚未提交本地适配基线 `0daeb00`。本机原始记录为 `log-vr/launcher/20261208-174505-3861651.log`，同名 YAML 保存了当次会话参数。

- **真机与 RViz。** 会话使用 `can0`、`can1` 并加载标定文件。RViz（PID 3862438）以 `/vr/preview_joint_states` 的实测关节角显示机器人。17:46:06 真机进入 REMOTE，随后两臂均有跟随与回零记录。17:47:50 整个会话停止，先切换到 DAMP，再向 ROS 进程发送 SIGINT，RViz 正常退出。进程在 START 后继续运行约 104 秒。日志未记录当时的桌面窗口状态或停止请求来源。另一次 17:43 的仿真在 RViz 初始化时收到停止信号，产生 SIGABRT，对应不同的进程（PID 3855641）。
- **恢复窗口。** 后续版本为统一控制台加入「显示 RViz」，并在会话日志中记录停止来源。在独立 X11 桌面和 ROS 域中启动控制台与仿真，用第二个 RViz 窗口遮挡本次会话的窗口，再将本次窗口最小化。两次点击按钮均恢复了原进程并将其置前。单独关闭该 RViz 后，按钮变为不可用，仿真会话和第二个 RViz 仍在运行。测试未启动头显采集或 CAN。
- **普通跟随。** 仅统计 X/A 跟随期间的 `VR_DIAGNOSTICS`（日志第 165–188 行），排除 Y/B 回零。左臂 325 次、右臂 634 次求解全部接受，两侧 `limited` 均为 0。以滤波后的手柄目标对比命令关节的正运动学（FK），最大的平移和姿态误差分别为左臂 **11.81 mm、10.24°**，右臂 **5.45 mm、7.54°**。
- **执行跟踪。** 对同一批窗口，用编码器关节角的 FK 对比命令关节的 FK，最大偏差为左臂 **45.61 mm、17.89°**，右臂 **87.25 mm、28.17°**。以上各项分别取窗口极值，可能发生在不同时刻。日志只保留每个窗口的汇总和末次样本，无法分离反馈时延、载荷和标定的影响。绝对末端精度还需独立测量实际工具位置。
- **新版来源。** 四个远端分支中，`feat/vr-lite-ik-tested`（`3d8d775`）从 v0.5 引入 `Lite_IK_node@85563b3`，沿用当前 MoveIt 模型的 FK 和雅可比。该分支将仿真和真机的连续跟随默认切换为 `lite_differential`，增加跟随时的自碰撞检查，并单独调整仿真限速。v0.1、v0.5 和 `refactor/abc-policy-source` 的跟随仍使用 KDL。[ROS 分支提交](https://github.com/TeamLite-DeepCybo/lite_ros2_teleop_VR/commit/3d8d775bb7eb97879fd0094ed6f54934b050f9ac) · [求解器源码](https://github.com/TeamLite-DeepCybo/Lite_IK_node/tree/85563b39d2a68cb967402a60d2f08a0af5df4946/include/lite_ik_node)
- **同目标离线对照。** 独立编译新分支的 IK 包，268 项 IK 测试通过。取上述日志 25 个普通跟随窗口末样本（左 10、右 15），逐个固定目标，两个后端使用同一初值、模型和会话限速，以 50 Hz 推进 1 秒。从编码器关节角起步，剩余位置误差的第 95 百分位为 KDL 2.78 mm、Lite 1.04 mm，剩余姿态误差为 KDL 3.38°、Lite 5.33°。从旧后端当帧结束时的命令角起步，两项分别为 KDL 2.77 mm、3.39°，Lite 3.06 mm、3.60°。这些数值衡量固定目标的数值收敛，样本和初值都影响结果。整段动态轨迹及新后端的真机表现仍待验证。本机复算脚本和逐样本结果保存在 `log-vr/launcher/20261208-174505-ik-compare/`。

以下为 2026-10-19 在 ROS 2 Jazzy / Python 3.12 上按 `bar_teleop/` + `dependencies/` 布局执行的历史验证。

## RViz 机器人上的实时跟随目标 TF

- RViz 只显示 `vr_preview/follow/left_hand`、`vr_preview/follow/right_hand` 和机器人固定的 `vr_preview/head_camera_link`，保留机器人模型，其他关节轴隐藏。默认从头部摄像头一侧观察，便于看清坐标轴。
- 双手 TF 直接取本轮控制器的 `desired_pose`，与实际遥操共用 X/A 原点、比例、相对旋转及滤波，无额外显示偏移。父帧默认 `vr_preview/world_root`，只发布到隔离预览话题，不改变公共 tracking TF 或控制算法。
- 21 项新增测试通过，覆盖 PICO/Quest 的原生 KDL 目标对齐、比例/旋转/滤波、每轮更新时间、重新按键、松开/停用/失效/回零、求解异常及完成后的源/反馈超时；真实 DDS + tf2Buffer 验证目标树连通且不发布到公共 `/tf`。
- 遥操、IK、设备、脚本和随附 bringup 的 1624 项完整回归通过，无跳过，耗时 34.49 秒。13 包构建成功（5.10 秒），环境自检 0 项失败；修改文件 F/E9、新增文件 E/F/W 检查通过。既有诊断测试的模拟节点已补齐新增 TF 字段。
- 在独立虚拟屏幕及隔离 ROS 域实际启动统一仿真 launch，持续输入合成 `VRState`。已查看建原点、前移跟随、松键三阶段截图：双手目标轴从机器人末端建立并随目标更新，松键后消失；头部轴始终固定在机器人头部。未连接头显、CAN 或真机。

日志：`/tmp/bar_follow_tf_build.log`、`/tmp/bar_follow_tf_full_tests.log`、`/tmp/bar_follow_tf_check.log`、`/tmp/bar_follow_visual_launch.log`。
本机截图：`/tmp/bar_follow_tf_origin.png`、`/tmp/bar_follow_tf_move.png`、`/tmp/bar_follow_tf_stop.png`。显示语义统一见 [INTERFACE.md](bar_teleop/bar_teleop_vr/INTERFACE.md#tf2)。

## Quest 水平控制参考修复

- Quest 默认改为 `head_reference_mode=latched`，统一 launch 对应 `quest_head_reference_mode`。每侧按键锁存水平头参考，从同帧头显与手柄恢复 tracking 位姿，消除头显俯仰对前后/升降的混合和头动产生的假手柄运动。显式 `dynamic` 保留旧参考语义。
- 真实 APK 文本格式 → packet buffer → 新参考转换 → VRState → 原生 MoveIt/KDL 遥操引擎的离线回放：从下垂姿态前移 5 cm，旧参考在头低 30°/60°时收肘约 46°/59°；新参考肘小于 5°，头部静止或转动、平移时的整段关节指令与正视基准一致。此为合成输入回归，未操作真实机器人。
- 覆盖同帧时间/序列/epoch 校验、左右独立按键、缺失头显/手柄、缺失按钮不可冒充松键、源中断、重复/倒序时间水位，以及有效松键后恢复。独立审查的两个恢复边界反例已修复并纳入测试。
- 实际 Quest ROS 节点使用模拟 reader 在本机 DDS 验证默认固定参考与显式旧模式；头显话题和 TF2 保留原始 tracking 数据，不使用手柄控制冻结帧。
- 每秒诊断新增 `latest_sample`，正常跟随也记录指令/实测关节、目标、手柄位姿及按键原点；`last_limited` 保留原语义。
- 1603 项完整回归测试通过，无跳过，耗时 34.36 秒；使用独立 `ROS_DOMAIN_ID=184`、localhost-only，未连接 ADB、CAN 或机器人。13 包构建成功，耗时 21.8 秒；环境自检 0 项失败，已安装 launch 默认参数与新模块导入检查通过。
- 修改目录 F/E9 静态检查、本地文档链接/锚点和示例语法检查通过。APK、标定、电机参数与消息字段未修改；`VRState.msg` 仅补充注释。真机效果仍需用户重启会话后验收。

本次日志：`/tmp/quest_frame_full_tests.log`、`/tmp/quest_frame_build.log`、`/tmp/quest_frame_check.log`、`/tmp/quest_frame_launch_args.log`。接口统一见 [INTERFACE.md](bar_teleop/bar_teleop_vr/INTERFACE.md)。

## 文档统一验证

- PICO、Quest、手柄、头显、TF2 和 ROS 接入约定统一收录在唯一的 [INTERFACE.md](bar_teleop/bar_teleop_vr/INTERFACE.md)，其余 README 保留安装、操作和开发说明，并引用该接口文档。
- 已检查本地链接、章节锚点，以及 Bash、Python、YAML 示例语法；未执行文档中的真机操作示例。
- 本次未修改运行代码或 APK；`VRState.msg` 仅修正注释，字段、类型和顺序保持不变。本次未重跑功能回归，最近一次功能验证见下方 TF2 记录。

## TF2 增量验证

- PICO / Quest 采集节点默认广播动态 `/tf`，包含 `head`、`left_hand`、`right_hand`。父帧与头显消息 `head_header.frame_id` 一致；子帧前缀默认由 namespace 和设备名组成，可通过 `tf_frame_prefix` 覆盖，通过 `publish_tf=false` 关闭广播。
- PICO TF 使用独立采集的原始 tracking 手柄位姿，避免混用左右臂冻结参考系；头显和每只手独立去重、计时和失效。Quest 仅使用同一日志行的有效头显与手柄相乘得到 tracking 位姿，缺少头显时保留原手柄控制话题，但不伪造 tracking TF。
- 两端实际节点均以模拟输入完成本机 DDS + `tf2_ros.Buffer/TransformListener` 查询验证：头显与手柄父帧一致、非平凡旋转组合正确、Quest 头显到手柄的查询恢复原相对位姿、缓存/过期不重发或重盖时间戳、PICO 单侧更新不刷新其他侧。
- 1552 项完整回归测试通过，无跳过，耗时 41.21 秒；覆盖 IK、VR 核心、两设备、脚本和随附 bringup。使用独立本机 DDS 域及 localhost-only；无真实设备输入。
- 13 个 ROS 包构建成功，耗时 5.06 秒；环境自检 0 项失败，确认 TF2 Python 接口与本地广播模块可导入；统一 launch 参数检查通过。
- 98 个遥操 Python 文件 AST 解析通过；本次相关目录 F/E9 静态检查通过。Quest APK 继续使用已经构建的 `1.1-head-pose`，本次未改 Android 代码。

接口约定与查询示例统一见 [INTERFACE.md](bar_teleop/bar_teleop_vr/INTERFACE.md)。未进行真实头显或机器人验证。

本次日志：`/tmp/bar_tf_build.log`、`/tmp/bar_tf_check.log`、`/tmp/bar_tf_full_tests.log`、`/tmp/bar_tf_static.log`。以下保留前次功能与独立拆包的验证记录。

## 头显坐标接口增量验证

- PICO、Quest 均在 `VRState` 中提供 `head_header`、`head_pose`、`head_valid`，并通过 `vr/head_pose` 发布独立 `geometry_msgs/PoseStamped`。新增参数可从统一 launch 传递。
- 13 个包重新构建成功，最终构建耗时 22.4 秒；`./start_vr.sh --check` 为 0 项失败，确认加载本目录新生成的头显消息字段及最终 Quest APK。
- 1539 项测试通过，无跳过，耗时 41.92 秒。范围包括 IK、VR 核心、PICO、Quest、会话/GUI/标定脚本，以及随附 bringup 测试。测试使用独立 `ROS_DOMAIN_ID=181` 和 localhost-only；跨进程 DDS 在获得自动审核允许后运行，避免沙箱网络限制导致通信超时。
- 两端实际 ROS 输入节点与订阅者完成消息序列化和收发验证，输入为假 SDK / 合成 Quest 日志，不启动 ADB。验证头显坐标轴转换、独立 header、有效性、缓存不重发、超时拒绝、无手柄时头显输出，以及旧 Quest 数据兼容。
- PICO 仅头显更新时不重发手柄缓存；Quest 仅含 `h:` 的日志可发布双手无效的 `VRState`。两者都不会借头显更新恢复旧的有效手柄输入。
- Quest 新 APK 已从随附源码真实编译，版本 `1.1-head-pose` / code 2，arm64-v8a；APK v2/v3 签名、ZIP 对齐通过，与旧版签名证书相同，可覆盖安装。发送端要求头显位置和姿态的 TRACKED / VALID 四个状态位全部成立。
- 新版 APK SHA256：`c5b431ba5186b6c7332d0bcb454d46b365a85ee0cd8935ff186cd3ce7680097e`。分发 APK 与构建元数据匹配；GUI 会检查已安装 Quest 版本，旧版或无法识别的版本进入固定哈希校验后的覆盖更新流程。安装成功、已是新版、安装失败分支均使用模拟 ADB 验证。
- 96 个遥操 Python 文件 AST 解析通过；本次相关目录 F/E9 静态检查及 shell 语法检查通过。

没有在真实头显安装或运行新版 APK，未连接 CAN 或机器人。设备追踪、重新居中和现场坐标标定仍需实机验收。接口约定见 [INTERFACE.md](bar_teleop/bar_teleop_vr/INTERFACE.md)，现场步骤见 [VR 操作手册](bar_teleop/bar_teleop_vr/README.md)。

本次日志：`/tmp/bar_headset_build_final.log`、`/tmp/bar_headset_check_final.log`、`/tmp/bar_headset_full_tests_localdds.log`、`/tmp/bar_headset_static.log`。以下为独立拆包时的既有验证记录。

## 整个目录独立运行

- 在 `env -i` 清洁环境中，仅加载系统 `/opt/ros/jazzy`，执行 `./build_vr.sh`。13 个包全部构建成功，首次耗时 44.4 秒；最终版本增量构建 4.98 秒，退出码 0。
- 构建脚本仅加载选定的系统/conda ROS 基础环境，避免把其他工程的 overlay 记录为 underlay。
- `./start_vr.sh --check`：0 项失败。13 个 ROS 包来自本目录 `install-vr/`，Python 设备依赖来自本目录 `.venv-vr/`，未引用原 `lite_ros2/install*`。
- 使用隔离 ROS_DOMAIN_ID=178、localhost-only，实际启动 `mode:=simulation start_device:=false rviz:=false start_ik_service:=true`。启动 vr_teleop、robot_state_publisher 和 IK 节点，收到 5 帧预览 JointState，每帧 16 个有限关节角。
- `vr_teleop/enable(false)` 与 `reset_simulation` 服务调用成功，IK/FK 服务可发现；所有测试进程正常退出。最初沙箱限制本机 DDS socket，获得自动审核允许后使用相同隔离配置通过验证。
- GUI 默认硬件配置、两款固定 SHA-256 APK 均定位到新 `dependencies/`；真机插件库、注册文件和 launch 资源完整。
- `real.launch.py --show-args` 中默认标定目录为本交付根的 `lite_config/`，不再使用旧 `src/bar_ros2` 路径。
- 对构建/安装结果检查，未发现原工作区的绝对路径。

当前机器已保留本目录的虚拟环境和构建产物，可直接执行 `./start_vr.sh`。发布压缩包排除这些本机产物，收件人重新安装/编译。

## 仅取遥操组件接入另一工作区

在 `/tmp/bar_teleop_integration.YlbQPC/src/` 仅复制：

- `bar_teleop/`
- `dependencies/bar_msgs` → `src/bar_msgs/`
- `dependencies/lite_urdf` → `src/lite_urdf/`

再次在干净环境中仅加载系统 ROS，以系统 Python 独立构建，7 包全部成功，耗时 23.3 秒。标准 `ros2 launch bar_teleop_vr vr.launch.py --show-args`、模型查找、xacro 展开、IK 和碰撞原生模块导入均成功。7 包的索引全指向该临时工作区；其余 6 个硬件依赖包在该环境中不存在，未依赖本交付目录的 install。

因此同事已有兼容接口与模型时，可只取 `bar_teleop/`；尚未提供时，从 `dependencies/` 补齐接口和模型即可构建遥操部分。

## 回归验证

- 603 项遥操相关测试通过，无跳过，包括会话/GUI/profile/标定工具、模型定位、IK、仿真及真实 bringup 配置契约。新增 dependencies 已参与契约测试，不再因缺少硬件栈而跳过。
- 随附 bringup 的 91 项既有 launch 测试通过；15 项标定路径分支检查通过。
- 92 个遥操 Python 文件 AST 解析通过；F/E9 静态检查通过。根脚本与修改后的硬件 shell 入口通过 Bash 语法检查。
- 构建使用 `BUILD_TESTING=OFF`，回归测试单独执行；没有宣称全量 `colcon test` 或全量风格检查通过。

没有连接头显、CAN 或真机，未执行机器人动作。上述结果验证软件可独立启动及集成，不替代现场头显和真机验收。系统依赖安装脚本未在全新系统上重新执行，本机验证复用已安装系统软件；Python 设备依赖在本目录独立安装，PICO 扩展重新编译。

## 日志与复现入口

本机日志：`/tmp/bar_standalone_build_final.log`、`/tmp/bar_standalone_check_final.log`、`/tmp/bar_standalone_sim_check_escalated.log`、`/tmp/bar_standalone_sim_launch.log`、`/tmp/bar_standalone_paths_check.log`。迁移构建日志在上述临时工作区 `log/`。这些临时路径不属于运行依赖。

```bash
# 在交付目录；系统依赖已安装
./build_vr.sh
./start_vr.sh --check
source bar_teleop/bar_teleop_vr/scripts/env.sh
# 无头显、无硬件的软件启动检查
ros2 launch bar_teleop_vr vr.launch.py \
  mode:=simulation start_device:=false rviz:=false start_ik_service:=true
```

退出最后一条命令使用 Ctrl+C。文件来源与交付校验值见 `SOURCE_MANIFEST.json`。
