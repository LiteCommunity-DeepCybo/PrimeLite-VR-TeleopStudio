# VR 网页控制台与本机 HTTP 接口

本页描述 Prime Lite VR TeleopStudio v2.2.0 的网页控制台（`./start_vr.sh web`）和它暴露的本机
HTTP API。安装与操作见 [操作手册](README.md)，ROS 2 接口见 [ROS 接口契约](INTERFACE.md)，
团队迁移与目录结构见 [交付说明](../../README.md)。

<a id="why"></a>

## 1. 为什么有网页版

- 网页控制台是默认入口（直接运行 `./start_vr.sh`）；运行 `./start_vr.sh gui` 打开 Tk 控制台。网页版是同一个控制台的第二个前端：
  两个前端背后都是同一套会话状态机，网页只是把状态渲染成 JSON 再交给浏览器。
- 标定与电机扫描按参考数采端对齐：两种标定方式（上下极限全行程扫描 / 自然下垂姿态快速标定）都
  一次完成 16 轴，扫描结果按每路 CAN 结构化返回。网页、Tk 与 HTTP 快照使用同一套方式、阶段和
  结果字段，见第 5.1、5.2 节。
- 状态机只有一份。`scripts/vr_web_console.py` 的 `WebConsole` 重放 `vr_gui.py` 里 Tk 控制台的
  交互语义（头显连接与保活、会话 worker、标定提示、能力位、参数档、CAN），按钮文案、提示语和
  能力位直接取自 `vr_gui.py` 的常量，两个前端对同一请求给出相同的中文拒绝原因。
- 配置只有一份。两个控制台都读写 `lite_config/vr_gui.json`（参数档）和
  `lite_config/` 下的标定、CAN 绑定文件，窗口/页面里的选择不另存。
- 会话只有一份实现。网页层复用遥操层的 `vr_session`、`vr_robot_tools`、`vr_can`、`vr_profile`，
  不复制 ROS 逻辑，也不另开一套设备连接。
- 目的之一是**多项目调用**：数采端、脚本或其他本机程序不必操作浏览器，直接按本页的 HTTP API
  读写同一会话；网页只是这个 API 的第一个客户端。

同一时间只应运行一个控制台（Tk 或网页）。会话、PICO PC-Service 和头显端点在同一台机器上互斥，
第二个控制台会在启动会话或连接头显时收到中文锁定提示（见第 7 节）。

<a id="start"></a>

## 2. 启动

在项目根目录执行。与 Tk 版相同的安装与自检：首次运行自动安装系统依赖、准备专用 Python 环境、
编译工作区，并做与图形入口一致的设备自检。

```bash
./start_vr.sh web                                # 默认端口 8766，自动打开浏览器
./start_vr.sh web --port 8766 --no-browser       # 指定端口，不自动开浏览器
```

- 服务只监听 `127.0.0.1`，浏览器地址形如 `http://127.0.0.1:8766/`。
- `--port` 默认 `8766`；端口被占用时进程以退出码 2 结束，并提示改用 `--port <下一个端口>`。
- `--no-browser` 只跳过自动打开浏览器，服务照常运行。
- 启动后终端打印页面地址和 token 文件位置。保留该终端；按 Ctrl+C 会停止当前会话、释放头显
  并退出，与关闭 Tk 窗口等价。
- 关闭浏览器页面或刷新页面不影响服务端会话；重新打开页面会丢弃旧游标，重新取一次完整快照
  （最近 50 条事件与日志末尾）。

<a id="auth"></a>

## 3. 鉴权与本机边界

- token 文件：`<项目根>/lite_config/web_token`。首次启动自动生成
  `secrets.token_urlsafe(32)`（约 43 个字符，末尾带换行），权限 `0600`；之后每次启动复用该文件。
- 所有 `/api/*` 请求必须带请求头 `X-VR-Console-Token: <token>`；也接受
  `Authorization: Bearer <token>`。缺失或错误统一返回
  `401 {"ok":false,"error":"未授权：缺少或错误的控制台 token"}`。
- 服务只接受本机 Host：`127.0.0.1:<端口>`、`localhost:<端口>`、`[::1]:<端口>`，其他 Host 返回
  `403 {"ok":false,"error":"只允许本机访问"}`。
- 页面不把 token 放进 URL：服务器返回 `index.html` 时把占位 `__VR_TOKEN__` 替换为
  `<meta name="vr-console-token">`，页面读取后放进请求头。
- token 文件等价于机器人控制权限，只允许 `0600`。**不要把 token 写进仓库、日志、截图或工单**；
  需要轮换时停服务、替换或删除该文件，再重启控制台（运行中的服务只使用启动时读到的值）。
- 静态页面和 `/manual` 不需要 token（本就只有本机能访问）；`/api/manual` 与其他 `/api/*` 一样需要 token。

<a id="routes"></a>

## 4. 路由表

通用约定：

- 请求与响应均为 UTF-8 JSON，`Content-Type: application/json; charset=utf-8`。
- 写操作一律 `POST` + JSON 对象。空请求体视为 `{}`；正文不是 JSON、不是对象或超过 1 MiB 返回 400。
- 成功响应统一 `{"ok":true, ...}`；可预期失败为 `{"ok":false,"error":"中文原因"}`。
- 状态码：`200` 成功；`400` 请求格式、字段校验或未知接口（POST）；`401` 未授权；
  `403` Host 非本机；`404` GET 未知接口或静态资源；`409` 忙或当前状态不允许；
  `500` 服务端异常；`503` 控制台正在关闭（仅 POST）。
- 注意 `GET /api/<未知>` 返回 404，而 `POST /api/<未知>` 返回 400 未知接口。
- 会话类 POST 只表示“已受理并启动后台线程”：选项/文件校验失败会在 POST 时直接 400，
  环境自检和 ROS 启动失败则随后出现在 `session.status`、`session.active` 和日志里，
  `200` 不代表机器人已就绪。

### 4.1 GET

| 路由 | 说明 |
|---|---|
| `/api/constants` | 页面加载时取一次的型号、模式、连接、参数分组/字段、标定方式/阶段/提示与文案常量 |
| `/api/status?events_after=<int>&log_after=<int>` | 完整状态快照 + 事件与日志增量，两个游标均可省略 |
| `/api/health` | 轻量探活：`{ok,active,task,motion_ready,mode,status}`，供其他项目轮询 |
| `/api/manual` | 操作手册文本（`text/plain`，内容为 [操作手册](README.md)），需 token；页面“操作手册 ↗”读取它并在新标签打开 |
| `/manual`、`/manual/` | 同一份手册文本，**不需要 token**，可在本机浏览器直接访问（页面本身走 `/api/manual`） |
| `/`、`/index.html` | 控制台页面，返回时注入 token meta |
| `/favicon.ico` | 204 空响应 |
| `/assets/<文件名>` | 页面图片（`assets/deepcybo.png`、`assets/prime-lite.png`、`assets/navigation.png`），按扩展名返回 |
| `/<页面同目录文件>` | `scripts/vr_web_ui/` 下的静态文件，如 `style.css`、`console.css`、`app.js`；拒绝路径穿越 |

静态资源与 `/manual` 均带 `Cache-Control: no-store`，刷新即生效。`GET /api/constants` 响应：

```json
{"product":{"brand":"小卓Prime Lite","role":"具身智能教育机器人操作台",
            "name":"Prime Lite VR TeleopStudio 小卓VR遥操平台","version":"v2.2.0"},
 "models":[{"key":"pico4u","label":"PICO 4 Ultra","family":"pico"},
           {"key":"pico5","label":"PICO 5 Space Pro Enterprise","family":"pico"},
           {"key":"quest3","label":"Meta Quest 3","family":"quest"},
           {"key":"quest3s","label":"Meta Quest 3S","family":"quest"}],
 "modes":[{"key":"simulation","label":"RViz 仿真（不连接机器人）"},
          {"key":"hardware","label":"真机遥操（ROS）"}],
 "connections":[{"key":"usb","label":"有线 · USB"},{"key":"wifi","label":"Wi-Fi"}],
 "robot_modes":[{"key":"arms_grippers","label":"双臂与夹爪"},{"key":"arms","label":"仅双臂"}],
 "ik_backends":[{"key":"lite_differential","label":"Lite 微分 IK"},
                {"key":"moveit","label":"MoveIt / KDL"}],
 "calibration_methods":[{"key":"range","method":"full","label":"上下极限全行程扫描",
                         "note":"…","default":true},
                        {"key":"ii_pose","method":"quick","label":"自然下垂姿态快速标定",
                         "note":"…","default":false}],
 "calibration_stages":[{"stage":"prepare","label":"确认机身","step":1},
                       {"stage":"connect","label":"连接标定驱动","step":2},
                       {"stage":"sample","label":"标定采样","step":3},
                       {"stage":"save","label":"校验并保存","step":4},
                       {"stage":"done","label":"本机标定完成","step":5}],
 "calibration_prompt_choices":{"pose_ready":[{"id":"capture","label":"确认零位并采集","value":""}],
                               "sampling":[{"id":"capture","label":"已完成全部扫程，保存标定","value":""}],
                               "gripper_sampling":[{"id":"capture","label":"夹爪已合到全闭端，采集","value":""}],
                               "menu":[{"id":"1","label":"保存全部","value":"1"},{"id":"2","label":"仅存机械臂","value":"2"},
                                       {"id":"3","label":"仅存夹爪","value":"3"},{"id":"4","label":"指定 CAN ID","value":"4"},
                                       {"id":"r","label":"重新采集","value":"r"},{"id":"cancel","label":"放弃标定","value":""}],
                               "can_ids":[]},
 "gripper_mode_notes":{"reuse":"夹爪端点：沿用本机已通过校验的旧端点（本次不重新采爪）。",
                       "capture":"夹爪端点：本次同场采集两个夹爪闭合端，并按名义 330° 推算全开端。",
                       "mixed":"夹爪端点：部分沿用旧端点，其余本次采集闭合端。"},
 "groups":[{"name":"仿真响应","caption":"仅影响 RViz 仿真，独立于真机参数。",
            "keys":["simulation_max_joint_speed","…"]}],
 "fields":[{"key":"position_scale","label":"手柄位置倍率","default":1.4,
            "minimum":0.1,"maximum":3.0,"unit":"倍","group":"通用与夹爪"}],
 "hints":{"hands":"左 X / 右 A 按住跟随，松开保持。…"},
 "prompts":{"pose_ready":"…","waiting":"…","gripper_sampling":"…",
            "sampling":"…","menu":"…","can_ids":"…"}}
```

- 另有 `parameter_fields` 字段，与 `fields` 是内容相同的数组（41 项）；`groups` 的 `keys` 为分组内参数键。
- `hints` 目前只有 `hands`；其余设备提示是动态文本，取自 `/api/status.options.device_hint`。
- `calibration_methods`：`key` 是参数档和命令行沿用的内部键（`range`/`ii_pose`），`method` 是
  `POST /api/calibration/start` 使用的 `full`/`quick`，`default:true` 标出默认的上下极限全行程扫描；
  `note` 与 `options.calibration_note` 同文。两种方式都一次完成 16 轴。
- `calibration_stages`：标定阶段的中文名与 1–5 步序，和 `calibration.progress.stage/step/total` 一一对应。
- `calibration_prompt_choices`：当前现场提示对应的按钮 `[{id,label,value}]`，`value` 即
  `POST /api/calibration/input` 的 `text`；`can_ids` 为空数组（该提示用输入框）。
- `gripper_mode_notes`：`calibration.gripper_mode`（`reuse`/`capture`/`mixed`）的中文说明。
- `prompts`：标定提示文本，键为 `pose_ready`、`waiting`、`gripper_sampling`、`sampling`、`menu`、`can_ids`。

`GET /api/health` 示例：

```json
{"ok":true,"active":false,"task":"","motion_ready":false,
 "mode":"simulation","status":"等待连接｜选择头显和运行模式，然后开启遥操。"}
```

### 4.2 POST

| 路由 | 请求体 | 成功响应 / 说明 |
|---|---|---|
| `/api/options` | options 子集，可带 `parameters` | `{"ok":true}`；校验并更新界面选项，会话进行中禁止（409） |
| `/api/headset/connect` | `{}` | `{"ok":true}`；后台线程连接头显，返回后 `headset.phase=connecting` |
| `/api/headset/disconnect` | `{"reason":"…"}`（可省） | `{"ok":bool}`；连接中即取消；当前没有头显时 `ok:false`（仍是 200） |
| `/api/devices/scan` | `{}` | 同步读取 ADB：`{"devices":[…],"error":"","note":"…","status":"…"}` |
| `/api/session/start` | `{}` | `{"ok":true}`；用当前 options 启动会话（仿真或真机检查），后台执行 |
| `/api/session/control` | `{"action":"start\|damp\|pause\|resume\|reset"}` | `{"ok":true}`；动作不在当前允许集合时 409 |
| `/api/session/stop` | `{"reason":"…"}`（可省） | `{"ok":true}`；在请求线程内立即发出停止，不排队；进程回收异步完成 |
| `/api/session/rviz` | `{}` | `{"ok":true}`；把本次 RViz 窗口置前，没有窗口时 409 |
| `/api/calibration/start` | `{"method":"full\|quick"}`（兼容旧的 `{"group":"all\|arms\|grippers"}`） | `{"ok":true}`；真机标定会话，一次完成 16 轴；仿真模式 400，会话中 409 |
| `/api/calibration/input` | `{"text":"…"}` | `{"ok":true}`；标定提示输入，`text` 取 `calibration.prompt_choices[].value`（确认类按钮传空串）；无标定或阶段不接受时 409 |
| `/api/can/ports` | `{}` | 同步刷新：`{"ports":[{name,serial}],"left":"can0","right":"can1","info":"…"}` |
| `/api/can/bind` | `{"left":"can0","right":"can1"}` | 记录左右适配器并写入本机 CAN 配置；缺一侧 400 |
| `/api/can/up` | `{}` | `{"ok":true}`；CAN 准备会话，后台执行 |
| `/api/motors/scan` | `{}` | `{"ok":true}`；电机扫描会话；仿真模式 400 |
| `/api/parameters/action` | `{"action":"save\|defaults\|simulation_defaults\|match_hardware"}` | 参数动作；`save` 写 `lite_config/vr_gui.json` |
| `/api/profile` | `{"action":"load\|export","path":"…"}` 或 `{"action":"save"}` | 参数档读取/另存/保存；`save` 与参数动作 `save` 等价 |
| `/api/files/pick` | `{"kind":"hardware\|calibration\|profile\|export"}` | 服务端弹原生文件对话框，见下 |

各命令的补充语义：

- `/api/options`：接受 `mode`、`connection`、`device`、`serial`、`robot_mode`、
  `hardware_config`、`calibration_file`、`rviz`、`ik_backend`、`calibration_method` 和
  `parameters`（参数名必须已存在）。`calibration_method` 仍用内部键 `range`/`ii_pose`
  （对应 `full`/`quick`）；启动接口可以直接传 `method`，两者会同步。未知键或非法取值 400。
  切换 `connection` 会清空序列号并重新扫描 ADB。会话进行中修改返回 409
  `会话进行中，不能修改选项`。
- `/api/headset/connect`：立即返回，连接过程与 1 秒保活都在后台；轮询 `headset.phase`
  （`connecting` → `ready`）与 `headset.status` 判断结果，失败信息在 `headset.error` 与日志中。
  再次调用 `connect` 或已有头显时 409；断开、取消都调 `/api/headset/disconnect`。
- `/api/devices/scan`：阻塞到 ADB 列表读完（秒级），返回与 `status.headset.devices`
  相同的 `label` 条目，并即时更新页面设备提示。
- `/api/session/start`：启动前会把当前选项和参数保存到 `lite_config/vr_gui.json`（与 Tk 版相同），
  然后起 worker；环境检查或 ROS 启动失败不会让该 POST 失败，需按第 5 节的
  `session.active`/`session.status` 判断。已有会话或工具运行时 409。
- `/api/session/control`：动作集合由服务端按模式、任务和是否就绪决定。仿真为
  `stop/pause/resume/reset`；真机为 `stop/damp`，运动就绪后再加 `start`；标定、CAN、
  电机扫描任务只允许 `stop`。请先看 `capabilities` 与 `session.actions`。
  真机首次接入是 `start`（五秒缓升），停止跟随是 `damp`。
- `/api/session/stop`：无论当前处于何种状态都返回 200；没有会话时是幂等的空操作。
  返回 `ok:true` 表示停止已发出，进程回收异步完成，继续轮询 `session.active`/`session.task`。
- `/api/calibration/start`：两种方式都一次完成左右双臂与双夹爪（含夹爪模式 16 轴）并自动保存。
  `method` 取 `full`（上下极限全行程扫描）或 `quick`（自然下垂姿态快速标定），省略时沿用
  `options.calibration_method` 保存的方式；也接受内部键 `range`/`ii_pose`，新客户端应使用
  `full`/`quick`。`method` 非法 400 `标定方式必须是 full 或 quick`；仿真模式 400
  `请先选择真机模式，再开始机器人标定。`；已有会话或工具时 409。
- `/api/calibration/start` 兼容旧的 `group`：`all` 与 `arms` 都归一化为一次 16 轴；`grippers`
  仍保留为仅夹爪的高级维护入口（只采夹爪闭合端，按名义 330° 推算全开，双臂零位保留，Web/Tk
  主界面没有这个按钮）。`group` 非法 400；仅双臂模式请求 `grippers` 400。
- `/api/calibration/start` 成功返回只表示已受理：标定过程通过 `calibration.progress`（阶段
  `prepare/connect/sample/save/done`，1–5）与 `calibration.prompt` 报告，现场提示的按钮/输入见
  `calibration.prompt_choices`；`prompt` 为 `menu` 时用 `POST /api/calibration/input`
  传 `1/2/3/4/r`（高级维护入口才有保存菜单）。取消用 `POST /api/session/stop`，
  随后 `calibration.cancel_requested=true`，任务结束时 `calibration.status` 为 `interrupted`。
  保存前逐轴核对 ID/方向/行程和两路 CAN 适配器串号，结果见 `calibration.result`。
- `/api/motors/scan`：向两路 CAN 的 ID 1–32 查询设备 ID，不使能电机；扫描结果结构见第 5.1 节。
- `/api/can/bind`：记录左右适配器、更新本机 CAN 配置和参数档，随后自动刷新端口列表。
- `/api/parameters/action`：`defaults` 恢复程序默认值，`simulation_defaults` 只把
  `simulation_*` 参数恢复默认，`match_hardware` 把仿真速度/平滑值同步到真机跟随；
  未保存前只影响页面内存中的值。
- `/api/files/pick`：同步阻塞到操作员在服务端桌面选完文件；取消时返回
  `{"ok":true,"path":null,"cancelled":true}`，选中时服务端已自动把路径写入对应选项或参数档。
  服务器没有可用图形桌面时返回 500 中文原因（zenity 或 Tk 对话框都不可用）。
- `/api/profile`：`load` 导入参数档，`export` 另存参数档，`save` 保存到
  `lite_config/vr_gui.json`；缺路径或未知动作 400。

请求示例：

```bash
TOKEN=$(cat lite_config/web_token)
BASE=http://127.0.0.1:8766
curl -s -H "X-VR-Console-Token: $TOKEN" -H 'Content-Type: application/json' \
     -d '{"mode":"simulation","device":"pico5","connection":"usb"}' "$BASE/api/options"
curl -s -H "X-VR-Console-Token: $TOKEN" -H 'Content-Type: application/json' \
     -d '{}' "$BASE/api/session/start"
curl -s -H "X-VR-Console-Token: $TOKEN" -H 'Content-Type: application/json' \
     -d '{"reason":"数采端停止"}' "$BASE/api/session/stop"
curl -s -H "X-VR-Console-Token: $TOKEN" -H 'Content-Type: application/json' \
     -d '{"action":"pause"}' "$BASE/api/session/control"
```

<a id="status"></a>

## 5. `/api/status` 字段与游标

`GET /api/status` 返回 `{"ok":true,...}`，主要字段示例：

```json
{"ok":true,
 "options":{"mode":"simulation","connection":"usb","device":"pico5",
            "device_label":"PICO 5 Space Pro Enterprise","serial":"",
            "serial_display":"PB3A10MGL8160221B","robot_mode":"arms_grippers",
            "hardware_config":"/abs/lite_hardware.yaml",
            "calibration_file":"/abs/calibration.yaml","rviz":true,
            "ik_backend":"lite_differential","calibration_method":"range",
            "calibration_note":"…","mode_note":"仿真无需 START。…","device_hint":"PICO：…"},
 "headset":{"phase":"","status":"头显尚未连接","serial":"",
            "serial_display":"PB3A10MGL8160221B","transport":"usb","note":"…",
            "error":"","connected":false,"button_label":"连接头显","devices":[]},
 "session":{"task":"","active":false,"stopping":false,"motion_ready":false,
            "motion_blocked":false,"mode":"simulation","status":"等待连接｜…",
            "stage":"","prompt":"closed","rviz_pid":null,"error":"","actions":[],
            "start_label":"连接并开启仿真",
            "viewer":{"number":"02","title":"开启 RViz 仿真"}},
 "calibration":{"group":"all","method":"full","method_key":"range",
                "method_label":"上下极限全行程扫描","prompt":"closed",
                "prompt_text":"未在标定","prompt_choices":[],
                "controls":{"pose_ready":false,"sampling":false,
                            "gripper_sampling":false,"menu":false,"can_ids":false,
                            "input":false,"start":false},
                "labels":{"start":"开始标定",
                          "start_label":"开始标定（上下极限全行程扫描）",
                          "pose_ready":"确认零位并采集",
                          "sampling":"已完成全部扫程，保存标定",
                          "gripper_sampling":"夹爪已合闭，采集"},
                "note":"…","status":"idle","progress":null,"gripper_mode":null,
                "grippers":[],"cancel_requested":false,"result":null},
 "scan":{"report_state":"none","run":null,"report_url":null,"time":null,
         "hardware_ok":null,"attempted":false,"expected_total":16,
         "confirmed_total":null,"binding_ready":false,
         "binding_message":"尚未记录左右两个 CAN 适配器串号；请先记录端口绑定。",
         "calibration_ok":null,"calibration_message":null,"error":"","buses":[]},
 "can":{"ports":[],"left":"","right":"","info":"读取本机的 CAN 接口与 USB 串号…"},
 "parameters":{"values":{"position_scale":"1.4","…":"…"}},
 "capabilities":{"headset_connect":true,"headset_disconnect":false,
                 "scan_devices":true,"start_session":true,"can_up":false,
                 "scan_motors":false,"calibrate":false,"calibrate_arms":false,
                 "stop":false,"damp":false,
                 "start":false,"pause":false,"resume":false,"reset":false,
                 "show_rviz":false,"save_parameters":true,
                 "edit_parameters":true,"edit_options":true,
                 "calibration_controls":{"pose_ready":false,"sampling":false,
                                         "gripper_sampling":false,"menu":false,
                                         "can_ids":false,"input":false,
                                         "start":false}},
 "events":[{"seq":1,"time":"13:45:59","text":"已读取本机参数"}],
 "log":{"chunk":"已读取参数：…\n","offset":87},
 "cursor":{"events":1,"log":87}}
```

字段与语义如下。页面与集成方都只读该快照，不自行推断。

| 字段 | 内容 |
|---|---|
| `options` | 当前界面选项：`mode`、`connection`、`device`、`device_label`、`serial`（手动指定）、`serial_display`（界面显示，自动识别的 ADB 序列号会写入）、`robot_mode`、`hardware_config`、`calibration_file`、`rviz`、`ik_backend`、`calibration_method`、`calibration_note`、`mode_note`、`device_hint` |
| `headset` | `phase`（空/`connecting`/`ready`/`disconnecting`）、`status`、`serial`（已连接序列号）、`serial_display`（与 `options.serial_display` 同值）、`transport`（当前连接方式）、`note`、`error`、`connected`、`button_label`（连接头显/取消连接/断开头显/正在断开）、`devices[]`（`serial/model/kind/product/state/model_key/transport/label`） |
| `session` | `task`（空/`teleop`/`calibration`/`can`/`scan`）、`active`、`stopping`、`motion_ready`、`motion_blocked`、`mode`（本次任务启动时的模式）、`status`、`stage`、`prompt`、`rviz_pid`、`error`、`actions[]`（当前允许动作，升序）、`start_label`（启动按钮文案）、`viewer{number,title}` |
| `calibration` | `group`、`method`、`method_key`、`method_label`、`prompt`、`prompt_text`、`prompt_choices[]`、`controls`（与 `capabilities.calibration_controls` 同源）、`labels`、`note`、`status`、`progress`、`gripper_mode`、`grippers[]`、`cancel_requested`、`result`；详见第 5.2 节 |
| `scan` | 电机扫描结果：`report_state`、`run`、`report_url`（恒 `null`）、`time`、`hardware_ok`、`attempted`、`expected_total`、`confirmed_total`、`binding_ready`、`binding_message`、`calibration_ok`、`calibration_message`、`error`、`buses[]`；详见第 5.1 节 |
| `can` | `ports[{name,serial}]`、`left`、`right`、`info` |
| `parameters` | `values`：41 项参数的字符串值 |
| `capabilities` | 按钮/命令可用性，唯一来源，见下表 |
| `events[]` | 事件流增量，元素为 `{seq,time,text}`；`seq` 单调递增 |
| `log` | `chunk`：本次新增的控制台文本；`offset`：当前日志总长度 |
| `cursor` | `{"events":<最新 seq>,"log":<当前总长>}`，回填下一轮请求 |

### 5.1 `scan`：电机扫描结果

`POST /api/motors/scan` 只向两路 CAN 的 ID 1–32 查询设备 ID，不使能电机。任务结束后
`/api/status.scan` 保留最近一次结果；扫描摘要行同时写入 `events[]` 与 `log`，`scan` 段本身不返回
`summary`。页面与集成方都从 `buses[]` 读结构化结果。

| 字段 | 内容 |
|---|---|
| `report_state` | `none`/`running`/`incomplete`/`stale`/`ready`，见下表 |
| `run` | 本次扫描 ID，如 `scan-20261209-160000-abcd`；未扫描为 `null` |
| `report_url` | **恒为 `null`**：本产品没有参考数采端的 HTML 硬件报告页，页面降级为“查看本次扫描日志 ↗”（指向全局日志） |
| `time` | 扫描完成时间 `YYYY-MM-DDTHH:MM:SS+0800`；尚无结果为 `null`，未登记任何 CAN 路即失败时为空串 |
| `hardware_ok` | 已登记的 CAN 路全部通过为 `true`；尚无结果为 `null` |
| `attempted` | 本次是否至少尝试过一路；未扫描为 `false` |
| `expected_total` | 本次结果中已登记 CAN 路的预期电机数之和（通常 16 或 14；某路在登记前失败时可能只有 8/7）；尚无结果或为 0 时按机器人模式回退 16/14 |
| `confirmed_total` | 已登记各路的 `found ∩ expected` 合计；尚无结果为 `null` |
| `binding_ready` | 左右 USB 串号是否仍绑定在硬件配置记录的总线上，见下 |
| `binding_message` | `binding_ready=false` 时的中文原因；为 `true` 时空串 |
| `calibration_ok` / `calibration_message` | 最近一次标定结果的 `ok` 与 `message`；还没有标定结果为 `null` |
| `error` | 扫描整体错误文本；正常为空串 |
| `buses[]` | 每路 CAN 的结果，字段见下表 |

`report_state` 与页面文案：

| `report_state` | 含义 / 页面文案 |
|---|---|
| `none` | 尚未运行电机扫描。 |
| `running` | 正在检查两路 CAN 和 {N} 个电机，完成后将在此显示本次结果。 |
| `incomplete` | 本次检查未生成完整结果。可在全局日志查看退出原因，再运行检查。（`buses` 为空、有 `error` 或某路 `scan_state=error`） |
| `stale` | CAN 绑定或标定已更新，请重新运行检查。（硬件配置、`lite_config/can_ports.yaml` 或标定文件在扫描后被修改） |
| `ready` | 有结构化结果，且所有已登记的 CAN 路都不是 `error`、结果未过期。正常结束时应是完整两路；取消或中断后可能只剩已扫过的路，集成方应核对 `buses` 数量与 `expected_total`。`ready` 不等于全部通过，还要看 `hardware_ok` 与每路 `ok` |

`buses[]` 每条：

| 字段 | 内容 |
|---|---|
| `name` / `bus` | CAN 接口名，如 `can0` |
| `side` / `role` | `left`/`right`；`左臂`/`右臂` |
| `serial` | 该路适配器 USB 串号；未登记为空串 |
| `method` | 识别方式，当前固定为 `查询电机型号和 ID` |
| `expected` | 预期 CAN ID 升序：左臂 11–18、右臂 21–28（仅双臂模式各少一个夹爪 ID） |
| `found` | 实际发现的 ID 升序；扫描出错时为空 |
| `missing` | 预期但未发现，升序；未扫描或出错时为 `null`（页面显示“未核实”） |
| `extra` | 发现但不在预期，升序；未扫描或出错时为 `null`（页面显示“未核实”） |
| `scan_state` | `unscanned`/`complete`/`error` |
| `ok` | 该路完整且 ID 全部命中为 `true`；出错为 `false` |
| `scan_error` | `scan_state=error` 时的原因，如扫描未完整执行、收发错误 |

`scan_state` 与状态徽标/文案：

| 状态 | 页面显示 |
|---|---|
| `unscanned` | 未扫描 |
| `complete` 且 `ok=true` | 通过（绿） |
| `complete` 且 `ok=false` | ID 不匹配（橙），缺失/多余列表标红 |
| `error` | 扫描出错（橙），并显示 `scan_error` 全文 |

每路卡片行文案：`预期 ID`、`已发现`、`缺失`、`多余`；空列表显示“无”，`null` 显示
“未核实”/“未登记”，出错时“已发现”显示“未收到有效 ID”。汇总行形如
`12/09 16:00:00 · 预期电机回包 15 / 16 · 硬件通信待处理`。Tk 版显示同一结果的紧凑汇总与每路一行，
如“预期回包 15 / 16 · 硬件通信待处理”“左臂 can0 8/8 · 通过”“右臂 can1 7/8 · ID 不匹配（缺失 28）”。

`binding_ready` 的判定：硬件配置 `buses` 中的 `left_can_serial`、`right_can_serial`
均已记录且互不相同，并各自解析到记录的 `can_interface_left`/`can_interface_right`。
为 `false` 时 `binding_message` 会说明是未记录串号、串号现在对应 0 个或多个接口，还是接口名变了。
该字段按当前硬件配置独立计算（未扫描也会返回，随硬件配置文件或机器人模式变化刷新）。网页版在
`binding_ready=false` 时禁用 CAN UP 并把 `binding_message` 显示在 CAN 提示里；Tk 版不阻止操作，
`CAN UP`/扫描失败会在日志给出原因。**能力位本身不包含这项检查**，集成方应自行判断。

### 5.2 `calibration`：标定方式、进度与结果

本轮起标定只有两种方式，都一次完成左右双臂与双夹爪（含夹爪模式 16 轴）并自动保存，
不再有独立的夹爪标定按钮：

| 方式 | `method` | 内部键 `method_key` | 做什么 |
|---|---|---|---|
| 上下极限全行程扫描（默认） | `full` | `range` | 逐关节手动扫到两端机械限位（至少理论行程 95%），左右夹爪从微张轻合至闭合端 |
| 自然下垂姿态快速标定 | `quick` | `ii_pose` | 空载双臂自然下垂、双肘伸直、肩腕对齐中立标记，稳定采 1 秒；夹爪优先复用已通过 ID/方向/行程校验的旧端点，否则同场只采闭合端并按名义 330° 推算全开 |

没有保存过参数档时默认为 `full`（内部键 `range`）；已有参数档会恢复操作员上次保存的方式。
`method` 在启动成功后同步为本次使用的方式，`options.calibration_method` 同步为对应内部键。

| 字段 | 内容 |
|---|---|
| `group` | `all`（主流程）或 `grippers`（仅夹爪的高级维护入口）；`arms` 启动时归一化为 `all` |
| `method` / `method_key` / `method_label` | 标准化方式 `full`/`quick`、内部键 `range`/`ii_pose`、中文方式名 |
| `prompt` | `closed`/`pose_ready`/`gripper_sampling`/`sampling`/`menu`/`can_ids`/`waiting` |
| `prompt_text` | 当前提示全文；未开始标定为“未在标定”，标定结束但尚未开始下一任务时为“等待标定提示” |
| `prompt_choices[]` | 当前提示的现场按钮 `{id,label,value}`，`value` 即 `/api/calibration/input` 的 `text`；非标定中为空数组，`can_ids` 提示用输入框 |
| `controls` | 与 `capabilities.calibration_controls` 同源：`pose_ready`/`sampling`/`gripper_sampling`/`menu`/`can_ids`/`input`/`start` |
| `labels` | `start`（开始标定）、`start_label`（含方式名）、`pose_ready`、`sampling`、`gripper_sampling` |
| `note` | 当前方式的说明，与 `options.calibration_note` 同文 |
| `status` | `idle`/`running`/`succeeded`/`failed`/`interrupted` |
| `progress` | `null` 或 `{stage,label,detail,step,total,stage_elapsed_s}` |
| `gripper_mode` / `grippers[]` | 夹爪端点来源；见下 |
| `cancel_requested` | 是否已请求取消本次标定（调用 `/api/session/stop` 后为 `true`，下一次任务开始时复位） |
| `result` | `null` 或 `{ok,message,axis[],gripper_mode,grippers}` |

`status` 与页面文案：

| `status` | 页面显示 |
|---|---|
| `idle` | 待命 |
| `running` | 正在运行；有现场提示时“等待现场操作”，已请求取消时“正在取消” |
| `succeeded` | 已完成 |
| `failed` | 未完成 |
| `interrupted` | 已中断 |

`progress` 的阶段（`step/total` 固定 1–5）：

| `stage` | `label` | `step` |
|---|---|---|
| `prepare` | 确认机身 | 1 |
| `connect` | 连接标定驱动 | 2 |
| `sample` | 标定采样 | 3 |
| `save` | 校验并保存 | 4 |
| `done` | 本机标定完成 | 5 |

`progress.detail` 是当前阶段的操作说明（如“完整标定需要逐轴轻扫两端…”）；
`stage_elapsed_s` 是当前阶段事件到达后的秒数（控制台本地计时，1 位小数）。标定开始前
`progress` 为 `null`，之后保留最近一条阶段。

`gripper_mode` 只在 `quick` 时描述夹爪端点来源，`full` 时为 `null`：
`reuse`＝两个夹爪都沿用旧端点，`capture`＝本次采闭合端并按 330° 推算全开，
`mixed`＝部分沿用、部分采集。`grippers[]` 每项为 `{name,source}`，`source` 为
`reused`/`captured`；对应中文说明见 `/api/constants.gripper_mode_notes`。

`result.axis[]` 每项 `{name,id,direction,kind,state,detail}`：`kind` 为 `arm`/`gripper`；
`state` 取值 `ok`（通过）、`failed`（校验失败）、`missing`（缺少标定数据）、`preserved`
（本次未重采，原文件数据有效）、`preserved-missing`（未重采且文件没有）、
`preserved-invalid`（未重采且原数据未通过校验）。主流程一次选全部 16 轴时通常只有
`ok`/`failed`；保留态出现在仅保存部分轴的高级维护入口结果中。保存前会逐轴核对
ID/方向/行程（夹爪闭合到全开为 325°–335°）以及两路 CAN 适配器串号，任一项失败即不写文件，
原因在 `result.axis[].detail`；成功写入前会备份原标定文件。

### 5.3 游标语义

- `events_after` 省略：返回最近 50 条事件并给出最新 `cursor.events`；给出时只返回
  `seq > events_after` 的事件，服务端最多缓冲 200 条，落后太多会丢失中间事件，以返回的
  `cursor.events` 为准继续跟随。
- `log_after` 省略：返回末尾约 20000 字符，`cursor.log` 为当前总长；给出时返回
  `text[log_after:]`。日志总长超过 200000 字符时只保留最近约 100000 字符；此时若 `log_after` 早于保留起点，
  服务端返回当前全部缓冲（页面据此重同步）。
- 两个游标都必须是整数，否则 400（如 `events_after 必须是整数`）。
- 页面以约 300 ms 的周期轮询（标签页隐藏时放慢），命令后立即拉一次；集成方可按同样方式长时间跟随。
  页面刷新或断线重连会丢弃旧游标，重新取一次完整快照（最近 50 条事件与日志末尾）。

### 5.4 `capabilities` 是按钮可用性的唯一来源

服务端按 `available_actions()` 与 Tk 版 `_refresh_controls` 的语义计算，页面和集成方都不得
自行推断。集成方最常用的是 `start_session`、`stop` 与 `calibration_controls`：

| 能力位 | 为 true 时可执行 |
|---|---|
| `headset_connect` | `POST /api/headset/connect` |
| `headset_disconnect` | `POST /api/headset/disconnect`（连接中为“取消连接”） |
| `scan_devices` | `POST /api/devices/scan` |
| `start_session` | `POST /api/session/start`（唯一启动位，文案看 `session.start_label`） |
| `stop` | `POST /api/session/stop`（会话进行中，或仍有头显占用时也可释放） |
| `damp` / `start` / `pause` / `resume` / `reset` | `POST /api/session/control` 的对应动作 |
| `show_rviz` | `POST /api/session/rviz` |
| `can_up` | `POST /api/can/up` |
| `scan_motors` | `POST /api/motors/scan` |
| `calibrate` | `POST /api/calibration/start`：`{"method":"full"}` 或 `{"method":"quick"}`，两种方式都一次完成 16 轴；旧字段 `calibrate_arms` 保留为同值别名 |
| `calibration_controls` | `pose_ready/sampling/gripper_sampling/menu/can_ids/input` 对应 `POST /api/calibration/input` 的可用时机；`start` 是标定启动位（与 `calibrate` 同义），不再有 `start_arm/start_gripper` |
| `save_parameters` | `POST /api/parameters/action {"action":"save"}` 或 `POST /api/profile {"action":"save"}` |
| `edit_parameters` / `edit_options` | 参数值/选项可编辑（页面据此禁用输入；改选项走 `/api/options`） |

本轮变更（2026-12-09）：新增 `calibrate` 与 `calibration_controls.start`；`calibrate_arms`
仍在（旧客户端兼容）、`calibrate_grippers` 已删除。`binding_ready` 不属于能力位——页面在
`scan.binding_ready=false` 时另行禁用 CAN UP，集成方需要自己检查该字段。

能力位是页面按钮状态；服务端收到请求后仍按自己的规则再次校验，因此即使能力位为 true，
并发或状态变化也可能返回 409，调用方必须处理 `ok:false`。

<a id="call"></a>

## 6. 其他项目调用本机 API

### 6.1 curl

```bash
ROOT=/path/to/lite-teleop-vr-pico5
TOKEN=$(cat "$ROOT/lite_config/web_token")
BASE=http://127.0.0.1:8766

curl -s -H "X-VR-Console-Token: $TOKEN" "$BASE/api/health"
curl -s -H "X-VR-Console-Token: $TOKEN" "$BASE/api/status?events_after=0&log_after=0"
curl -s -H "X-VR-Console-Token: $TOKEN" -H 'Content-Type: application/json' \
     -d '{}' "$BASE/api/session/start"
# 真机：扫描电机、按方式启动标定（method 取 constants.calibration_methods[].method）
curl -s -H "X-VR-Console-Token: $TOKEN" -H 'Content-Type: application/json' \
     -d '{}' "$BASE/api/motors/scan"
curl -s -H "X-VR-Console-Token: $TOKEN" -H 'Content-Type: application/json' \
     -d '{"method":"full"}' "$BASE/api/calibration/start"
curl -s -H "X-VR-Console-Token: $TOKEN" -H 'Content-Type: application/json' \
     -d '{"reason":"数采端取消标定"}' "$BASE/api/session/stop"
curl -s -H "X-VR-Console-Token: $TOKEN" -H 'Content-Type: application/json' \
     -d '{"reason":"数采端收工"}' "$BASE/api/session/stop"
```

只需把 `TOKEN` 和 `BASE` 换成本机实际值；不要把打印出来的 token 粘贴回仓库或日志。

### 6.2 Python（标准库 urllib）

```python
"""从数采端驱动本机 VR 网页控制台：探活、按能力位启动、等待就绪、停止。"""
import json
import time
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

ROOT = Path('/path/to/lite-teleop-vr-pico5')
BASE = 'http://127.0.0.1:8766'
TOKEN = (ROOT / 'lite_config/web_token').read_text('utf-8').strip()


def call(method, path, body=None):
    data = None if body is None else json.dumps(body).encode('utf-8')
    request = Request(BASE + path, data=data, method=method,
                      headers={'X-VR-Console-Token': TOKEN,
                               'Content-Type': 'application/json'})
    try:
        with urlopen(request, timeout=5) as response:
            return json.load(response)
    except HTTPError as exc:
        raise RuntimeError(f'{method} {path} 失败：HTTP {exc.code} '
                           f'{exc.read().decode("utf-8", "replace")}') from exc
    except URLError as exc:
        raise RuntimeError(f'网页控制台不可达：{exc.reason}') from exc


def main():
    health = call('GET', '/api/health')
    if not health.get('ok'):
        raise SystemExit('控制台未就绪')
    if health['active']:
        raise SystemExit(f'控制台已有任务：{health["task"]}')

    status = call('GET', '/api/status')
    if not status['capabilities']['start_session']:
        raise SystemExit('当前状态不允许启动会话')

    # 会话结束状态下先设置选项；模式、头显、参数都在这里改
    call('POST', '/api/options', {'mode': 'simulation', 'device': 'pico5',
                                  'connection': 'usb'})
    call('POST', '/api/session/start', {})
    try:
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            session = call('GET', '/api/status')['session']
            if session['active'] and (session['mode'] == 'simulation'
                                      or session['motion_ready']):
                break
            if not session['active'] and session['task']:
                raise SystemExit('启动失败：' + session['status'])
            time.sleep(0.5)
        else:
            raise SystemExit('启动超时')
        # 真机就绪后：call('POST', '/api/session/control',
        #                   {'action': 'start'})；停止跟随用 'damp'
        # 仿真：'pause'/'resume'/'reset'；这里换成实际的数采或检查流程
        time.sleep(1)
    finally:
        # 任何退出路径都停止，stop 幂等且立即生效
        call('POST', '/api/session/stop', {'reason': '数采端停止'})


if __name__ == '__main__':
    main()
```

### 6.3 读取扫描结果与启动标定

扫描和标定没有单独的查询接口，都读同一个 `/api/status` 快照（字段见第 5.1、5.2 节）。

```python
import time  # 与第 6.2 节的 call() 一起使用


def wait_scan(call, timeout=60.0):
    """等一次电机扫描结束并返回结构化结果。"""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        scan = call('GET', '/api/status')['scan']
        if scan['report_state'] == 'ready':
            return scan
        if scan['report_state'] == 'incomplete':
            raise RuntimeError('扫描未通过：' + (scan['error'] or '见全局日志'))
        time.sleep(0.5)
    raise RuntimeError('等待电机扫描超时')


def start_calibration(call, method='full'):
    """method 用 constants.calibration_methods[].method：full 或 quick。"""
    status = call('GET', '/api/status')
    if not status['capabilities']['calibrate']:
        raise SystemExit('当前状态不允许启动标定')
    call('POST', '/api/calibration/start', {'method': method})
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        calibration = call('GET', '/api/status')['calibration']
        if calibration['status'] != 'idle':
            return calibration
        time.sleep(0.2)
    raise SystemExit('标定未受理')
```

运行时按如下规则处理 `calibration`：

1. 启动后轮询 `calibration.status` 与 `progress`，用 `progress.step/total` 显示
   `prepare → connect → sample → save → done`（1–5）；`progress.detail` 是当前操作说明。
2. `prompt` 变为 `pose_ready`/`gripper_sampling`/`sampling`/`menu`/`can_ids` 且不在 `waiting`
   时，必须由现场操作员确认：从 `prompt_choices` 取按钮，把它的 `value` 作为
   `POST /api/calibration/input {"text":…}` 发出；`can_ids` 用输入框文本。`waiting` 阶段不接受输入。
3. 结束看 `status`：`succeeded`（且 `result.ok=true`）为保存成功；`failed` 看
   `result.message` 与 `result.axis[]` 中非 `ok`/`preserved` 的行；`interrupted` 表示取消了本次
   标定，已保存的旧结果不变。
4. 取消一律 `POST /api/session/stop`，等 `session.active` 变 `false`，此时
   `calibration.cancel_requested=true`、`status=interrupted`。

判断 CAN 绑定（`scan.binding_ready`）：

```python
scan = call('GET', '/api/status')['scan']
if not scan['binding_ready']:
    raise SystemExit('CAN 端口绑定未就绪：' + scan['binding_message'])
# true 表示左右 USB 串号仍各自解析到硬件配置记录的总线
```

`binding_ready=false` 时 `binding_message` 会说明是未记录串号、串号对应多个/零个接口，还是
接口名变了；先让操作员在「文件与配置」重新记录端口。页面在此时禁用 CAN UP；`capabilities`
不含这项检查，所以集成方必须自己判断。`scan.report_state=ready` 只表示有结构化结果且没有扫描
错误，取消后可能只剩一路，仍要检查 `buses` 数量、`hardware_ok` 与每路 `ok`；`scan.report_url`
恒为 `null`（没有 HTML 硬件报告），摘要读 `buses[]` 与 `log`。

### 6.4 数采端接入建议

1. 先 `GET /api/health` 探活，再用 `GET /api/status` 读取完整状态；两者都只读、无副作用。
2. 只在 `session.active` 为 false 且 `capabilities.start_session` 为 true 时 `POST /api/session/start`；
   不要在会话进行中重复启动或改选项（会得到 409）。
3. `start` 返回 200 只代表已受理。之后轮询 `session.active`、`session.task`、`session.status`、
   `session.stage` 与 `motion_ready` 判断是否真正就绪；失败原因在 `session.status` 和 `session.error`。
4. 真机用 `POST /api/session/control {"action":"start"}`（需 `capabilities.start`）接入，
   `{"action":"damp"}` 停止跟随；仿真用 `pause/resume/reset`。
5. 停止一律用 `POST /api/session/stop`。它立即生效且幂等，适合放在数采端的 `finally`/退出钩子；
   停止后继续轮询 `session.active` 变 false 再释放自己的资源。
6. 长时间跟随时把上一轮的 `cursor.events`、`cursor.log` 作为 `events_after`、`log_after` 带上，
   只取增量，避免每轮都拉日志尾巴。
7. 不要把 token 写进仓库、日志或异常信息；只在同一台机器的 `127.0.0.1` 上调用。本服务没有远程
   访问、WebSocket、视频流或多用户接口。
8. 真机扫描前先检查 `scan.binding_ready`（`false` 时按 `binding_message` 重新记录端口）。电机扫描
   只查询 ID 1–32，不使能电机；扫描与标定都只能在真机模式发起（仿真 400）。
9. 启动标定按方式传 `{"method":"full"}` 或 `{"method":"quick"}`：两种方式都一次完成 16 轴并自动
   保存，不要分别“标臂/标爪”；旧 `group=grippers` 只是仅夹爪的高级维护入口。
10. 标定阶段出现现场提示时不要自动确认：`prompt_choices[].value` 由操作员决定，`waiting` 阶段不
    接受输入；保存前逐轴核对 ID/方向/行程与 CAN 串号，失败原因在 `result.axis[].detail`。

<a id="limits"></a>

## 7. 限制与已知边界

- **仅本机**：只监听 `127.0.0.1`，没有远程访问方案；鉴权就是本机 token 文件。
- **单实例会话**：同一 `lite_config`（同一项目目录）同一时间只应运行一个控制台。并发时由会话锁
  拦截——ROS 域会话锁、PICO PC-Service 锁和无线 ADB 端点锁都在 `/tmp` 下（如
  `lite-vr-<uid>-<ROS_DOMAIN_ID>.lock`），第二个控制台会在启动会话或连接头显时收到
  “本 ROS 域已有一键连接会话；请先在原窗口停止。”等中文提示。
- **刷新/断页不中断**：状态在服务进程内，刷新页面、关闭标签、切换页面都不影响正在运行的会话，
  机器人继续按后台状态机运行；停止只由 `/api/session/stop`（或页面停止按钮）负责。
  只有在启动终端按 Ctrl+C（SIGINT/SIGTERM）才会停止会话并退出服务。
- **没有的功能**：无 WebSocket 推送（页面靠 HTTP 轮询）、无视频流、无远程访问、无多用户与权限分级。
- **无 HTML 硬件报告**：`scan.report_url` 恒为 `null`。参考数采端的完整硬件报告页没有移植；
  页面在扫描过或有结果后显示「查看本次扫描日志 ↗」跳到全局日志，集成方直接读 `scan.buses` 与 `log`。
- **标定/扫描需要真机与现场操作**：两者都要求真机模式（仿真 400）；扫描只查询 ID、不使能电机；
  标定通过 ROS 零力矩栈采样，必须由操作员现场完成姿态/扫程确认，HTTP API 只负责编排与显示。
- **事件流有上限**：事件最多缓冲 200 条，日志缓冲超过 200000 字符时裁剪；长时间不轮询后
  只能拿到最近的增量，必要时以游标 0 重新同步。
- **能力位是建议**：真实校验在服务端，集成方必须同时处理 200 与 409/400/503 和 `ok:false`。

<a id="tk"></a>

## 8. 与 Tk 版的关系

- 同一状态机：`WebConsole` 与 `TeleopGui` 调用相同的会话、标定、CAN、参数档函数，文案与能力位
  取自同一份常量；两端不会对同一请求给出相反结果。
- 同一配置文件：参数档 `lite_config/vr_gui.json`、标定 YAML、CAN 绑定文件共用；
  任一端保存后，另一端重启/重新读取才能看到。
- 同一停止语义：网页服务 Ctrl+C 与关闭 Tk 窗口都执行“停止会话 → 释放头显 → 回收 worker”。
- 同一标定/扫描视图：两种标定方式、`prepare/connect/sample/save/done` 阶段、进度、夹爪端点说明与
  扫描结果徽标来自同一套常量（`vr_gui.py`/`vr_robot_tools.py`），网页与 Tk 显示相同的文字与结果；
  差异只在布局——Tk 在最小 600×400 窗口（100% 缩放）收起扫描结果面板，摘要只进控制台日志与事件，
  800×480 起显示紧凑汇总，较大窗口显示完整卡片内容。
- 差异只在渲染：网页版一个进程内同时提供 HTTP 服务和控制台状态机；Tk 版用 Tk 事件循环。
- 页面里的“操作手册 ↗”读取 `/api/manual` 并在新标签打开（内容为 [操作手册](README.md)，
  也可直接访问 `/manual`）；ROS 侧接口见 [ROS 接口契约](INTERFACE.md)。
