"use strict";

/* =========================================================================
 * Prime Lite VR TeleopStudio — local web console
 * Talks to vr_web_server.py. Every button state comes from capabilities/
 * calibration.controls; the page never guesses availability.
 * ========================================================================= */

const $ = id => document.getElementById(id);
const make = (tag, cls, text) => {
  const el = document.createElement(tag);
  if (cls) el.className = cls;
  if (text !== undefined) el.textContent = text;
  return el;
};
const META_TOKEN = document.querySelector('meta[name="vr-console-token"]');
const TOKEN = META_TOKEN ? META_TOKEN.content.trim() : "";

const PAGES = ["device", "params", "files", "logs"];
const PAGE_TITLES = {device: "设备接入", params: "运行参数", files: "文件与配置", logs: "全局日志"};
const MODE_LABELS = {simulation: "仿真模式", hardware: "真机模式"};
const TASK_LABELS = {teleop: "遥操会话", calibration: "机器人标定", can: "CAN 准备", scan: "电机扫描"};
const DEFAULT_STATUS = "等待连接｜选择头显和运行模式，然后开启遥操。";
const SIMULATION_NOTE = "仿真无需 START。松开手柄控制键约 0.3 秒后即可跟随虚拟机器人。";
const HARDWARE_NOTE = ("启动检查会使能电机并进入零力矩。扶稳双臂，先核对 RViz 与实物姿态，"
  + "再松开手柄按键并点 START。停止跟随后进入阻尼，双臂可能缓慢下垂。");
/* Calibration method texts and progress labels mirror the Prime Lite v1.3.0
   reference station (course/web_jobs.py, index.html step 04). */
const CAL_METHODS = {
  full: {label: "上下极限全行程扫描", note: "逐轴轻扫两端，记录关节行程和夹爪端点。"},
  quick: {label: "自然下垂姿态快速标定", note: "双臂自然下垂，双肘伸直，核对肩腕中立标记后保持静止。"},
};
const CAL_STATUS_LABELS = {
  idle: "待命", running: "正在运行", succeeded: "已完成",
  failed: "未完成", interrupted: "已中断",
};
const CAL_STAGE_LABELS = {
  prepare: "确认机身", connect: "连接原厂驱动", sample: "标定采样",
  save: "校验并保存", done: "本机标定完成",
};
const CAL_GRIPPER_NOTES = {
  reuse: "本次沿用该机已验证的两爪端点。",
  capture: "本次采两个夹爪的闭合端，请轻合到机械全闭端。",
  mixed: "本次沿用该机已验证的两爪端点。\n本次采两个夹爪的闭合端，请轻合到机械全闭端。",
};
/* Fallback choices for the prompt ids the console has always used; the server
   sends prompt_choices in the reference [{id,label,value}] shape and wins. */
const CAL_FALLBACK_CHOICES = {
  calibrate_start: [
    {id: "start", label: "开始本机标定", value: ""},
    {id: "cancel", label: "取消标定"},
  ],
  pose_ready: [{id: "capture", label: "确认零位并采集", value: ""}],
  sampling: [{id: "capture", label: "已完成全部扫程，保存标定", value: ""}],
  gripper_sampling: [{id: "capture", label: "夹爪已合到全闭端，采集", value: ""}],
  calibrate_save: [{id: "capture", label: "已完成全部扫程，保存标定", value: ""}],
  calibrate_quick_capture: [
    {id: "capture", label: "姿态已就位，采样并保存", value: ""},
    {id: "cancel", label: "取消标定"},
  ],
  menu: [
    {id: "menu_all", label: "保存全部", value: "1"},
    {id: "menu_arms", label: "仅存机械臂", value: "2"},
    {id: "menu_grippers", label: "仅存夹爪", value: "3"},
    {id: "menu_can", label: "指定 CAN ID", value: "4"},
    {id: "menu_retry", label: "重新采集", value: "r"},
    {id: "cancel", label: "取消标定"},
  ],
};
const SCAN_STATE_TEXT = {
  running: "正在检查两路 CAN 和 {total} 个电机，完成后将在此显示本次结果。",
  stale: "CAN 绑定或标定已更新，请重新运行检查。",
  incomplete: "本次检查未生成完整结果。可在全局日志查看退出原因，再运行检查。",
  none: "尚未运行电机扫描。",
};
const FALLBACK_PROMPTS = {
  pose_ready: "双臂自然下垂，肘与手腕对齐原零位标记；点击“确认零位并保存”后稳定采集 1 秒，仅保存双臂。",
  waiting: "正在采集或处理，请保持姿态并等待；此阶段不接受输入。",
  gripper_sampling: "请手动完整闭合、张开夹爪，然后点击“停止并保存夹爪”；双臂零位保持原值。",
  sampling: "正在采样：逐关节手动扫过完整行程两端，完成后点击“停止采样”。",
  menu: "采样已冻结：选择保存范围，或重新采集。",
  can_ids: "请输入逗号分隔的 CAN ID；空白仅返回保存菜单，不写入文件。",
};
const FALLBACK_HANDS = "左 X / 右 A 按住跟随，松开保持。左 Y / 右 B 分侧回零。\nTrigger 开爪，Grip 合爪。";

/* Parameter metadata mirrors vr_profile.PARAMETER_FIELDS. The server also
   returns parameter_fields; this table only keeps the page useful if that
   response ever omits the metadata. */
const RAW_FIELDS = [
  ["position_scale", "手柄位置倍率", 1.0, 0.1, 3.0, "倍"],
  ["simulation_max_joint_speed", "仿真跟随最大关节速度", 3.1, 0.05, Math.PI, "rad/s"],
  ["simulation_filter_tau_s", "仿真目标平滑时间", 0.01, 0.005, 1.0, "s"],
  ["simulation_max_translation_speed", "仿真末端最大平移速度", 1.5, 0.05, 2.0, "m/s"],
  ["simulation_max_rotation_speed", "仿真末端最大旋转速度", 7.0, 0.1, 10.0, "rad/s"],
  ["simulation_max_return_joint_speed", "仿真回零最大关节速度", 3.0, 0.05, Math.PI, "rad/s"],
  ["simulation_return_acceleration", "仿真回零最大加速度", 4.0, 0.1, 10.0, "rad/s²"],
  ["simulation_return_duration_s", "仿真回零节奏（180° 行程）", 3.0, 1.0, 30.0, "s"],
  ["return_arrival_tolerance_rad", "回零分段到位容差", 0.13962634015954636, 0.005, 0.5, "rad"],
  ["return_final_tolerance_rad", "回零终点到位容差", 0.05235987755982988, 0.005, 0.5, "rad"],
  ["return_stall_timeout_s", "回零无进展放弃时间", 1.0, 0.2, 30.0, "s"],
  ["return_phase_timeout_s", "回零分段超时", 3.0, 0.5, 60.0, "s"],
  ["return_final_timeout_s", "回零终点超时", 5.0, 0.5, 60.0, "s"],
  ["ik_posture_weight", "自然肩肘姿态偏好", 0.1, 0.0, 1.0, "权重"],
  ["elbow_swivel_left", "左肘方向偏好", 0.0, -60.0, 60.0, "°"],
  ["elbow_swivel_right", "右肘方向偏好", 0.0, -60.0, 60.0, "°"],
  ["max_joint_speed", "真机跟随最大关节速度", 3.0, 0.05, Math.PI, "rad/s"],
  ["max_translation_speed", "真机末端最大平移速度", 1.0, 0.05, 2.0, "m/s"],
  ["max_rotation_speed", "真机末端最大旋转速度", 5.0, 0.1, 10.0, "rad/s"],
  ["max_gripper_speed", "夹爪最大开口速度", 0.03, 0.001, 0.1, "m/s"],
  ["return_duration_s", "真机回零节奏（180° 行程）", 5.0, 1.0, 30.0, "s"],
  ["max_return_joint_speed", "真机回零最大关节速度", 3.0, 0.05, Math.PI, "rad/s"],
  ["return_side_abduct_deg", "回零侧展角（0 关闭侧绕）", 80.0, 0.0, 90.0, "°"],
  ["filter_tau_s", "真机目标平滑时间", 0.01, 0.005, 1.0, "s"],
  ["publish_rate_hz", "ROS 输出频率", 50.0, 30.0, 200.0, "Hz"],
  ["arm_stiffness_shoulder_pitch", "肩俯仰刚度 kp", 90.0, 0.0, 200.0, "N·m/rad"],
  ["arm_damping_shoulder_pitch", "肩俯仰阻尼 kd", 5.0, 0.0, 20.0, "N·m·s/rad"],
  ["arm_stiffness_shoulder_roll", "肩侧摆刚度 kp", 70.0, 0.0, 200.0, "N·m/rad"],
  ["arm_damping_shoulder_roll", "肩侧摆阻尼 kd", 4.0, 0.0, 20.0, "N·m·s/rad"],
  ["arm_stiffness_shoulder_yaw", "肩偏航刚度 kp", 45.0, 0.0, 200.0, "N·m/rad"],
  ["arm_damping_shoulder_yaw", "肩偏航阻尼 kd", 3.0, 0.0, 20.0, "N·m·s/rad"],
  ["arm_stiffness_elbow_pitch", "肘俯仰刚度 kp", 70.0, 0.0, 200.0, "N·m/rad"],
  ["arm_damping_elbow_pitch", "肘俯仰阻尼 kd", 4.0, 0.0, 20.0, "N·m·s/rad"],
  ["arm_stiffness_wrist_yaw", "腕偏航刚度 kp", 35.0, 0.0, 200.0, "N·m/rad"],
  ["arm_damping_wrist_yaw", "腕偏航阻尼 kd", 2.0, 0.0, 20.0, "N·m·s/rad"],
  ["arm_stiffness_wrist_roll", "腕滚转刚度 kp", 35.0, 0.0, 200.0, "N·m/rad"],
  ["arm_damping_wrist_roll", "腕滚转阻尼 kd", 2.0, 0.0, 20.0, "N·m·s/rad"],
  ["arm_stiffness_wrist_pitch", "腕俯仰刚度 kp", 35.0, 0.0, 200.0, "N·m/rad"],
  ["arm_damping_wrist_pitch", "腕俯仰阻尼 kd", 2.0, 0.0, 20.0, "N·m·s/rad"],
  ["gripper_stiffness", "夹爪电机刚度（仅真机）", 20.0, 0.0, 100.0, "MIT kp"],
  ["gripper_damping", "夹爪电机阻尼（仅真机）", 2.0, 0.0, 10.0, "MIT kd"],
];

function parameterGroup(key) {
  if (key.includes("return")) return "分段回零";
  if (key.startsWith("simulation_")) return "仿真响应";
  if (key === "ik_posture_weight" || key.startsWith("elbow_swivel_")) return "姿态偏好";
  if (key.startsWith("arm_stiffness_") || key.startsWith("arm_damping_")) return "真机跟随";
  if (["max_joint_speed", "filter_tau_s", "max_translation_speed", "max_rotation_speed"].includes(key)) {
    return "真机跟随";
  }
  return "通用与夹爪";
}

const FALLBACK_FIELDS = RAW_FIELDS.map(([key, label, def, minimum, maximum, unit]) => ({
  key, label, default: def, minimum, maximum, unit, group: parameterGroup(key),
}));
const FALLBACK_GROUP_DEFS = [
  ["仿真响应", "仅影响 RViz 仿真，独立于真机参数。"],
  ["真机跟随", "真机速度、平滑和电机增益。"],
  ["姿态偏好", "调整肩肘自然姿态，不改变手柄按键。"],
  ["分段回零", "仿真与真机独立限速，回零节奏按行程缩放。"],
  ["通用与夹爪", "位置倍率、夹爪速度与 ROS 输出频率。"],
];
const FALLBACK_GROUPS = FALLBACK_GROUP_DEFS.map(([name, caption]) => ({
  name, caption,
  keys: FALLBACK_FIELDS.filter(field => field.group === name).map(field => field.key),
}));
const FALLBACK_CONSTANTS = {
  product: {
    brand: "小卓Prime Lite", role: "具身智能教育机器人操作台",
    name: "Prime Lite VR TeleopStudio 小卓VR遥操平台", version: "v2.2.0",
  },
  models: [
    {key: "pico4u", label: "PICO 4 Ultra", family: "pico"},
    {key: "pico5", label: "PICO 5 Space Pro Enterprise", family: "pico"},
    {key: "quest3", label: "Meta Quest 3", family: "quest"},
    {key: "quest3s", label: "Meta Quest 3S", family: "quest"},
  ],
  modes: [
    {key: "simulation", label: "RViz 仿真（不连接机器人）"},
    {key: "hardware", label: "真机遥操（ROS）"},
  ],
  connections: [{key: "usb", label: "有线 · USB"}, {key: "wifi", label: "Wi-Fi"}],
  robot_modes: [{key: "arms_grippers", label: "双臂与夹爪"}, {key: "arms", label: "仅双臂"}],
  ik_backends: [{key: "lite_differential", label: "Lite 微分 IK"}, {key: "moveit", label: "MoveIt / KDL"}],
  calibration_methods: [
    {key: "full", label: CAL_METHODS.full.label, note: CAL_METHODS.full.note},
    {key: "quick", label: CAL_METHODS.quick.label, note: CAL_METHODS.quick.note},
  ],
  groups: FALLBACK_GROUPS,
  fields: FALLBACK_FIELDS,
  hints: {hands: FALLBACK_HANDS},
  prompts: FALLBACK_PROMPTS,
};

/* --------------------------------------------------------------- helpers */
const g6 = value => {
  const number = Number(value);
  if (!Number.isFinite(number)) return String(value);
  return String(Number(number.toPrecision(6)));
};
const rangeText = field => {
  const unit = field.unit ? ` ${field.unit}` : "";
  return `范围 ${g6(field.minimum)} – ${g6(field.maximum)}${unit}`;
};
const errorText = error => {
  if (error instanceof TypeError) return "无法连接本机网页服务，请检查 ./start_vr.sh web 是否仍在运行。";
  if (error && typeof error.message === "string") return error.message;
  return String(error);
};
const localDate = value => {
  if (!value) return "";
  const date = new Date(value);
  if (!Number.isFinite(date.getTime())) return String(value);
  return date.toLocaleString("zh-CN", {
    month: "2-digit", day: "2-digit", hour: "2-digit",
    minute: "2-digit", second: "2-digit", hour12: false,
  });
};
const localLink = value => {
  if (typeof value !== "string" || !value.startsWith("/") || value.startsWith("//")) return null;
  try {
    const url = new URL(value, location.origin);
    return url.origin === location.origin ? url.href : null;
  } catch {
    return null;
  }
};
const lastLogLine = () => {
  const lines = String(state.logText || "").split("\n");
  for (let index = lines.length - 1; index >= 0; index -= 1) {
    const line = lines[index].trim();
    if (line) return line;
  }
  return "";
};
const numberOrNull = value => (typeof value === "number" && Number.isFinite(value) ? value : null);
const setText = (id, value) => {
  const el = $(id);
  if (el) el.textContent = value === undefined || value === null ? "" : String(value);
};
const setHidden = (id, hidden) => {
  const el = $(id);
  if (el) el.hidden = !!hidden;
};
const setInputValue = (el, value) => {
  if (!el) return;
  const text = value === undefined || value === null ? "" : String(value);
  if (document.activeElement !== el && el.value !== text) el.value = text;
};
const setCheck = (el, checked) => {
  if (!el) return;
  if (el.checked !== !!checked) el.checked = !!checked;
};
const setSelectValue = (el, value) => {
  if (!el) return;
  const text = value === undefined || value === null ? "" : String(value);
  if (document.activeElement === el) return;
  if (![...el.options].some(option => option.value === text)) return;
  if (el.value !== text) el.value = text;
};
const fillSelect = (el, items, placeholder) => {
  if (!el) return;
  const current = el.value;
  el.replaceChildren();
  if (placeholder !== undefined) {
    const option = make("option", "", placeholder);
    option.value = "";
    el.append(option);
  }
  for (const item of items) {
    const key = item.key !== undefined ? item.key : item;
    const label = item.label !== undefined ? item.label : key;
    const option = make("option", "", label);
    option.value = String(key);
    el.append(option);
  }
  if ([...el.options].some(option => option.value === current)) el.value = current;
};

/* ----------------------------------------------------------------- state */
const state = {
  constants: FALLBACK_CONSTANTS,
  fieldMap: new Map(FALLBACK_FIELDS.map(field => [field.key, field])),
  status: null,
  connected: false,
  busy: false,
  scanning: false,
  mode: "simulation",
  page: "device",
  events: [],
  logText: "",
  logEnd: null,
  cursorEvents: null,
  cursorLog: null,
  resync: true,
  failures: 0,
  pollTimer: null,
  polling: false,
  pollSeq: 0,
  pollQueued: false,
  paramsDirty: false,
  deviceSignature: "",
  portSignature: "",
  canLeft: "",
  canRight: "",
  serialPreview: "",
  constantsErrorShown: false,
  scanSeen: false,
  scanSignature: "",
  calSeen: false,
  calLast: null,
  calPhase: "",
  calMethod: "full",
  calMethodTouched: false,
  calWasActive: false,
  calWasRunning: false,
  calWasStopping: false,
  calPromptKey: "",
  calApiError: "",
};

/* ------------------------------------------------------------------- api */
function authHeaders() {
  const headers = {Accept: "application/json"};
  if (TOKEN) headers["X-VR-Console-Token"] = TOKEN;
  return headers;
}

async function api(path, body) {
  const options = {headers: authHeaders(), cache: "no-store"};
  if (body !== undefined) {
    options.method = "POST";
    options.headers["Content-Type"] = "application/json";
    options.body = JSON.stringify(body);
  }
  if (typeof AbortSignal !== "undefined" && AbortSignal.timeout) {
    options.signal = AbortSignal.timeout(30000);
  }
  const response = await fetch(path, options);
  let data;
  try {
    data = await response.json();
  } catch {
    throw new Error(`本机网页服务未返回有效数据（HTTP ${response.status}）`);
  }
  if (!response.ok || (data && data.ok === false)) {
    throw new Error((data && data.error) || `请求失败（HTTP ${response.status}）`);
  }
  return data;
}

function showNotice(text) {
  const box = $("notice");
  const span = $("notice-text");
  if (!box || !span) return;
  if (!text) {
    span.textContent = "";
    box.hidden = true;
    return;
  }
  span.textContent = text;
  box.hidden = false;
}
const clearNotice = () => showNotice("");

function setService(kind, caption) {
  const dot = $("service-dot");
  if (dot) dot.className = "status-dot" + (kind ? " " + kind : "");
  setText("service-caption", caption);
}

function showRemoteError(error) {
  const box = $("remote-error");
  if (box) {
    box.textContent = `${errorText(error)} 请确认 ./start_vr.sh web 仍在运行，`
      + "并以现场终端和实体机身状态为准。";
    box.hidden = false;
  }
  setService("fail", "本机服务已断开");
}
function hideRemoteError() {
  const box = $("remote-error");
  if (box) box.hidden = true;
  setService("ok", state.busy ? "正在执行操作…" : "本机服务已连接");
}

/* ------------------------------------------------------------- constants */
function toList(value) {
  if (Array.isArray(value)) return value;
  if (value && typeof value === "object") {
    return Object.entries(value).map(([key, item]) => (
      item && typeof item === "object" ? {key, ...item} : {key, label: String(item)}
    ));
  }
  return [];
}

function normalizeConstants(raw) {
  const data = (raw && raw.constants) || raw || {};
  const fallback = FALLBACK_CONSTANTS;
  const pick = (key, convert) => {
    const value = convert(data[key]);
    return value && value.length ? value : fallback[key];
  };
  let fields = toList(data.parameter_fields || data.fields || data.parameters);
  const byKey = new Map();
  for (const field of FALLBACK_FIELDS) byKey.set(field.key, {...field});
  for (const field of fields) {
    if (!field || !field.key) continue;
    const base = byKey.get(field.key) || {};
    byKey.set(field.key, {...base, ...field, key: field.key});
  }
  fields = [...byKey.values()];
  const fieldMap = new Map(fields.map(field => [field.key, field]));
  const sourceGroups = toList(data.groups);
  let groups;
  if (sourceGroups.length) {
    groups = sourceGroups
      .map(group => ({
        name: group.name || group.label || "",
        caption: group.caption || "",
        keys: Array.isArray(group.keys) ? group.keys.filter(key => fieldMap.has(key)) : [],
      }))
      .filter(group => group.name && group.keys.length);
  }
  if (!groups || !groups.length) {
    groups = FALLBACK_GROUPS.map(group => ({...group, keys: group.keys.filter(key => fieldMap.has(key))}));
  }
  return {
    product: {...fallback.product, ...(data.product || {})},
    models: pick("models", toList),
    modes: pick("modes", toList),
    connections: pick("connections", toList),
    robot_modes: pick("robot_modes", toList),
    ik_backends: pick("ik_backends", toList),
    calibration_methods: pick("calibration_methods", toList),
    groups,
    fields,
    hints: {...fallback.hints, ...(data.hints || {})},
    prompts: {...fallback.prompts, ...(data.prompts || {})},
  };
}

async function loadConstants(attempt = 0) {
  try {
    const data = await api("/api/constants");
    state.constants = normalizeConstants(data);
    state.fieldMap = new Map(state.constants.fields.map(field => [field.key, field]));
    applyConstants();
    if (state.constantsErrorShown) {
      state.constantsErrorShown = false;
      clearNotice();
    }
    if (state.status) renderParameterValues(state.status.parameters && state.status.parameters.values);
    return true;
  } catch (error) {
    if (!state.constantsErrorShown) {
      state.constantsErrorShown = true;
      showNotice(`无法读取本机网页服务常量，正在重试：${errorText(error)}`);
    }
    const delay = Math.min(8000, 500 * 2 ** Math.min(attempt, 4));
    window.setTimeout(() => loadConstants(attempt + 1), delay);
    return false;
  }
}

function applyConstants() {
  const product = state.constants.product;
  setText("brand-name", product.brand);
  setText("brand-role", product.role);
  const name = String(product.name || "");
  const split = name.match(/^(.*?)\s*([^\x00-\x7f].*)$/);
  if (split) {
    setText("studio-name", split[1]);
    setText("studio-role", split[2]);
  } else {
    setText("studio-name", name);
    setText("studio-role", "");
  }
  setText("product-version", product.version);
  fillSelect($("device-model"), state.constants.models.map(model => ({
    key: model.key, label: model.label,
  })));
  fillSelect($("device-connection"), state.constants.connections);
  fillSelect($("robot-mode"), state.constants.robot_modes);
  fillSelect($("ik-select"), state.constants.ik_backends);
  setText("mode-simulation", "RViz 仿真");
  setText("mode-hardware", "真机遥操");
  for (const key of ["simulation", "hardware"]) {
    const mode = state.constants.modes.find(item => item.key === key);
    const button = $(`mode-${key}`);
    if (button && mode) button.title = mode.label;
  }
  buildParameterGroups();
  renderParameterValues(state.status && state.status.parameters && state.status.parameters.values);
  const hints = state.constants.hints || {};
  if (!state.status) setText("device-hint", [hints.hands || hints.hand || ""].filter(Boolean).join("\n"));
  document.title = `${PAGE_TITLES[state.page]} · ${product.brand} ${product.role}`;
}

/* Calibration methods travel as full|quick in the new contract while the
   persisted option still uses the legacy ii_pose|range keys. */
function normalizeCalMethod(value) {
  if (value === "full" || value === "range") return "full";
  if (value === "quick" || value === "ii_pose") return "quick";
  return "";
}

function calScopeText(total) {
  const count = Number.isFinite(total) ? total : 16;
  return count > 14 ? `左右双臂 + 双夹爪（${count} 轴）` : `左右双臂（${count} 轴）`;
}

function calRangeText(total) {
  const count = Number.isFinite(total) ? total : 16;
  return count > 14 ? `左右双臂 + 双夹爪 · ${count} 轴` : `左右双臂 · ${count} 轴`;
}

function calNoteText(total) {
  const count = Number.isFinite(total) ? total : 16;
  return `一次完成 ${count} 轴：左右各 7 个臂关节${count > 14 ? " + 2 个夹爪" : ""}。`;
}

function deviceFamily(key) {
  const model = state.constants.models.find(item => item.key === key);
  if (model && model.family) return model.family;
  return String(key || "").startsWith("quest") ? "quest" : "pico";
}

function deviceHint(options) {
  const hints = state.constants.hints || {};
  const parts = [options && options.device_hint];
  const hands = hints.hands || hints.hand;
  if (hands) parts.push(hands);
  return parts.filter(Boolean).join("\n");
}

/* ------------------------------------------------------- parameter groups */
function buildParameterGroups() {
  const wrap = $("parameter-groups");
  if (!wrap) return;
  if (!state.constants.groups.length || !state.constants.fields.length) return;
  wrap.replaceChildren();
  for (const group of state.constants.groups) {
    const section = make("section", "panel param-group");
    const heading = make("div", "group-heading");
    const title = make("h2", "", group.name);
    title.id = `group-${group.name}`;
    heading.append(title);
    if (group.caption) heading.append(make("p", "", group.caption));
    section.append(heading);
    const grid = make("div", "param-grid");
    for (const key of group.keys) {
      const field = state.fieldMap.get(key);
      if (field) grid.append(buildParameterCell(field));
    }
    section.append(grid);
    if (group.name === "真机跟随") {
      const match = make("button", "btn param-match", "真机跟随参数与当前仿真对齐");
      match.id = "match-hardware";
      match.type = "button";
      match.addEventListener("click", () => parameterAction("match_hardware"));
      section.append(match);
    }
    wrap.append(section);
  }
}

function buildParameterCell(field) {
  const cell = make("div", "param-cell");
  const id = `param-${field.key}`;
  const label = make("label", "param-label", field.label);
  label.htmlFor = id;
  const input = make("input", "param-input");
  input.id = id;
  input.type = "number";
  input.step = "any";
  input.inputMode = "decimal";
  input.autocomplete = "off";
  if (Number.isFinite(Number(field.minimum))) input.min = String(field.minimum);
  if (Number.isFinite(Number(field.maximum))) input.max = String(field.maximum);
  input.setAttribute("aria-describedby", `${id}-hint`);
  input.value = String(field.default);
  input.addEventListener("input", () => {
    state.paramsDirty = true;
  });
  input.addEventListener("keydown", event => {
    if (event.key === "Enter") {
      event.preventDefault();
      input.blur();
    }
  });
  const unit = make("span", "param-unit", field.unit || "");
  const hint = make("span", "param-hint", rangeText(field));
  hint.id = `${id}-hint`;
  cell.append(label, input, unit, hint);
  return cell;
}

function renderParameterValues(values) {
  if (state.paramsDirty) return;
  for (const field of state.constants.fields) {
    const input = $(`param-${field.key}`);
    if (!input) continue;
    if (document.activeElement === input) continue;
    let value = values ? values[field.key] : undefined;
    if (value === undefined || value === null) value = field.default;
    const text = String(value);
    if (input.value !== text) input.value = text;
  }
}

function collectParameters() {
  const values = {};
  for (const field of state.constants.fields) {
    const input = $(`param-${field.key}`);
    if (!input) continue;
    const text = input.value.trim();
    const number = Number(text);
    if (text === "" || !Number.isFinite(number)) {
      throw new Error(`${field.label} 必须是有限数值`);
    }
    if (number < Number(field.minimum) || number > Number(field.maximum)) {
      throw new Error(`${field.label} 范围为 ${g6(field.minimum)}..${g6(field.maximum)} ${field.unit}`);
    }
    values[field.key] = text;
  }
  return values;
}

/* ---------------------------------------------------------------- actions */
async function withBusy(work) {
  if (state.busy) return null;
  state.busy = true;
  updateButtons();
  clearNotice();
  try {
    return await work();
  } catch (error) {
    showNotice(errorText(error));
    return null;
  } finally {
    state.busy = false;
    await pollNow();
    updateButtons();
  }
}

async function command(path, body) {
  return withBusy(async () => {
    const data = await api(path, body);
    if (data && typeof data.message === "string" && data.message) showNotice(data.message);
    return data;
  });
}

async function urgent(path, body) {
  clearNotice();
  try {
    return await api(path, body);
  } catch (error) {
    showNotice(errorText(error));
    return null;
  } finally {
    await pollNow();
    updateButtons();
  }
}

function optionPatch(patch, optimisticMode) {
  if (optimisticMode) setMode(optimisticMode);
  return command("/api/options", patch);
}

async function saveParameters() {
  let values;
  try {
    values = collectParameters();
  } catch (error) {
    showNotice(errorText(error));
    return;
  }
  await withBusy(async () => {
    await api("/api/options", {parameters: values});
    const result = await api("/api/parameters/action", {action: "save"});
    state.paramsDirty = false;
    return result;
  });
}

async function parameterAction(action) {
  await withBusy(async () => {
    const result = await api("/api/parameters/action", {action});
    state.paramsDirty = false;
    return result;
  });
}

async function pickFile(kind) {
  return withBusy(async () => {
    const data = await api("/api/files/pick", {kind});
    if (data && data.cancelled) return data;
    if (!data || !data.path) throw new Error("未选择文件");
    if (kind === "profile" || kind === "export") state.paramsDirty = false;
    return data;
  });
}

async function scanDevices() {
  if (state.busy || state.scanning) return;
  state.scanning = true;
  clearNotice();
  updateButtons();
  setText("device-refresh", "正在扫描…");
  try {
    const data = await api("/api/devices/scan", {});
    if (data.error) showNotice(data.error);
    await pollNow();
  } catch (error) {
    showNotice(errorText(error));
  } finally {
    state.scanning = false;
    setText("device-refresh", "刷新");
    updateButtons();
  }
}

/* Calibration commands report API failures next to the site panel (reference
   #cal-error), not only in the global notice strip. */
async function performCalibration(work) {
  if (state.busy) return null;
  state.busy = true;
  state.calApiError = "";
  renderCalError();
  updateButtons();
  clearNotice();
  try {
    return await work();
  } catch (error) {
    state.calApiError = errorText(error);
    renderCalError();
    return null;
  } finally {
    state.busy = false;
    await pollNow();
    updateButtons();
  }
}

async function sendCalibration(value) {
  return performCalibration(async () => {
    const result = await api("/api/calibration/input", {text: value});
    const input = $("cal-prompt-input");
    if (input) input.value = "";
    return result;
  });
}

function currentCalMethod() {
  return state.calMethod === "quick" ? "quick" : "full";
}

async function startCalibration() {
  if (($("calibrate") || {}).disabled) return;
  return performCalibration(async () => {
    const data = await api("/api/calibration/start", {method: currentCalMethod()});
    if (data && typeof data.message === "string" && data.message) showNotice(data.message);
    return data;
  });
}

function renderCalError(extra) {
  const el = $("cal-error");
  if (!el) return;
  const text = state.calApiError || extra || "";
  el.textContent = text;
  el.hidden = !text;
}

async function openManual() {
  const win = window.open("", "_blank");
  try {
    const response = await fetch("/api/manual", {headers: authHeaders(), cache: "no-store"});
    if (!response.ok) throw new Error(`操作手册读取失败（HTTP ${response.status}）`);
    const text = await response.text();
    const url = URL.createObjectURL(new Blob([text], {type: "text/plain;charset=utf-8"}));
    if (win) win.location.href = url;
    else window.open(url, "_blank", "noopener");
    window.setTimeout(() => URL.revokeObjectURL(url), 60000);
  } catch (error) {
    if (win) win.close();
    showNotice(errorText(error));
  }
}

/* --------------------------------------------------------------- polling */
function schedulePoll(delay) {
  if (state.pollTimer !== null) window.clearTimeout(state.pollTimer);
  state.pollTimer = window.setTimeout(pollStatus, delay);
}

function pollNow() {
  if (state.pollTimer !== null) {
    window.clearTimeout(state.pollTimer);
    state.pollTimer = null;
  }
  return pollStatus();
}

async function pollStatus() {
  if (state.polling) {
    state.pollQueued = true;
    return;
  }
  state.polling = true;
  const seq = ++state.pollSeq;
  const params = new URLSearchParams();
  if (!state.resync) {
    if (state.cursorEvents !== null) params.set("events_after", String(state.cursorEvents));
    if (state.cursorLog !== null) params.set("log_after", String(state.cursorLog));
  }
  const query = params.toString();
  try {
    const options = {headers: authHeaders(), cache: "no-store"};
    if (typeof AbortSignal !== "undefined" && AbortSignal.timeout) {
      options.signal = AbortSignal.timeout(8000);
    }
    const response = await fetch("/api/status" + (query ? "?" + query : ""), options);
    if (seq !== state.pollSeq) return;
    let data;
    try {
      data = await response.json();
    } catch {
      throw new Error(`本机网页服务未返回有效数据（HTTP ${response.status}）`);
    }
    if (!response.ok) throw new Error((data && data.error) || `请求失败（HTTP ${response.status}）`);
    if (data && data.ok === false) throw new Error(data.error || "请求失败");
    const replacing = state.resync || state.cursorEvents === null;
    state.connected = true;
    state.failures = 0;
    state.resync = false;
    hideRemoteError();
    applyStatus(data, replacing);
  } catch (error) {
    if (seq !== state.pollSeq) return;
    state.failures += 1;
    state.connected = false;
    state.resync = true;
    state.cursorEvents = null;
    state.cursorLog = null;
    showRemoteError(error);
    updateButtons();
  } finally {
    state.polling = false;
    const delay = state.connected
      ? (document.hidden ? 1000 : 300)
      : Math.min(8000, 600 * 2 ** Math.min(state.failures, 4));
    schedulePoll(delay);
    if (state.pollQueued) {
      state.pollQueued = false;
      schedulePoll(0);
    }
  }
}

function applyStatus(data, replacing) {
  state.status = data;
  const cursor = data.cursor || {};
  if (Number.isFinite(cursor.events)) state.cursorEvents = cursor.events;
  if (Number.isFinite(cursor.log)) state.cursorLog = cursor.log;
  const options = data.options || {};
  const caps = data.capabilities || {};
  const headset = data.headset || {};
  const session = data.session || {};
  const calibration = data.calibration || {};
  const scan = data.scan || {};
  setMode(options.mode === "hardware" ? "hardware" : "simulation");
  renderOptions(options, caps);
  renderHeadset(headset, options);
  renderSession(session, caps);
  renderCan(data.can || {});
  renderScan(scan, session);
  if (!state.paramsDirty) {
    renderParameterValues(data.parameters && data.parameters.values);
  }
  renderEvents(data.events, replacing);
  applyLog(data.log, replacing);
  renderCalibration(calibration, session, caps);
  renderTask(session, calibration);
  updateButtons();
}

/* ---------------------------------------------------------------- render */
function setMode(mode) {
  state.mode = mode === "hardware" ? "hardware" : "simulation";
  const hardware = state.mode === "hardware";
  document.querySelectorAll('[data-mode-only="simulation"]').forEach(el => {
    el.hidden = hardware;
  });
  document.querySelectorAll('[data-mode-only="hardware"]').forEach(el => {
    el.hidden = !hardware;
  });
  setHidden("device-hero", hardware);
  setHidden("device-hardware-head", !hardware);
  setHidden("session-start", !hardware);
  setHidden("session-damp", !hardware);
  const label = MODE_LABELS[state.mode];
  const badge = $("mode-badge");
  if (badge) {
    badge.textContent = label;
    badge.className = "mode-badge " + (hardware ? "hardware" : "sim");
  }
  const chip = $("session-mode");
  if (chip) {
    chip.textContent = label;
    chip.className = "mode-chip " + (hardware ? "hardware" : "sim");
  }
  const simButton = $("mode-simulation");
  const hardwareButton = $("mode-hardware");
  if (simButton) simButton.setAttribute("aria-pressed", String(!hardware));
  if (hardwareButton) hardwareButton.setAttribute("aria-pressed", String(hardware));
}

function renderOptions(options, caps) {
  setSelectValue($("device-model"), options.device);
  setSelectValue($("device-connection"), options.connection);
  setSelectValue($("robot-mode"), options.robot_mode);
  setSelectValue($("ik-select"), options.ik_backend);
  setCheck($("rviz-toggle"), options.rviz !== false);
  setInputValue($("hardware-path"), options.hardware_config);
  setInputValue($("calibration-path"), options.calibration_file);
  setText("calibration-file-note", options.calibration_note || "");
  const modeNote = options.mode_note
    || (state.mode === "simulation" ? SIMULATION_NOTE : HARDWARE_NOTE);
  setText("mode-note", modeNote);
  setText("device-hint", deviceHint(options));
  if (caps) {
    setText("device-meta", "");
  }
}

function renderHeadset(headset, options) {
  const devices = Array.isArray(headset.devices) ? headset.devices : [];
  const transport = options.connection || "usb";
  const visible = devices.filter(device => !device.transport || device.transport === transport);
  const signature = visible.map(device => `${device.serial}:${device.state}`).join("|");
  if (signature !== state.deviceSignature) {
    state.deviceSignature = signature;
    const list = $("serial-options");
    if (list) {
      list.replaceChildren();
      for (const device of visible) {
        const option = make("option");
        option.value = device.serial;
        option.label = device.label || `${device.serial} ${device.model || ""}`.trim();
        list.append(option);
      }
    }
  }
  const picoWifi = transport === "wifi" && deviceFamily(options.device) === "pico";
  const serialLabel = (transport === "wifi" ? "无线 ADB 地址" : "ADB 序列号")
    + (picoWifi ? "（可选）" : "");
  setText("serial-label", serialLabel);
  const serialInput = $("serial-input");
  if (serialInput) {
    serialInput.placeholder = transport === "wifi"
      ? "留空使用原生局域网；或填 IP:端口"
      : "自动识别；可手动固定序列号";
    const display = options.serial_display || options.serial || "";
    setInputValue(serialInput, display);
    state.serialPreview = display;
  }
  setText("device-usb-note", headset.error || headset.note
    || (visible.length ? "已自动识别。" : "点击刷新可查看 ADB 设备。"));
  setText("device-headset-status", headset.status || "头显尚未连接");
  const phase = headset.phase || "";
  const label = headset.button_label
    || {connecting: "取消连接", ready: "断开头显", disconnecting: "正在断开"}[phase]
    || "连接头显";
  setText("device-connect", label);
  setHidden("device-details", !(headset.note || headset.status || devices.length));
}

function setStatusText(text) {
  const value = text || DEFAULT_STATUS;
  const el = $("session-status");
  if (el) {
    el.textContent = value;
    el.title = value;
    const lower = value.toLowerCase();
    let cls = "";
    if (/(失败|异常|fault|failed|timeout)/.test(lower)) cls = "fault";
    else if (/(受限|等待恢复|回零暂停|limited:|recovering)/.test(lower)) cls = "limited";
    else if (/^(已就绪|enabled;)/.test(lower)) cls = "ready";
    el.classList.remove("ready", "limited", "fault");
    if (cls) el.classList.add(cls);
  }
  setText("log-status", value);
}

function renderSession(session, caps) {
  const value = session.status || DEFAULT_STATUS;
  setStatusText(value);
  const simulation = state.mode !== "hardware";
  setText("start-session", session.start_label
    || (simulation ? "连接并开启仿真" : "开启 RViz / 启动检查"));
  const viewer = session.viewer || {};
  setText("viewer-number", viewer.number || (simulation ? "02" : "04"));
  setText("step-viewer-title", viewer.title || (simulation ? "开启 RViz 仿真" : "开启 RViz / 检查"));
}

function renderTask(session, calibration) {
  const card = $("rail-task");
  const active = session.active === true;
  const visible = active || !!session.task || session.stopping === true;
  if (!card) return;
  card.hidden = !visible;
  const rail = $("activity-rail");
  if (rail) rail.dataset.idle = String(!visible);
  if (!visible) {
    setText("digest-mini", "暂无任务");
    return;
  }
  const progress = session.progress
    || (calibration && calibration.progress) || {};
  const steps = Number.isInteger(progress.step) && progress.step > 0
    && Number.isInteger(progress.total) && progress.total >= progress.step;
  const prompt = session.prompt || "";
  const waiting = active && prompt && prompt !== "closed" && prompt !== "waiting";
  const label = TASK_LABELS[session.task] || session.task || "任务";
  const stateText = session.stopping ? "正在停止"
    : active ? (waiting ? "待操作" : "运行中") : "已结束";
  setText("task-caption", active ? "当前任务" : "上次任务");
  setText("task-state", stateText);
  setText("task-action", label);
  const stage = progress.label || session.stage || "";
  setText("task-stage", stage);
  setText("task-step", steps ? `阶段 ${progress.step} / ${progress.total}` : "");
  setHidden("task-stage-row", !(stage || steps));
  const bar = $("task-progress");
  if (bar) {
    bar.hidden = !active && !steps;
    if (steps) {
      bar.max = progress.total;
      bar.value = progress.step;
      bar.setAttribute("aria-valuetext",
        `阶段 ${progress.step} / ${progress.total} · ${progress.label || ""}`);
    } else {
      bar.removeAttribute("value");
      bar.removeAttribute("aria-valuetext");
    }
  }
  const details = [];
  if (session.error) details.push(session.error);
  if (active && progress.detail) details.push(progress.detail);
  if (!session.error && session.status && session.status !== DEFAULT_STATUS) {
    details.push(session.status);
  }
  if (session.motion_ready) details.push("电机已使能，可 START");
  if (session.motion_blocked) details.push("运动受限");
  const detail = $("task-detail");
  if (detail) {
    detail.textContent = details.join(" · ");
    detail.title = details.join(" · ");
    detail.hidden = !details.length;
  }
  setHidden("cal-return", !(active && session.task === "calibration" && state.page !== "device"));
  setText("digest-mini", `${label} · ${stateText}`);
}

/* ------------------------------------------------------------- scan result */
function scanExpectedTotal(scan, buses) {
  const declared = numberOrNull(scan.expected_total);
  if (declared !== null) return declared;
  let total = 0;
  let registered = false;
  for (const bus of buses) {
    if (Array.isArray(bus.expected)) {
      total += bus.expected.length;
      registered = true;
    }
  }
  return registered ? total : null;
}

function scanBusRole(bus) {
  if (typeof bus.role === "string" && bus.role.trim()) return bus.role.trim();
  const side = String(bus.side || "").toLowerCase();
  if (side === "left") return "左臂";
  if (side === "right") return "右臂";
  return String(bus.name || "CAN");
}

function scanBusInterface(bus) {
  const parts = [String(bus.bus || bus.name || "接口未确认")];
  if (bus.serial) parts.push(String(bus.serial));
  if (bus.method) parts.push(String(bus.method));
  return parts.join(" · ");
}

function scanAttempted(scan, buses) {
  if (typeof scan.attempted === "boolean") return scan.attempted;
  return buses.some(bus => bus.scan_state !== "unscanned");
}

function scanConfirmed(scan, buses) {
  const declared = numberOrNull(scan.confirmed_total);
  if (declared !== null) return declared;
  let total = 0;
  for (const bus of buses) {
    const expected = Array.isArray(bus.expected) ? bus.expected : [];
    const found = Array.isArray(bus.found) ? bus.found : [];
    total += found.filter(id => expected.includes(id)).length;
  }
  return total;
}

function scanCard(bus) {
  const card = make("section", "motor-card");
  const complete = bus.scan_state === "complete";
  const badge = {
    error: "扫描出错",
    unscanned: "未扫描",
    complete: bus.ok ? "通过" : "ID 不匹配",
  }[bus.scan_state] || "未扫描";
  const heading = make("div", "motor-heading");
  heading.append(make("h4", "", scanBusRole(bus)));
  heading.append(make("span", "motor-status " + (bus.ok ? "good" : "attention"), badge));
  card.append(heading, make("p", "motor-interface", scanBusInterface(bus)));
  const ids = make("dl", "motor-ids");
  const row = (name, values, empty, unknown, cls) => {
    const dd = Array.isArray(values) ? (values.join(" ") || empty) : unknown;
    ids.append(make("dt", "", name), make("dd", cls || "", dd));
  };
  row("预期 ID", bus.expected, "—", "未登记");
  const found = Array.isArray(bus.found) && (bus.found.length > 0 || complete)
    ? bus.found : null;
  row("已发现", found, "无", bus.scan_state === "error" ? "未收到有效 ID" : "未核实");
  row("缺失", bus.missing, "无", "未核实",
    Array.isArray(bus.missing) && bus.missing.length ? "id-issue" : "");
  row("多余", bus.extra, "无", "未核实",
    Array.isArray(bus.extra) && bus.extra.length ? "id-issue" : "");
  card.append(ids);
  if (bus.scan_error) card.append(make("p", "motor-error", String(bus.scan_error)));
  return card;
}

function renderScan(scan, session) {
  scan = scan || {};
  const buses = Array.isArray(scan.buses)
    ? scan.buses.filter(bus => bus && typeof bus === "object") : [];
  const reportState = typeof scan.report_state === "string" ? scan.report_state : "";
  const scanTask = session.task === "scan";
  const scanActive = session.active === true && scanTask;
  if (scanActive || scanTask || (reportState && reportState !== "none") || buses.length) {
    state.scanSeen = true;
  }
  const total = scanExpectedTotal(scan, buses);
  const options = (state.status && state.status.options) || {};
  const count = total !== null ? total : (options.robot_mode === "arms" ? 14 : 16);
  setText("step-can-lead", `启用已绑定的两路 CAN，再检查 ${count} 个电机`
    + `（左右各 7 个臂关节${count > 14 ? " + 2 个夹爪" : ""}）。`);
  const canView = (state.status && state.status.can) || {};
  const canInfo = canView.info
    || "读取本机的 CAN 接口与 USB 串号，选择两臂对应的物理适配器。";
  const bindingNote = scan.binding_ready === false && scan.binding_message
    ? String(scan.binding_message) : "";
  setText("can-info", [canInfo, bindingNote].filter(Boolean).join("\n"));
  const link = $("scan-report-link");
  const summary = $("scan-summary");
  const box = $("scan-buses");
  const url = localLink(scan.report_url);
  const attempted = scanAttempted(scan, buses);
  if (link) {
    if (url) {
      link.hidden = false;
      link.href = url;
      link.target = "_blank";
      link.rel = "noopener";
      link.textContent = "打开完整硬件报告 ↗";
    } else if (attempted || buses.length || (state.scanSeen && !scanActive)
      || reportState === "ready") {
      link.hidden = false;
      link.removeAttribute("target");
      link.removeAttribute("rel");
      link.href = "#logs";
      link.textContent = "查看本次扫描日志 ↗";
    } else {
      link.hidden = true;
      link.removeAttribute("href");
    }
  }
  if (scanActive || reportState === "running") {
    if (box) box.replaceChildren();
    if (summary) summary.textContent = SCAN_STATE_TEXT.running.replace("{total}", String(count));
    return;
  }
  if (reportState === "stale") {
    if (box) box.replaceChildren();
    if (summary) summary.textContent = SCAN_STATE_TEXT.stale;
    return;
  }
  if (!buses.length) {
    if (box) box.replaceChildren();
    if (summary) {
      summary.textContent = reportState === "incomplete" ? SCAN_STATE_TEXT.incomplete
        : reportState === "none" ? SCAN_STATE_TEXT.none
          : state.scanSeen ? (session.status || "扫描已结束，请在全局日志查看结果。")
            : SCAN_STATE_TEXT.none;
    }
    return;
  }
  if (summary) {
    const confirmed = scanConfirmed(scan, buses);
    const ok = typeof scan.hardware_ok === "boolean"
      ? scan.hardware_ok
      : buses.every(bus => bus.ok === true);
    const parts = [];
    const time = localDate(scan.time);
    if (time) parts.push(time);
    parts.push(attempted ? `预期电机回包 ${confirmed} / ${count}` : "双臂电机均未扫描");
    parts.push(ok ? "硬件通信通过" : "硬件通信待处理");
    summary.textContent = parts.join(" · ");
  }
  const signature = JSON.stringify(buses);
  if (box && signature !== state.scanSignature) {
    state.scanSignature = signature;
    box.replaceChildren(...buses.map(scanCard));
  }
}

/* ------------------------------------------------------------ calibration */
function calibrationPhase(cal, session) {
  const status = typeof cal.status === "string" ? cal.status : "";
  if (status === "running") return "running";
  if (status === "succeeded" || status === "failed" || status === "interrupted") return status;
  if (session.active === true && session.task === "calibration") return "running";
  if (cal.result && typeof cal.result === "object") {
    if (cal.result.ok === true) return "succeeded";
    if (cal.result.ok === false) return "failed";
  }
  if (cal.progress && cal.progress.stage === "done") return "succeeded";
  return "";
}

function calibrationHasContent(cal) {
  return !!(cal && (cal.progress || cal.result
    || (cal.prompt && cal.prompt !== "closed")));
}

function calibrationFailureError(cal) {
  const result = (cal && cal.result) || {};
  if (result.ok !== false) return "";
  const lines = [];
  if (result.message) lines.push(String(result.message));
  for (const axis of Array.isArray(result.axis) ? result.axis : []) {
    if (!axis || typeof axis !== "object") continue;
    if (axis.state === "ok" || axis.state === "preserved") continue;
    const name = axis.name || axis.axis || "";
    const detail = axis.detail || axis.reason || axis.message || "";
    const text = [name, detail].filter(Boolean).join("：");
    if (text) lines.push(text);
  }
  return lines.join("\n");
}

function calibrationGripperNote(cal, progress) {
  const method = normalizeCalMethod(cal.method) || state.calMethod;
  if (method !== "quick") return "";
  const mode = cal.gripper_mode
    || (cal.result && cal.result.gripper_mode) || "";
  if (CAL_GRIPPER_NOTES[mode]) return CAL_GRIPPER_NOTES[mode];
  const text = `${cal.prompt_text || ""} ${progress.detail || ""}`;
  if (text.includes("沿用")) return CAL_GRIPPER_NOTES.reuse;
  if (text.includes("闭合端")) return CAL_GRIPPER_NOTES.capture;
  return "";
}

function normalizeCalChoice(choice, index) {
  if (choice && typeof choice === "object") {
    return {
      id: choice.id !== undefined && choice.id !== null ? String(choice.id) : `choice-${index}`,
      label: choice.label !== undefined && choice.label !== null
        ? String(choice.label)
        : (choice.id !== undefined ? String(choice.id) : "确认"),
      value: choice.value !== undefined && choice.value !== null ? String(choice.value) : "",
    };
  }
  return {id: `choice-${index}`, label: String(choice || "确认"), value: ""};
}

function calPromptChoices(cal, promptId) {
  const server = cal && Array.isArray(cal.prompt_choices) ? cal.prompt_choices : [];
  if (server.length) return server.map(normalizeCalChoice);
  return (CAL_FALLBACK_CHOICES[promptId] || []).map(normalizeCalChoice);
}

function calChoiceIsCancel(choice) {
  const id = String((choice && choice.id) || "").toLowerCase();
  const label = String((choice && choice.label) || "");
  return id === "cancel" || id === "stop" || label === "取消标定";
}

function openCalCancelDialog() {
  const dialog = $("cal-cancel-dialog");
  if (!dialog) return;
  if (typeof dialog.showModal === "function") {
    if (!dialog.open) dialog.showModal();
  } else {
    dialog.setAttribute("open", "");
  }
}

function submitCalibrationChoice(choice, input) {
  if (calChoiceIsCancel(choice)) {
    openCalCancelDialog();
    return;
  }
  let value = "";
  if (choice && choice.value !== undefined && choice.value !== null) {
    value = String(choice.value);
  } else if (input) {
    value = input.value.trim();
  }
  sendCalibration(value);
}

function renderCalPrompt(cal, running) {
  const slot = $("cal-prompt-slot");
  if (!slot) return;
  const promptId = running && cal && cal.prompt && cal.prompt !== "closed"
    && cal.prompt !== "waiting" ? String(cal.prompt) : "";
  const promptText = promptId ? (cal.prompt_text
    || (state.constants.prompts && state.constants.prompts[promptId])
    || FALLBACK_PROMPTS[promptId]
    || "按现场提示选择操作") : "";
  const choices = promptId ? calPromptChoices(cal, promptId) : [];
  const showInput = promptId === "can_ids";
  const key = promptId ? [promptId, promptText,
    choices.map(choice => `${choice.id}:${choice.label}`).join("|"),
    showInput ? "input" : ""].join("~") : "";
  if (key === state.calPromptKey) return;
  state.calPromptKey = key;
  slot.replaceChildren();
  if (!key) return;
  const box = make("div", "prompt-box");
  box.append(make("p", "", promptText));
  let input = null;
  if (showInput) {
    input = make("input", "prompt-input");
    input.id = "cal-prompt-input";
    input.type = "text";
    input.autocomplete = "off";
    input.spellcheck = false;
    input.placeholder = "逗号分隔的 CAN ID";
    input.setAttribute("aria-label", "CAN ID");
    input.addEventListener("keydown", event => {
      if (event.key !== "Enter") return;
      event.preventDefault();
      submitCalibrationChoice({id: "send", label: "发送输入", value: null}, input);
    });
    box.append(input);
  }
  const actions = make("div", "actions");
  const buttons = choices.length ? choices : [{
    id: showInput ? "send" : "confirm",
    label: showInput ? "发送输入" : "确认",
    value: showInput ? null : "",
  }];
  buttons.forEach((choice, index) => {
    const button = make("button", "btn" + (index === 0 ? " primary" : ""), choice.label);
    button.type = "button";
    button.addEventListener("click", () => submitCalibrationChoice(choice, input));
    actions.append(button);
  });
  box.append(actions);
  slot.append(box);
}

function renderCalibration(calibration, session, caps) {
  calibration = calibration || {};
  const options = (state.status && state.status.options) || {};
  const active = session.active === true && session.task === "calibration";
  const wasRunning = state.calWasRunning;
  let phase = calibrationPhase(calibration, session);
  if (active) {
    state.calWasActive = true;
    state.calWasStopping = session.stopping === true;
    state.calSeen = true;
  } else if (state.calWasActive) {
    // Running -> finished: keep the last known view until the result arrives.
    if (!phase) {
      const text = String(session.status || "");
      if (state.calWasStopping || /取消|中断/.test(text)) phase = "interrupted";
      else if (/失败|未完成|错误|异常|不通过|未通过|无法/.test(text)) phase = "failed";
      else if (/完成|成功|通过|已保存/.test(text)) phase = "succeeded";
    }
    state.calWasActive = false;
    state.calWasStopping = false;
  }
  if (calibrationHasContent(calibration)) {
    state.calLast = calibration;
    state.calSeen = true;
    if (phase && phase !== "running") state.calPhase = phase;
  }
  if (phase) {
    state.calPhase = phase;
    if (phase !== "running") state.calSeen = true;
  }
  const running = phase === "running";
  if (running && !wasRunning && state.page === "device") {
    const step = $("step-calibration");
    if (step) window.requestAnimationFrame(() => step.scrollIntoView({block: "start"}));
  }
  state.calWasRunning = running;
  const cal = state.calLast || calibration;
  const shownPhase = running ? "running" : (phase || state.calPhase || "");
  const promptId = running && calibration.prompt && calibration.prompt !== "closed"
    && calibration.prompt !== "waiting" ? String(calibration.prompt) : "";
  const cancelRequested = running
    && (session.stopping === true || calibration.cancel_requested === true);
  const statusMethod = normalizeCalMethod(calibration.method)
    || normalizeCalMethod(cal && cal.method)
    || normalizeCalMethod(calibration.method_key)
    || normalizeCalMethod(cal && cal.method_key);
  const finishedPhase = shownPhase === "succeeded" || shownPhase === "failed"
    || shownPhase === "interrupted";
  // The page defaults to the reference full sweep; only a running/finished
  // calibration mirrors the method field (the saved profile can still be the
  // legacy quick key, which would otherwise override the default on load).
  if (statusMethod && (running || (finishedPhase && !state.calMethodTouched))) {
    state.calMethod = statusMethod;
  }
  const labels = (cal && cal.labels) || calibration.labels || {};
  setText("calibrate", labels.start || "开始标定");
  const scan = (state.status && state.status.scan) || {};
  const total = numberOrNull(scan.expected_total) !== null
    ? numberOrNull(scan.expected_total)
    : (options.robot_mode === "arms" ? 14 : 16);
  setText("cal-range", calRangeText(total));
  setText("cal-note", calNoteText(total));
  document.querySelectorAll('#cal-method input[name="cal-method"]').forEach(radio => {
    radio.checked = radio.value === state.calMethod;
  });
  const work = $("cal-work");
  if (work) work.hidden = !state.calSeen;
  if (!state.calSeen) {
    state.calPromptKey = "";
    renderCalPrompt(null, false);
    renderCalError("");
    return;
  }
  const progress = running
    ? (calibration.progress && typeof calibration.progress === "object"
      ? calibration.progress : {})
    : ((cal && cal.progress) || {});
  const stateLabel = running
    ? (cancelRequested ? "正在取消"
      : promptId ? "等待现场操作" : CAL_STATUS_LABELS.running)
    : (CAL_STATUS_LABELS[shownPhase] || "");
  setText("cal-state", stateLabel);
  if (work) work.dataset.state = shownPhase;
  setText("cal-context",
    `${CAL_METHODS[state.calMethod].label}　/　${calScopeText(total)}`);
  const gripperNote = calibrationGripperNote(running ? calibration : cal, progress);
  const noteEl = $("cal-gripper-note");
  if (noteEl) {
    noteEl.textContent = gripperNote;
    noteEl.hidden = !gripperNote;
  }
  const steps = Number.isInteger(progress.step) && progress.step > 0
    && Number.isInteger(progress.total) && progress.total >= progress.step;
  const stageLabel = progress.label
    || (running ? (CAL_STAGE_LABELS[progress.stage] || "准备标定") : "");
  setText("cal-stage", stageLabel);
  setText("cal-step-count", steps ? `阶段 ${progress.step} / ${progress.total}` : "");
  const bar = $("cal-progress");
  if (bar) {
    bar.hidden = !running && !steps;
    if (steps) {
      bar.max = progress.total;
      bar.value = progress.step;
      bar.setAttribute("aria-valuetext",
        `阶段 ${progress.step} / ${progress.total} · ${progress.label || ""}`);
    } else {
      bar.removeAttribute("value");
      bar.removeAttribute("aria-valuetext");
    }
  }
  let detail = "";
  if (running) {
    detail = cancelRequested
      ? "程序正在结束本次标定，请托稳臂段。"
      : progress.detail
        || (calibration.prompt === "waiting" ? (calibration.prompt_text || "") : "");
  } else if (shownPhase === "succeeded") {
    detail = progress.detail || (cal.result && cal.result.message) || "标定任务已结束。";
  } else if (shownPhase === "failed") {
    detail = lastLogLine() || progress.detail
      || (cal.result && cal.result.message) || session.error
      || "标定未完成，请查看本次标定日志。";
  } else if (shownPhase === "interrupted") {
    detail = "本轮标定已取消。请核对已保存的结果。";
  }
  setText("cal-detail", detail);
  renderCalError(!running && shownPhase === "failed"
    ? calibrationFailureError(cal) : "");
  renderCalPrompt(running ? calibration : null, running);
  const interrupt = $("cal-interrupt");
  if (interrupt) {
    const cancelChoice = running
      && calPromptChoices(calibration, promptId).some(calChoiceIsCancel);
    interrupt.hidden = !running || cancelChoice;
  }
}

function renderCan(can) {
  const ports = Array.isArray(can.ports) ? can.ports : [];
  const signature = ports.map(port => `${port.name}:${port.serial || ""}`).join("|");
  if (signature !== state.portSignature) {
    state.portSignature = signature;
    const items = ports.map(port => ({
      key: String(port.name || ""),
      label: String(port.name || "") + (port.serial ? ` / ${port.serial}` : ""),
    }));
    fillSelect($("can-left"), items, "未选择");
    fillSelect($("can-right"), items, "未选择");
  }
  if (can.left) state.canLeft = can.left;
  if (can.right) state.canRight = can.right;
  const left = state.canLeft || can.left || "";
  const right = state.canRight || can.right || "";
  setSelectValue($("can-left"), left);
  setSelectValue($("can-right"), right);
  const info = can.info || "读取本机的 CAN 接口与 USB 串号，选择两臂对应的物理适配器。";
  setText("can-info", info);
  setText("can-port-info", info);
}

function renderEvents(events, replacing) {
  if (Array.isArray(events) && events.length) {
    if (replacing) state.events = [];
    for (const event of events) {
      if (!event || !Number.isFinite(event.seq)) continue;
      if (!state.events.some(item => item.seq === event.seq)) state.events.push(event);
    }
    state.events.sort((a, b) => a.seq - b.seq);
    if (state.events.length > 10) state.events = state.events.slice(-10);
  }
  const list = $("recent-events");
  if (!list) return;
  const rows = state.events.slice().reverse();
  setHidden("events-empty", rows.length > 0);
  list.replaceChildren(...rows.map(event => {
    const item = make("li");
    const time = make("time", "", event.time || "");
    const text = make("span", "", event.text || "");
    item.append(time, text);
    return item;
  }));
}

const LOG_LIMIT = 200000;

function logSelectionTouches(pre) {
  const selection = window.getSelection();
  if (!selection || selection.rangeCount === 0 || selection.isCollapsed) return false;
  for (let index = 0; index < selection.rangeCount; index += 1) {
    const range = selection.getRangeAt(index);
    try {
      if (pre.contains(range.commonAncestorContainer) || range.intersectsNode(pre)) {
        return true;
      }
    } catch {
      /* A range can leave the document when the user navigates away. */
    }
  }
  return false;
}

function rebuildLog(pre, text) {
  pre.replaceChildren(document.createTextNode(text));
}

/* The log stream is append-only. Reassigning pre.textContent on every 300ms
   poll rebuilt the text nodes and wiped the user's selection, so new chunks
   are appended as text nodes instead; the DOM is only rebuilt when the server
   resends the whole log or the 200k character cap trims it. */
function applyLog(log, replacing) {
  if (!log || typeof log.chunk !== "string") return;
  const pre = $("console-log");
  if (!pre) return;
  const chunk = log.chunk;
  const offset = Number.isFinite(log.offset) ? log.offset : null;
  const previousEnd = state.logEnd;
  const atEnd = pre.scrollHeight - pre.scrollTop - pre.clientHeight < 60;
  const selecting = logSelectionTouches(pre);
  // The offset delta distinguishes an append from a full resend: when the
  // server's retained window no longer covers our cursor it sends the whole
  // log, and appending would duplicate it.
  const expected = offset !== null && previousEnd !== null ? offset - previousEnd : null;
  let text;
  let appended = false;
  if (replacing) {
    text = chunk;
  } else if (expected !== null) {
    appended = chunk.length === expected;
    text = appended ? state.logText + chunk : chunk;
  } else {
    // Servers without log.offset only ever append.
    appended = true;
    text = state.logText + chunk;
  }
  state.logEnd = offset !== null ? offset : previousEnd;
  const trimmed = text.length > LOG_LIMIT;
  if (trimmed) text = text.slice(-LOG_LIMIT);
  const rebuild = !appended || trimmed;
  state.logText = text;
  if (rebuild) {
    rebuildLog(pre, text);
  } else if (chunk) {
    pre.append(document.createTextNode(chunk));
  }
  if ((replacing || (chunk && atEnd)) && !selecting) scrollLogToEnd();
}

function scrollLogToEnd() {
  const pre = $("console-log");
  if (!pre) return;
  window.requestAnimationFrame(() => {
    pre.scrollTop = pre.scrollHeight;
  });
}

/* Fallback for when the async Clipboard API is unavailable or denied. */
function legacyCopy(text) {
  const area = document.createElement("textarea");
  area.value = text;
  area.setAttribute("readonly", "");
  area.style.position = "fixed";
  area.style.top = "-1000px";
  area.style.opacity = "0";
  document.body.append(area);
  area.select();
  let copied = false;
  try {
    copied = document.execCommand("copy");
  } catch {
    copied = false;
  }
  area.remove();
  return copied;
}

async function copyLog() {
  const text = state.logText || "";
  if (!text) {
    showNotice("日志为空，暂无可复制内容。");
    return;
  }
  let copied = false;
  if (navigator.clipboard && navigator.clipboard.writeText) {
    try {
      await navigator.clipboard.writeText(text);
      copied = true;
    } catch {
      copied = false;
    }
  }
  if (!copied) copied = legacyCopy(text);
  showNotice(copied
    ? `已复制全部日志（${text.length} 字符）。`
    : "复制失败：浏览器不允许访问剪贴板，请手动选中日志后按 Ctrl+C 复制。");
}

/* --------------------------------------------------------------- buttons */
function setDisabled(id, disabled) {
  const el = $(id);
  if (el) el.disabled = !!disabled;
}

function updateButtons() {
  const status = state.status;
  const caps = (status && status.capabilities) || {};
  const calibration = (status && status.calibration) || {};
  const scan = (status && status.scan) || {};
  const session = (status && status.session) || {};
  const calControls = calibration.controls || caps.calibration_controls || {};
  const headset = (status && status.headset) || {};
  const online = state.connected;
  const can = key => online && !state.busy && caps[key] === true;
  const editOptions = can("edit_options");
  const editParameters = can("edit_parameters");
  const phase = headset.phase || "";
  const connected = headset.connected === true || phase === "ready";
  const calibrating = session.active === true && session.task === "calibration";
  const promptChoices = Array.isArray(calibration.prompt_choices)
    ? calibration.prompt_choices : [];
  const promptHasCancel = promptChoices.some(choice => choice
    && (String(choice.id || "").toLowerCase() === "cancel"
      || String(choice.label || "") === "取消标定"));

  setDisabled("mode-simulation", !editOptions);
  setDisabled("mode-hardware", !editOptions);
  setDisabled("device-model", !editOptions);
  setDisabled("device-connection", !editOptions);
  setDisabled("serial-input", !editOptions);
  setDisabled("device-refresh", !online || state.scanning || caps.scan_devices !== true);
  let connectAllowed;
  if (phase === "connecting" || connected) connectAllowed = caps.headset_disconnect === true;
  else if (phase === "disconnecting") connectAllowed = false;
  else connectAllowed = caps.headset_connect === true;
  setDisabled("device-connect", !online || state.busy || !connectAllowed);
  setDisabled("can-up", !can("can_up") || scan.binding_ready === false);
  setDisabled("scan-motors", !can("scan_motors"));
  const calibrateAllowed = caps.calibrate === true || caps.calibrate_arms === true
    || calControls.start === true;
  setDisabled("calibrate", !online || state.busy || !calibrateAllowed);
  setDisabled("start-session", !can("start_session"));
  setDisabled("show-rviz", !can("show_rviz"));
  setDisabled("pause", !can("pause"));
  setDisabled("resume", !can("resume"));
  setDisabled("reset", !can("reset"));
  setDisabled("session-start", !can("start"));
  setDisabled("session-damp", !can("damp"));
  const stopEnabled = caps.stop === true || session.active === true || session.stopping === true;
  setDisabled("session-stop", !stopEnabled);
  setDisabled("ik-select", !editOptions);
  setDisabled("apply-simulation", !editParameters);
  setDisabled("save-params", !online || state.busy || caps.save_parameters !== true);
  setDisabled("import-profile", !editParameters);
  setDisabled("export-profile", !editParameters);
  setDisabled("defaults-params", !editParameters);
  setDisabled("match-hardware", !editParameters);
  document.querySelectorAll(".param-input").forEach(input => {
    input.disabled = !editParameters;
  });
  setDisabled("robot-mode", !editOptions);
  setDisabled("rviz-toggle", !editOptions);
  setDisabled("hardware-path", !editOptions);
  setDisabled("hardware-pick", !editOptions);
  setDisabled("calibration-path", !editOptions);
  setDisabled("calibration-pick", !editOptions);
  setDisabled("can-refresh", !editOptions);
  setDisabled("can-bind", !editOptions);
  setDisabled("can-left", !editOptions);
  setDisabled("can-right", !editOptions);
  const methodField = $("cal-method");
  const methodLocked = !editOptions || calibrating;
  if (methodField) methodField.disabled = methodLocked;
  document.querySelectorAll('#cal-method input[name="cal-method"]').forEach(radio => {
    radio.disabled = methodLocked;
  });
  setDisabled("cal-interrupt", !online || state.busy || !calibrating
    || session.stopping === true || calibration.cancel_requested === true);
  const interrupt = $("cal-interrupt");
  if (interrupt) interrupt.hidden = !calibrating || promptHasCancel;
  document.querySelectorAll("#cal-prompt-slot button").forEach(button => {
    button.disabled = !online || state.busy || !calibrating;
  });
  setDisabled("cal-prompt-input", !online || state.busy || !calibrating);
}

/* ---------------------------------------------------------------- router */
function setPage() {
  const hash = location.hash.replace(/^#/, "");
  state.page = PAGES.includes(hash) ? hash : "device";
  document.querySelectorAll(".view").forEach(el => {
    el.hidden = el.id !== `view-${state.page}`;
  });
  document.querySelectorAll(".rail nav [data-page]").forEach(link => {
    if (link.dataset.page === state.page) link.setAttribute("aria-current", "page");
    else link.removeAttribute("aria-current");
  });
  const product = state.constants.product;
  document.title = `${PAGE_TITLES[state.page]} · ${product.brand} ${product.role}`;
  if (state.status) {
    renderTask(state.status.session || {}, state.status.calibration || {});
  }
  if (state.page === "logs") scrollLogToEnd();
  // The hash links are page switches, not anchors: undo the browser's jump to
  // the section so the sticky masthead never covers the digest strip.
  const resetScroll = () => window.scrollTo(0, 0);
  resetScroll();
  window.requestAnimationFrame(resetScroll);
  window.setTimeout(resetScroll, 80);
}

/* --------------------------------------------------------------- binding */
function bindHandlers() {
  $("dismiss").addEventListener("click", clearNotice);
  const digestToggle = $("digest-toggle");
  if (digestToggle) {
    digestToggle.addEventListener("click", () => {
      const rail = $("activity-rail");
      const expanded = !rail.classList.contains("digest-expanded");
      rail.classList.toggle("digest-expanded", expanded);
      digestToggle.setAttribute("aria-expanded", String(expanded));
      digestToggle.textContent = expanded ? "收起" : "展开";
    });
  }
  const log = $("console-log");
  if (log) {
    log.addEventListener("keydown", event => {
      if (!(event.ctrlKey || event.metaKey) || event.key.toLowerCase() !== "a") return;
      event.preventDefault();
      const range = document.createRange();
      range.selectNodeContents(log);
      const selection = window.getSelection();
      if (!selection) return;
      selection.removeAllRanges();
      selection.addRange(range);
    });
  }
  $("mode-simulation").addEventListener("click", () => {
    if ($("mode-simulation").disabled) return;
    optionPatch({mode: "simulation"}, "simulation");
  });
  $("mode-hardware").addEventListener("click", () => {
    if ($("mode-hardware").disabled) return;
    optionPatch({mode: "hardware"}, "hardware");
  });
  $("device-model").addEventListener("change", event => {
    if (!event.target.disabled) command("/api/options", {device: event.target.value});
  });
  $("device-connection").addEventListener("change", event => {
    if (!event.target.disabled) command("/api/options", {connection: event.target.value});
  });
  $("serial-input").addEventListener("change", event => {
    if (event.target.disabled) return;
    const value = event.target.value.trim();
    const current = state.status && state.status.options
      ? (state.status.options.serial || "") : "";
    if (value === current) return;
    command("/api/options", {serial: value});
  });
  $("device-refresh").addEventListener("click", scanDevices);
  $("device-details").addEventListener("click", openDetails);
  $("device-connect").addEventListener("click", () => {
    const headset = (state.status && state.status.headset) || {};
    const phase = headset.phase || "";
    if (phase === "connecting" || phase === "ready" || headset.connected) {
      command("/api/headset/disconnect", {});
    } else {
      command("/api/headset/connect", {});
    }
  });
  $("can-up").addEventListener("click", () => command("/api/can/up", {}));
  $("scan-motors").addEventListener("click", () => command("/api/motors/scan", {}));
  $("calibrate").addEventListener("click", startCalibration);
  document.querySelectorAll('#cal-method input[name="cal-method"]').forEach(radio => {
    radio.addEventListener("change", () => {
      if (!radio.checked || radio.disabled) return;
      state.calMethod = radio.value === "quick" ? "quick" : "full";
      state.calMethodTouched = true;
      renderCalibration((state.status && state.status.calibration) || {},
        (state.status && state.status.session) || {},
        (state.status && state.status.capabilities) || {});
    });
  });
  $("cal-interrupt").addEventListener("click", openCalCancelDialog);
  const cancelDialog = $("cal-cancel-dialog");
  if (cancelDialog) {
    cancelDialog.addEventListener("close", () => {
      if (cancelDialog.returnValue !== "interrupt") return;
      urgent("/api/session/stop", {reason: "网页控制台取消标定"});
    });
  }
  $("cal-log-link").addEventListener("click", () => {
    location.hash = "#logs";
  });
  $("cal-return").addEventListener("click", () => {
    const scroll = () => {
      const step = $("step-calibration");
      if (step) step.scrollIntoView({block: "start"});
    };
    if (state.page === "device") scroll();
    else window.addEventListener("hashchange", () => window.setTimeout(scroll, 120),
      {once: true});
  });
  $("start-session").addEventListener("click", () => command("/api/session/start", {}));
  $("show-rviz").addEventListener("click", () => command("/api/session/rviz", {}));
  $("pause").addEventListener("click", () => command("/api/session/control", {action: "pause"}));
  $("resume").addEventListener("click", () => command("/api/session/control", {action: "resume"}));
  $("reset").addEventListener("click", () => command("/api/session/control", {action: "reset"}));
  $("session-start").addEventListener("click", () => command("/api/session/control", {action: "start"}));
  $("session-damp").addEventListener("click", () => command("/api/session/control", {action: "damp"}));
  $("session-stop").addEventListener("click", () => urgent("/api/session/stop", {reason: "网页控制台停止全部"}));
  $("save-params").addEventListener("click", saveParameters);
  $("apply-simulation").addEventListener("click", () => parameterAction("simulation_defaults"));
  $("defaults-params").addEventListener("click", () => parameterAction("defaults"));
  $("import-profile").addEventListener("click", () => pickFile("profile"));
  $("export-profile").addEventListener("click", () => pickFile("export"));
  $("ik-select").addEventListener("change", event => {
    if (!event.target.disabled) command("/api/options", {ik_backend: event.target.value});
  });
  $("robot-mode").addEventListener("change", event => {
    if (!event.target.disabled) command("/api/options", {robot_mode: event.target.value});
  });
  $("rviz-toggle").addEventListener("change", event => {
    if (!event.target.disabled) command("/api/options", {rviz: event.target.checked});
  });
  $("hardware-path").addEventListener("change", event => {
    if (!event.target.disabled) command("/api/options", {hardware_config: event.target.value.trim()});
  });
  $("calibration-path").addEventListener("change", event => {
    if (!event.target.disabled) command("/api/options", {calibration_file: event.target.value.trim()});
  });
  $("hardware-pick").addEventListener("click", () => pickFile("hardware"));
  $("calibration-pick").addEventListener("click", () => pickFile("calibration"));
  $("can-left").addEventListener("change", event => {
    state.canLeft = event.target.value;
  });
  $("can-right").addEventListener("change", event => {
    state.canRight = event.target.value;
  });
  $("can-refresh").addEventListener("click", () => {
    withBusy(async () => {
      const data = await api("/api/can/ports", {});
      if (data && data.ports) renderCan(data);
      return data;
    });
  });
  $("can-bind").addEventListener("click", () => {
    const left = $("can-left").value;
    const right = $("can-right").value;
    if (!left || !right) {
      showNotice("请选择左右 CAN 端口");
      return;
    }
    withBusy(async () => {
      const result = await api("/api/can/bind", {left, right});
      state.canLeft = left;
      state.canRight = right;
      return result;
    });
  });
  $("clear-log").addEventListener("click", () => {
    state.logText = "";
    state.logEnd = state.cursorLog;
    const pre = $("console-log");
    if (pre) pre.replaceChildren();
  });
  $("copy-log").addEventListener("click", copyLog);
  $("open-manual").addEventListener("click", openManual);
  $("open-manual-log").addEventListener("click", openManual);
  window.addEventListener("hashchange", setPage);
  window.addEventListener("load", () => window.scrollTo(0, 0));
  document.addEventListener("visibilitychange", () => {
    if (!document.hidden) pollNow();
  });
}

function openDetails() {
  const status = state.status || {};
  const headset = status.headset || {};
  const options = status.options || {};
  const devices = Array.isArray(headset.devices) ? headset.devices : [];
  const lines = [];
  if (headset.note) lines.push(headset.note);
  if (headset.status) lines.push(headset.status);
  if (headset.error) lines.push(headset.error);
  if (options.device_hint) lines.push(options.device_hint);
  if (devices.length) {
    lines.push("ADB 设备：" + devices.map(device => device.label || device.serial).join("、"));
  }
  setText("details-text", lines.join("\n") || "暂无连接详情。");
  const dialog = $("details-dialog");
  if (!dialog) return;
  if (typeof dialog.showModal === "function") dialog.showModal();
  else dialog.setAttribute("open", "");
}

/* ------------------------------------------------------------------ init */
function init() {
  bindHandlers();
  setService("warn", "正在连接本机");
  applyConstants();
  setMode("simulation");
  setPage();
  setStatusText(DEFAULT_STATUS);
  if (TOKEN === "__VR_TOKEN__" || !TOKEN) {
    showNotice("页面未注入控制台 token：请通过 ./start_vr.sh web 打开的页面访问。");
  }
  loadConstants();
  pollStatus();
}

init();
