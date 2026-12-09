#!/usr/bin/env bash
# ============================================================================
#  Prime Lite VR TeleopStudio v2.2.0—— 一键安装
#
#  第一次用这台电脑，只需要跑这一条命令：
#
#      ./install_vr.sh
#
#  想直接把 PICO 头显也准备好（下载电脑端服务 + 头显 App + 编译 SDK）：
#
#      ./install_vr.sh --with-pico
#
#  系统里没有 ROS，或者你是 Ubuntu 22.04：
#
#      ./install_vr.sh --ros-from-conda
#
#  其它参数：
#      --yes          所有询问自动回答“是”（无人值守）
#      --skip-build   只装依赖，不编译
#      --check-only   什么都不装，只做一次环境自检
#      -h, --help     显示这份说明
#
#  这个脚本可以反复运行：已经装好的部分会自动跳过，不会重复下载。
# ============================================================================
# 注意：这里不能用 set -u。/opt/ros/*/setup.bash 和 conda 的激活脚本都会引用未定义
# 的变量（例如 AMENT_TRACE_SETUP_FILES），一旦开启 nounset 就会当场退出。
set -o pipefail

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
VR_DIR="$REPO_ROOT/bar_teleop/bar_teleop_vr"
SCRIPTS_DIR="$VR_DIR/scripts"
VR_PY="$REPO_ROOT/.venv-vr/bin/python"
ROS_STATE_FILE="$REPO_ROOT/.vr_ros_env"
LOG_DIR="$REPO_ROOT/log-vr/install"
PICO_DEB_NAME="XRoboToolkit_PC_Service_1.0.0_ubuntu_24.04_amd64.deb"
PICO_APK_NAME="XRoboToolkit-PICO-1.1.1.apk"
PICO_APK_SHA256="6b2bb282405673d24abcb1980e3478b8f1052e90f7207b1f24cc56a59f8d8261"
PICO_DEB_URL="https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases/download/v1.0.0/$PICO_DEB_NAME"
PICO_APK_URL="https://github.com/XR-Robotics/XRoboToolkit-Unity-Client/releases/download/v1.1.1/$PICO_APK_NAME"

WITH_PICO=0
ASSUME_YES=0
SKIP_BUILD=0
CHECK_ONLY=0
ROS_FROM_CONDA=0
ROS_PREFIX=""
ROS_SOURCE=""
CONDA_ROOT="$HOME/miniforge3"
CONDA_ENV_NAME="ros_jazzy"

# ---------------------------------------------------------------- 输出helpers
if [[ -t 1 ]]; then
    C_RED=$'\033[31m'; C_GRN=$'\033[32m'; C_YEL=$'\033[33m'
    C_BLD=$'\033[1m'; C_OFF=$'\033[0m'
else
    C_RED=''; C_GRN=''; C_YEL=''; C_BLD=''; C_OFF=''
fi
step() { printf '\n%s==> [%s] %s%s\n' "$C_BLD" "$1" "$2" "$C_OFF"; }
ok()   { printf '    %s[完成]%s %s\n' "$C_GRN" "$C_OFF" "$1"; }
info() { printf '    %s\n' "$1"; }
warn() { printf '    %s[注意]%s %s\n' "$C_YEL" "$C_OFF" "$1"; }
die()  { printf '\n%s[未完成]%s %s\n\n' "$C_RED" "$C_OFF" "$1"; print_help_footer >&2; exit 1; }
ask() {
    [[ "$ASSUME_YES" == 1 ]] && return 0
    read -r -p "    $1 [Y/n] " reply
    [[ -z "$reply" || "$reply" =~ ^[Yy] ]]
}
print_help_footer() {
    cat <<'EOF'
--------------------------------------------------------------------------
遇到问题怎么办（把这几行一起发出来，别人就能帮你）：
  1) 上面最后一条 [未完成] 说的是哪一步；
  2) 本次日志：log-vr/install/ 目录里最新的那个文件；
  3) 系统信息：lsb_release -a; uname -m; echo "$ROS_DISTRO"
  4) 详细手册：bar_teleop/bar_teleop_vr/README.md
常用补救命令：
  ./install_vr.sh --check-only         只做自检，看还缺什么
  ./install_vr.sh --ros-from-conda     系统没有 ROS 时改用 conda 安装 ROS 2
  ./install_vr.sh --with-pico          单独补装 PICO 电脑端服务与头显 App
--------------------------------------------------------------------------
EOF
}

usage() {
    sed -n '2,24p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    exit 0
}

# ------------------------------------------------------------------- 参数解析
while [[ $# -gt 0 ]]; do
    case "$1" in
        --with-pico)     WITH_PICO=1 ;;
        --yes|-y)        ASSUME_YES=1 ;;
        --skip-build)    SKIP_BUILD=1 ;;
        --check-only)    CHECK_ONLY=1 ;;
        --ros-from-conda) ROS_FROM_CONDA=1 ;;
        -h|--help)       usage ;;
        *) die "看不懂的参数：$1（可用参数见 ./install_vr.sh --help）" ;;
    esac
    shift
done

mkdir -p "$LOG_DIR"
LOG_FILE="$LOG_DIR/install-$(date +%Y%m%d-%H%M%S).log"
# 所有输出同时进日志，出问题时只需要交出这个文件。
exec > >(tee -a "$LOG_FILE") 2>&1

printf '%s' "$C_BLD"
cat <<'EOF'
============================================================================
  Prime Lite VR TeleopStudio v2.2.0一键安装
============================================================================
EOF
printf '%s' "$C_OFF"
info "仓库目录：$REPO_ROOT"
info "本次日志：$LOG_FILE"
info "装好后启动程序只用一条命令：./start_vr.sh"

# --------------------------------------------------------- 0. 系统与架构检查
step "0/8" "检查系统版本和 CPU 架构"
[[ -r /etc/os-release ]] || die "读不到 /etc/os-release，这个脚本只支持 Ubuntu。"
# shellcheck disable=SC1091
. /etc/os-release
OS_ID="${ID:-unknown}"
OS_VER="${VERSION_ID:-unknown}"
ARCH="$(uname -m)"
info "系统：${PRETTY_NAME:-$OS_ID $OS_VER}   架构：$ARCH"

case "$ARCH" in
    x86_64|amd64) : ;;
    aarch64|arm64)
        warn "这台机器是 ARM64。PICO 电脑端服务只提供 x86-64 版本，无法使用 PICO。"
        warn "Quest（USB/ADB）与 RViz 仿真理论上可用，但未经验证，继续安装可能失败。"
        ask "仍然继续吗？" || die "已按你的选择停止。建议换 x86-64 电脑，或只用 Quest。" ;;
    *)
        warn "未验证的 CPU 架构：$ARCH"
        ask "仍然继续吗？" || die "已按你的选择停止。" ;;
esac

SUPPORTED_OS=0
case "$OS_ID:$OS_VER" in
    ubuntu:24.04) SUPPORTED_OS=1 ;;
    ubuntu:22.04) SUPPORTED_OS=2 ;;
esac

if [[ "$SUPPORTED_OS" == 1 ]]; then
    info "Ubuntu 24.04 是完整支持的系统（含真机控制）。"
elif [[ "$SUPPORTED_OS" == 2 ]]; then
    cat <<'EOF'

    这台电脑是 Ubuntu 22.04。说明一下现状，避免你白折腾：
      * 本程序的 ROS 2 版本是 Jazzy，Ubuntu 官方只给 24.04 提供 Jazzy 安装包；
      * 22.04 上想用 Jazzy 有两条路：
          (A) 升级系统到 24.04（最省事，推荐）：
                sudo do-release-upgrade
          (B) 用 conda 装一份 ROS 2 Jazzy（不动系统、可随时删）：
                ./install_vr.sh --ros-from-conda
      * 只用 Quest 头显 + RViz 仿真、不接真机时，(B) 通常够用。
      * 如果你已经有系统 ROS（/opt/ros/... 存在），脚本会直接用，忽略这一提示。
EOF
else
    warn "没在 Ubuntu 22.04 / 24.04 上验证过（当前：$OS_ID $OS_VER）。"
    warn "只要系统里有 ROS 2，或者用 --ros-from-conda，通常也能装。"
fi

if [[ "$CHECK_ONLY" == 1 ]]; then
    step "自检" "只做环境检查，不安装任何东西"
    if [[ ! -x "$VR_PY" ]]; then
        warn "还没建好 Python 环境（.venv-vr 不存在），先运行 ./install_vr.sh"
        exit 1
    fi
    CHECK_DEVICE=quest
    if [[ "$WITH_PICO" == 1 || -d /opt/apps/roboticsservice ]]; then
        CHECK_DEVICE=both
    fi
    info "检查范围：$CHECK_DEVICE（想连 PICO 请先运行 ./install_vr.sh --with-pico）"
    # 和 start_vr.sh 一样：在干净子环境里加载 ROS，避免当前终端的环境干扰结果。
    env -i HOME="$HOME" PATH=/usr/local/bin:/usr/bin:/bin PYTHONNOUSERSITE=1 \
        /bin/bash --noprofile --norc -c '
            source "$1/bar_teleop/bar_teleop_vr/scripts/env.sh" || exit
            exec "$LITE_VR_PY" "$1/bar_teleop/bar_teleop_vr/scripts/check_env.py" --device "$2"
        ' -- "$REPO_ROOT" "$CHECK_DEVICE"
    exit $?
fi

# ------------------------------------------------------------ 1. sudo / 网络
step "1/8" "准备系统权限和网络"
command -v sudo >/dev/null 2>&1 || die "系统里没有 sudo，请先安装 sudo 或用 root 账户运行。"
info "接下来要安装系统软件包，需要输入一次你的开机密码。"
if ! sudo -v; then
    die "sudo 授权失败。请确认你有管理员权限（这台电脑的第一个账户通常是管理员）。"
fi
ok "已获得管理员权限"

if ! curl -sSI --max-time 10 https://api.anaconda.org >/dev/null 2>&1 \
   && ! curl -sSI --max-time 10 https://github.com >/dev/null 2>&1; then
    warn "没连上网。请先连好网络再重新运行本脚本。"
    ask "仍然继续吗？" || die "已停止。请连网后重新运行 ./install_vr.sh"
fi

# -------------------------------------------------------- 2. 找到（或装好）ROS
step "2/8" "确认 ROS 2 环境"
# Record a base ROS installation, never an unrelated workspace overlay.
# start_vr.sh uses a clean environment, so a saved "current" overlay is invalid.
if [[ -z "$ROS_PREFIX" ]]; then
    for candidate in /opt/ros/jazzy /opt/ros/humble /opt/ros/rolling; do
        if [[ -f "$candidate/setup.bash" ]]; then
            ROS_PREFIX="$candidate"; ROS_SOURCE="system"; break
        fi
    done
fi
if [[ -z "$ROS_PREFIX" && ( -x "$CONDA_ROOT/bin/conda" || -x "$HOME/miniconda3/bin/conda" ) ]]; then
    for root in "$CONDA_ROOT" "$HOME/miniconda3"; do
        if [[ -f "$root/envs/$CONDA_ENV_NAME/setup.sh" || -d "$root/envs/$CONDA_ENV_NAME" ]]; then
            ROS_PREFIX="$root/envs/$CONDA_ENV_NAME"; ROS_SOURCE="conda"; break
        fi
    done
fi

if [[ -z "$ROS_PREFIX" && "$ROS_FROM_CONDA" == 0 && "$SUPPORTED_OS" == 2 ]]; then
    die "这台 22.04 上还没有 ROS 2。请选一条路：
        (A) ./install_vr.sh --ros-from-conda    用 conda 装 ROS 2 Jazzy（推荐先试这个）
        (B) sudo do-release-upgrade             升级到 24.04 后再运行本脚本"
fi

if [[ -z "$ROS_PREFIX" ]]; then
    warn "系统里还没有 ROS 2。"
    if [[ "$ROS_FROM_CONDA" == 0 ]]; then
        info "接下来会按照 ROS 官方方式安装 ROS 2（大约 2~3 GB，视网速需要 10~30 分钟）。"
        ask "现在安装吗？（不想装可以 Ctrl+C，然后改用 --ros-from-conda）" \
            || die "已停止。可以用 ./install_vr.sh --ros-from-conda 走 conda 方案。"
        sudo apt-get update -y || warn "apt update 有报错，继续尝试安装。"
        sudo apt-get install -y software-properties-common curl gnupg lsb-release \
            || die "基础工具安装失败，请检查网络或更换软件源。"
        sudo add-apt-repository -y universe >/dev/null 2>&1 || true
        if sudo curl -fsSL --max-time 60 \
             https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
             -o /usr/share/keyrings/ros-archive-keyring.gpg; then
            echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" \
                | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
            sudo apt-get update -y || warn "apt update 报错，继续。"
            sudo apt-get install -y ros-jazzy-desktop ros-jazzy-moveit \
                ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
                python3-colcon-common-extensions python3-rosdep \
                || die "ROS 2 安装失败。请按 README「首次准备」里的官方链接手动安装，或改用 --ros-from-conda。"
            ROS_PREFIX=/opt/ros/jazzy; ROS_SOURCE="system"
        else
            die "下载 ROS 软件源签名失败（网络限制）。请改用 ./install_vr.sh --ros-from-conda。
        （conda 走的是另一个域名，受限网络下通常能通）"
        fi
    else
        ROS_SOURCE="conda"
    fi
fi

if [[ "$ROS_SOURCE" == "conda" ]]; then
    info "使用 conda 提供 ROS 2（不修改系统 ROS）。"
    if [[ ! -x "$CONDA_ROOT/bin/conda" && ! -x "$HOME/miniconda3/bin/conda" ]]; then
        info "第一步：下载 Miniforge（约 100 MB）到 $CONDA_ROOT"
        case "$ARCH" in
            aarch64|arm64) miniforge_arch="aarch64" ;;
            *)             miniforge_arch="x86_64" ;;
        esac
        installer="/tmp/Miniforge3-Linux-$miniforge_arch.sh"
        miniforge_url="https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-$miniforge_arch.sh"
        if ! curl -fsSL --max-time 300 -o "$installer" "$miniforge_url"; then
            die "Miniforge 下载失败。可手动下载后放到 $installer 再重跑本脚本：
        $miniforge_url"
        fi
        bash "$installer" -b -p "$CONDA_ROOT" || die "Miniforge 安装失败。"
        ok "Miniforge 已装到 $CONDA_ROOT"
    else
        [[ -x "$CONDA_ROOT/bin/conda" ]] || CONDA_ROOT="$HOME/miniconda3"
    fi
    # shellcheck disable=SC1091
    source "$CONDA_ROOT/etc/profile.d/conda.sh"
    if [[ ! -d "$CONDA_ROOT/envs/$CONDA_ENV_NAME" ]]; then
        info "第二步：创建 ROS 2 Jazzy 环境（约 3~6 GB，视网速需要 10~40 分钟）"
        info "       用的是社区维护的 robostack-jazzy 频道，和 Ubuntu 官方 Jazzy 同一版本。"
        conda create -y -n "$CONDA_ENV_NAME" -c conda-forge -c robostack-jazzy \
            ros-jazzy-desktop ros-jazzy-moveit ros-jazzy-ros2-control \
            ros-jazzy-ros2-controllers compilers cmake pkg-config colcon-common-extensions \
            pinocchio yaml-cpp numpy scipy pyyaml setuptools wheel \
            || die "conda 环境创建失败。请把日志发出来；也可以改成先升级系统到 24.04。"
        ok "conda 环境已创建：$CONDA_ROOT/envs/$CONDA_ENV_NAME"
    else
        conda install -y -n "$CONDA_ENV_NAME" -c conda-forge -c robostack-jazzy \
            pinocchio yaml-cpp numpy scipy pyyaml setuptools wheel || \
            die "已有 conda 环境缺少编译工作区所需的依赖，安装失败。"
        ok "复用已有的 conda 环境：$CONDA_ROOT/envs/$CONDA_ENV_NAME"
    fi
    ROS_PREFIX="$CONDA_ROOT/envs/$CONDA_ENV_NAME"
fi

printf 'source=%s\nprefix=%s\n' "$ROS_SOURCE" "$ROS_PREFIX" > "$ROS_STATE_FILE"
ok "ROS 2 就绪：$ROS_PREFIX（$ROS_SOURCE）"

# shellcheck disable=SC1091
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
if [[ "$ROS_SOURCE" == "conda" ]]; then
    source "$CONDA_ROOT/etc/profile.d/conda.sh"
    conda activate "$CONDA_ENV_NAME"
    export ROS_DISTRO="${ROS_DISTRO:-jazzy}"
else
    # shellcheck disable=SC1091
    source "$ROS_PREFIX/setup.bash"
fi
export LITE_ROS2_ROOT="$REPO_ROOT"
export LITE_VR_PY="$VR_PY"
export PYTHONNOUSERSITE=1
export COLCON_EXTENSION_BLOCKLIST=colcon_notification.desktop_notification

# --------------------------------------------------------- 3. 系统软件包
step "3/8" "安装系统软件包（编译工具、adb、python3-tk 等）"
sudo apt-get update -y || warn "apt update 有报错（常见是第三方源签名问题），继续安装本项目需要的包。"
sudo apt-get install -y \
    build-essential cmake python3-dev python3-venv python3-pip python3-tk \
    python3-setuptools python3-wheel python3-gi gir1.2-wnck-3.0 adb iproute2 git curl || \
    die "系统软件包安装失败。请检查网络或更换 apt 软件源后重试。"
if [[ "$ROS_SOURCE" != "conda" ]]; then
    sudo apt-get install -y python3-colcon-common-extensions python3-rosdep \
        ros-jazzy-pinocchio libyaml-cpp-dev python3-numpy python3-scipy python3-yaml || \
        die "ROS 构建工具、Pinocchio、yaml-cpp 或 Python 数值依赖安装失败。"
fi
ok "系统软件包就绪"

step "4/8" "安装 ROS 侧依赖（rosdep）"
if [[ "$ROS_SOURCE" == "conda" ]]; then
    info "conda 环境里的 ROS 已经自带依赖，跳过 rosdep（编译时若报缺包，请照 README 补）。"
else
    if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
        sudo rosdep init >/dev/null 2>&1 || warn "rosdep init 已初始化过或失败，继续。"
    fi
    rosdep update >/dev/null 2>&1 || warn "rosdep update 失败（网络受限时常见），继续。"
    rosdep install --from-paths "$REPO_ROOT/dependencies/bar_msgs" "$REPO_ROOT/dependencies/lite_urdf" \
        "$REPO_ROOT/dependencies/lite_motor_controller" "$VR_DIR" \
        --ignore-src --rosdistro "${ROS_DISTRO:-jazzy}" -y >/dev/null 2>&1 || \
        warn "rosdep 没能装齐，若后面编译报缺包，请按 README「首次准备」手动补。"
fi
ok "ROS 依赖检查完成"

# --------------------------------------------------------- 5. Python 虚拟环境
step "5/8" "创建独立的 Python 环境（.venv-vr）"
if [[ ! -x "$VR_PY" ]]; then
    if [[ "$ROS_SOURCE" == "conda" ]]; then
        BASE_PY="$ROS_PREFIX/bin/python3"
    else
        BASE_PY="$(command -v python3.12 || command -v python3)"
    fi
    info "使用解释器：$BASE_PY"
    "$BASE_PY" -m venv --system-site-packages "$REPO_ROOT/.venv-vr" || \
        die "创建 Python 环境失败。请确认已安装 python3-venv。"
    touch "$REPO_ROOT/.venv-vr/COLCON_IGNORE"
    ok "已创建 .venv-vr"
else
    ok "复用已有的 .venv-vr"
fi
"$VR_PY" -m pip install --upgrade pip >/dev/null 2>&1 || warn "升级 pip 失败，继续。"
info "安装 Python 依赖：pybind11（编译 PICO 接口用）、pure-python-adb（Quest 用）"
"$VR_PY" -m pip install 'setuptools>=68' wheel pybind11==3.0.4 pure-python-adb==0.3.0.dev0 || \
    die "Python 依赖安装失败。请检查网络后重试（国内网络可加 -i 换源）。"
ok "Python 依赖就绪"

"$VR_PY" -m pip install --no-build-isolation "$REPO_ROOT/dependencies/lite_abstract_policy_source" || \
    die "本地 ABC 策略接口安装失败。"

# ------------------------------------------------------------------ 6. 编译
if [[ "$SKIP_BUILD" == 1 ]]; then
    step "6/8" "跳过编译（--skip-build）"
else
    step "6/8" "编译 13 个包（遥操、模型、控制器和真机驱动）"
    rm -f "$REPO_ROOT/.venv-vr/.colcon_install_layout" 2>/dev/null || true
    if ! "$REPO_ROOT/build_vr.sh"; then
        die "编译失败。请查看 log-vr/latest_build 里的报错；最常见的原因是 ROS 没装全（缺 moveit）。
        Ubuntu 24.04：sudo apt install ros-jazzy-moveit ros-jazzy-ros2-control
        也可以先跑 ./install_vr.sh --check-only 看缺什么。"
    fi
    ok "编译完成（13 个包）"
fi

# --------------------------------------------------- 7. PICO 电脑端与头显 App
step "7/8" "PICO 电脑端服务与头显 App"
if [[ "$WITH_PICO" == 0 ]]; then
    info "未加 --with-pico，跳过。需要时运行：./install_vr.sh --with-pico"
else
    if [[ -f /opt/apps/roboticsservice/RoboticsServiceProcess ]]; then
        ok "已经装好 PC-Service（/opt/apps/roboticsservice）"
    else
        mkdir -p "$REPO_ROOT/dependencies/device_installers"
        deb="$REPO_ROOT/dependencies/device_installers/$PICO_DEB_NAME"
        if [[ ! -f "$deb" ]]; then
            info "下载 PC-Service 安装包（约 40 MB）..."
            if ! curl -fL --max-time 600 -o "$deb" "$PICO_DEB_URL"; then
                rm -f "$deb"
                warn "下载失败（这台机器的网络可能访问不了 GitHub 下载）。"
                warn "请手动下载后放进 $REPO_ROOT/dependencies/device_installers/ ，再重跑本脚本："
                warn "  $PICO_DEB_URL"
                deb=""
            fi
        fi
        if [[ -n "$deb" ]]; then
            sudo apt-get install -y "$deb" || warn "PC-Service 安装失败，可稍后按 README 手动安装。"
            [[ -f /opt/apps/roboticsservice/RoboticsServiceProcess ]] && ok "PC-Service 安装完成"
        fi
    fi

    apk="$REPO_ROOT/dependencies/device_installers/$PICO_APK_NAME"
    if [[ ! -f "$apk" ]]; then
        info "下载 PICO 头显 App（约 33 MB）..."
        if ! curl -fL --max-time 600 -o "$apk" "$PICO_APK_URL"; then
            rm -f "$apk"
            warn "下载失败。请手动下载后放进 $REPO_ROOT/dependencies/device_installers/ ：$PICO_APK_URL"
            apk=""
        fi
    fi
    if [[ -n "$apk" && -f "$apk" ]]; then
        if [[ "$(sha256sum "$apk" | cut -d' ' -f1)" == "$PICO_APK_SHA256" ]]; then
            ok "头显 App 已就位并校验通过（启动程序时会自动装进头显）"
        else
            warn "头显 App 校验不通过，启动程序时不会自动安装。请重新下载。"
        fi
    fi

    if [[ -f /opt/apps/roboticsservice/SDK/x64/libPXREARobotSDK.so ]]; then
        info "编译并安装本仓库增强版 PICO SDK..."
        if XROBOTOOLKIT_SDK_LIB_DIR=/opt/apps/roboticsservice/SDK/x64 \
             "$VR_PY" -m pip install --no-build-isolation \
             "$VR_DIR/bar_teleop_pico/vendor/xrobotoolkit_sdk" >/dev/null; then
            ok "PICO SDK 已安装"
        else
            warn "PICO SDK 编译失败，PICO 将不可用（Quest 不受影响）。"
        fi
    else
        warn "还没有 PC-Service，PICO SDK 暂不编译。装好 PC-Service 后重跑 --with-pico。"
    fi
fi

# ------------------------------------------------------------------- 8. 自检
step "8/8" "环境自检"
CHECK_FAILED=0
if [[ -x "$VR_PY" ]]; then
    device=quest
    [[ "$WITH_PICO" == 1 ]] && device=both
    # 通过 env.sh 加载：它会带上 install-vr/setup.bash，自检才能找到刚编译好的包。
    if env -i HOME="$HOME" PATH=/usr/local/bin:/usr/bin:/bin PYTHONNOUSERSITE=1 \
        /bin/bash --noprofile --norc -c '
            source "$1/bar_teleop/bar_teleop_vr/scripts/env.sh" || exit 2
            exec "$LITE_VR_PY" "$1/bar_teleop/bar_teleop_vr/scripts/check_env.py" --device "$2"
        ' -- "$REPO_ROOT" "$device"; then
        ok "自检通过"
    else
        CHECK_FAILED=1
        warn "自检有项目没通过，请看上面带 FAIL 的行。"
    fi
else
    CHECK_FAILED=1
    warn "没有找到 .venv-vr，自检跳过。"
fi

printf '\n%s' "$C_BLD"
cat <<'EOF'
============================================================================
EOF
printf '%s' "$C_OFF"
if [[ "$CHECK_FAILED" == 1 ]]; then
    warn "安装基本完成，但自检有 FAIL 项。修好后可以再跑一次 ./install_vr.sh"
else
    ok "全部完成！"
fi

cat <<EOF

下一步（照着做就行）：

  一、启动程序
        cd "$REPO_ROOT"
        ./start_vr.sh

  二、在窗口里操作（不接机器人也能先玩仿真）
        1. 选择具体头显型号和有线 / Wi-Fi，点击「连接头显」
        2. 模式选：RViz 仿真（不连接机器人）
        3. 点：连接并开启仿真
        4. 戴上头显，拿起手柄，先不要按键
        5. 按住左 X / 右 A 牵引手臂，松开保持
        6. 轻按左 Y / 右 B 回零；Trigger 开爪，Grip 合爪

  三、PICO 头显里还要手动开几个开关（只第一次）
        应用里地址填 127.0.0.1 → 打开 Head / Controller / Send
        → 关闭 Switch w/ A Button

  四、接真机（可选，需要机器人 + CAN 线）
        窗口里依次：记录 CAN 端口 → CAN UP → 扫描电机 → 标定 → 开启 RViz/启动检查 → START

  出问题看：bar_teleop/bar_teleop_vr/README.md 的「按现象排错」
  本次日志：$LOG_FILE
EOF

[[ "$CHECK_FAILED" == 1 ]] && exit 1
exit 0
