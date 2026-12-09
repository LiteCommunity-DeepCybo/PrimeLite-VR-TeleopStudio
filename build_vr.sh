#!/usr/bin/env bash
# Build the complete local teleoperation stack without installing system packages.
set -eo pipefail
repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
cd "$repo_root"
# Load only the configured ROS base. Do not capture another workspace as an underlay.
ros_source=system
ros_prefix=/opt/ros/jazzy
if [[ -r "$repo_root/.vr_ros_env" ]]; then
    ros_source="$(sed -n 's/^source=//p' "$repo_root/.vr_ros_env" | head -1)"
    ros_prefix="$(sed -n 's/^prefix=//p' "$repo_root/.vr_ros_env" | head -1)"
fi
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
if [[ "$ros_source" == conda ]]; then
    conda_root="${ros_prefix%%/envs/*}"
    source "$conda_root/etc/profile.d/conda.sh"
    conda activate "$(basename "$ros_prefix")"
else
    if [[ "$ros_source" != system || ! -f "$ros_prefix/setup.bash" ]]; then
        echo '请先运行 ./install_vr.sh，配置可独立加载的 ROS 2 环境。' >&2
        exit 1
    fi
    source "$ros_prefix/setup.bash"
fi
vr_python="$repo_root/.venv-vr/bin/python"
if [[ ! -x "$vr_python" ]]; then
    if [[ "$ros_source" == conda ]]; then
        "$ros_prefix/bin/python3" -m venv --system-site-packages "$repo_root/.venv-vr"
    else
        /usr/bin/python3 -m venv --system-site-packages "$repo_root/.venv-vr"
    fi
fi
touch "$repo_root/.venv-vr/COLCON_IGNORE"
export PYTHONNOUSERSITE=1
export COLCON_EXTENSION_BLOCKLIST=colcon_notification.desktop_notification
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
build_base="$repo_root/build-vr"
# Jazzy rosidl splits generated paths containing non-ASCII characters. The
# source/install trees may stay on 桌面, but generated build files need an
# ASCII path. Derive a stable per-workspace directory for incremental builds.
if printf '%s' "$repo_root" | LC_ALL=C grep -q '[^[:print:]]'; then
    workspace_key="$(printf '%s' "$repo_root" | sha256sum)"
    workspace_key="${workspace_key%% *}"
    build_base="/tmp/lite_vr_build_${workspace_key:0:12}"
    echo "Non-ASCII workspace path: building under $build_base"
fi
# 括号、空格等 shell 特殊字符会破坏 ament 在构建期生成的 shell 命令（报
# `Syntax error: "(" unexpected`）。这类路径无法通过搬构建目录解决，直接提示改名。
if printf '%s' "$repo_root" | grep -qE '[() ]'; then
    echo "错误：仓库路径含括号或空格（例如 …dl-OK(1)），ROS/ament 构建不支持。" >&2
    echo "请把目录改名/移动为不含这些字符的路径（去掉 (1)），再重新运行 ./start_vr.sh。" >&2
    exit 1
fi
exec "$vr_python" -m colcon --log-base log-vr build \
    --base-paths bar_teleop dependencies \
    --build-base "$build_base" --install-base install-vr --symlink-install \
    --executor sequential \
    --packages-up-to lite_bringup lite_calibration bar_teleop_pico bar_teleop_quest \
    --cmake-args -DPython3_EXECUTABLE="$vr_python" \
    -DBUILD_TESTING="${TELEOP_BUILD_TESTING:-OFF}"
