#!/usr/bin/env bash
# Source this file in each operator terminal after the first VR build.
#
# It works with either ROS source, so the same commands stay valid on a machine
# using Ubuntu's ROS 2 and on one that uses a conda environment (Ubuntu 22.04
# has no official Jazzy packages; see install_vr.sh --ros-from-conda). Order:
#
#   1. the repository state file .vr_ros_env written by install_vr.sh, then
#   2. an already active ROS environment, then
#   3. /opt/ros/<distro>, then
#   4. a conda environment named ros_jazzy.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo '请使用 source bar_teleop/bar_teleop_vr/scripts/env.sh，不能直接执行此脚本。' >&2
    exit 1
fi

_lite_vr_die() {
    printf '\n[VR 环境未就绪] %s\n\n' "$1" >&2
    cat >&2 <<'EOF'
怎么办：
  1) 先跑一次一键安装：   ./install_vr.sh
  2) 只想看还缺什么：     ./install_vr.sh --check-only
  3) 系统没有 ROS 时：    ./install_vr.sh --ros-from-conda
详细说明见 bar_teleop/bar_teleop_vr/README.md「首次准备」。
EOF
    unset -f _lite_vr_die _lite_vr_source_env
    return 1
}

_lite_vr_source_env() {
    local repo_root state source_kind prefix required root
    repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd -P)" || return 1
    if [[ -n "${CONDA_PREFIX:-}" && -z "${ROS_DISTRO:-}" ]]; then
        echo '当前终端在 Conda 里。请先 conda deactivate，或直接运行 ./start_vr.sh（它会自动处理）。' >&2
        return 1
    fi

    # ---- 1. 仓库记录的状态（install_vr.sh 写入） -------------------------
    state="$repo_root/.vr_ros_env"
    if [[ -r "$state" ]]; then
        source_kind="$(sed -n 's/^source=//p' "$state" | head -1)"
        prefix="$(sed -n 's/^prefix=//p' "$state" | head -1)"
    fi

    # ---- 2/3/4. 依次回退到别的方式 --------------------------------------
    if [[ -z "${prefix:-}" ]]; then
        if [[ -n "${AMENT_PREFIX_PATH:-}" ]]; then
            source_kind="current"; prefix="${AMENT_PREFIX_PATH%%:*}"
        else
            for root in /opt/ros/jazzy /opt/ros/humble /opt/ros/rolling; do
                [[ -f "$root/setup.bash" ]] && { source_kind="system"; prefix="$root"; break; }
            done
        fi
    fi
    if [[ -z "${prefix:-}" ]]; then
        for root in "${HOME:-}/miniforge3" "${HOME:-}/miniconda3"; do
            if [[ -d "$root/envs/ros_jazzy" ]]; then
                source_kind="conda"; prefix="$root/envs/ros_jazzy"
                CONDA_ROOT_FOR_ENV="$root"
                break
            fi
        done
    fi

    # ---- 加载选中的 ROS 环境 --------------------------------------------
    case "${source_kind:-}" in
        system)
            [[ -f "$prefix/setup.bash" ]] || { echo "缺少 $prefix/setup.bash" >&2; return 1; }
            # shellcheck disable=SC1091
            source "$prefix/setup.bash" || return 1 ;;
        conda)
            root="${CONDA_ROOT_FOR_ENV:-${prefix%%/envs/*}}"
            [[ -f "$root/etc/profile.d/conda.sh" ]] || {
                echo "缺少 $root/etc/profile.d/conda.sh" >&2; return 1; }
            # shellcheck disable=SC1091
            source "$root/etc/profile.d/conda.sh" || return 1
            conda activate "$(basename "$prefix")" || return 1 ;;
        current)
            : ;;
        *)
            echo '找不到可用的 ROS 2 环境。' >&2
            return 1 ;;
    esac

    for required in "$repo_root/.venv-vr/bin/activate" "$repo_root/install-vr/setup.bash"; do
        if [[ ! -f "$required" ]]; then
            echo "缺少 $required" >&2
            return 1
        fi
    done
    export LITE_ROS2_ROOT="$repo_root"
    export LITE_VR_PY="$repo_root/.venv-vr/bin/python"
    export PYTHONNOUSERSITE=1
    export COLCON_EXTENSION_BLOCKLIST=colcon_notification.desktop_notification
    # shellcheck disable=SC1091
    source "$repo_root/.venv-vr/bin/activate" || return 1
    # shellcheck disable=SC1091
    source "$repo_root/install-vr/setup.bash" || return 1
    echo "VR 环境：$repo_root/install-vr（ROS ${ROS_DISTRO:-?} · ${source_kind} · Python：$LITE_VR_PY）"
}

if _lite_vr_source_env; then
    unset -f _lite_vr_source_env _lite_vr_die
    return 0
else
    _lite_vr_die "环境加载失败（ROS / Python 环境 / 编译产物 三者缺一）。"
fi
